// Copyright 2019 Alexander Liniger
// Adapted for FSAI MPC Controller 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// see http://www.apache.org/licenses/LICENSE-2.0

#include "mpc.h"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace mpc_controller {

// ─────────────────────────────────────────────────────────────────────────────
// Constructors
// ─────────────────────────────────────────────────────────────────────────────

MPC::MPC()
    : Ts_(1.0),
      n_sqp_(1), sqp_mixing_(1.0),
      n_non_solves_(0), n_no_solves_sqp_(0), n_reset_(5),
      valid_initial_guess_(false)
{
    std::cout << "MPC Default Constructor — params not loaded from JSON.\n";
    params_       = Params();
    constraints_  = std::make_unique<ConstraintSet>(params_);
    cost_         = std::make_unique<Cost>(params_);
    model_        = std::make_unique<BicycleModel>(params_);
    solver_       = std::make_unique<mpcc::HpipmInterface>();
    initNormalization();
}

MPC::MPC(int n_sqp, int n_reset, double sqp_mixing, double Ts,
         const PathToJson &path)
    : Ts_(Ts),
      n_sqp_(n_sqp), sqp_mixing_(sqp_mixing),
      n_non_solves_(0), n_no_solves_sqp_(0), n_reset_(n_reset),
      valid_initial_guess_(false)
{
    // Load all parameters from JSON
    params_.loadAll(path.model_path, path.costs_path,
                    path.bounds_path, path.normalization_path);

    constraints_  = std::make_unique<ConstraintSet>(params_);
    cost_         = std::make_unique<Cost>(params_);
    model_        = std::make_unique<BicycleModel>(params_);
    solver_       = std::make_unique<mpcc::HpipmInterface>();
    track_constraints_ = TrackConstraints(params_);
    initNormalization();
}

void MPC::initNormalization()
{
    auto safe_scale = [](double v) { return (v > 1e-6) ? v : 1.0; };
    tx_ << safe_scale(params_.norm_x),
           safe_scale(params_.norm_y),
           safe_scale(params_.norm_theta),
           safe_scale(params_.norm_delta),
           safe_scale(params_.norm_v);
    tu_ << safe_scale(params_.norm_a),
           safe_scale(params_.norm_delta_dot);
    tx_inv_ = tx_.cwiseInverse();
    tu_inv_ = tu_.cwiseInverse();

    std::cout << "[MPC] QP normalization enabled: Tx=[" << tx_.transpose()
              << "]  Tu=[" << tu_.transpose() << "]\n";
}

double MPC::computeSafeSpeedAt(double s) const
{
    const double v_top = std::min(
        params_.v_max,
        (params_.ref_velocity > 0.0) ? params_.ref_velocity : params_.v_max);
    if (params_.a_lat_max <= 0.0) return v_top;

    const double s_total = track_.getTotalLength();
    if (s_total <= 1e-3) return v_top;

    const bool is_open = !track_.isClosedTrack();
    // Conservative braking deceleration matching CARLA's real tire/brake grip
    const double a_brake = std::clamp(0.55 * std::abs(params_.a_min), 1.5, 4.0);
    const double d_lookahead = std::min(55.0, (v_top * v_top) / (2.0 * a_brake) + 6.0);
    const double ds_step = 0.5;

    auto wrap_or_clamp = [&](double sq) {
        if (is_open) return std::clamp(sq, 0.0, s_total);
        double m = std::fmod(sq, s_total);
        return (m < 0.0) ? (m + s_total) : m;
    };

    auto eval_kappa = [&](double sq) {
        double s_eval = wrap_or_clamp(sq);
        Eigen::Vector2d d1 = track_.getDerivative(s_eval);
        Eigen::Vector2d d2 = track_.getSecondDerivative(s_eval);
        double norm3 = std::pow(d1.norm(), 3.0);
        double k_local = (norm3 > 1e-6)
            ? std::abs(d1(0) * d2(1) - d1(1) * d2(0)) / norm3
            : 0.0;

        // Multi-scale chord curvature detects sharp turns and hairpins reliably
        // even when cubic splines smooth the local peak.
        double k_chord = 0.0;
        for (double w : {1.5, 3.0}) {
            double s_prev = wrap_or_clamp(sq - w);
            double s_next = wrap_or_clamp(sq + w);
            double chord_len = is_open ? (s_next - s_prev) : (2.0 * w);
            if (chord_len > 0.5) {
                Eigen::Vector2d t1 = track_.getDerivative(s_prev);
                Eigen::Vector2d t2 = track_.getDerivative(s_next);
                if (t1.norm() > 1e-6 && t2.norm() > 1e-6) {
                    double dtheta = std::atan2(t2(1), t2(0)) - std::atan2(t1(1), t1(0));
                    dtheta = std::atan2(std::sin(dtheta), std::cos(dtheta));
                    k_chord = std::max(k_chord, std::abs(dtheta) / chord_len);
                }
            }
        }
        return std::max(k_local, k_chord);
    };

    double v_safe = v_top;
    const double s_end = is_open ? std::min(s_total, s + d_lookahead) : (s + d_lookahead);

    for (double s_q = s; s_q <= s_end; s_q += ds_step) {
        double kappa = eval_kappa(s_q);
        // Progressive lateral-grip safety margin on sharp turns/hairpins
        double hairpin_factor = 1.0 + 2.0 * std::max(0.0, kappa - 0.12);
        double a_lat_eff = params_.a_lat_max / hairpin_factor;
        double v_curv = std::sqrt(a_lat_eff / (kappa + 1e-4));

        // On open paths from live perception/planning, guard the visible horizon end
        if (is_open && (s_total - s_q) < 0.75) {
            v_curv = std::min(v_curv, 5.5);
        }

        double ds = std::max(0.0, s_q - s);
        double v_entry = std::sqrt(v_curv * v_curv + 2.0 * a_brake * ds);
        v_safe = std::min(v_safe, v_entry);
    }

    return std::max(v_safe, 2.2);
}

// ─────────────────────────────────────────────────────────────────────────────
// setMPCProblem — build QP for all N+1 stages
// ─────────────────────────────────────────────────────────────────────────────

void MPC::setMPCProblem()
{
    // ── Arc-length-advancing references ─────────────────────────────────
    // Stage 0: closest-point projection (tells us where the car is on the track).
    // Stages 1-N: advance along the track at the car's speed.  This gives a
    // monotonically progressing sequence of reference points that the QP tracks
    // like a pure-pursuit target.  Unlike independent closest-point projection,
    // these references never "flip" when the car overshoots the track, which
    // eliminates the oscillation that plagues closest-point tracking.
    Eigen::Vector2d pos0(initial_guess_[0].xk.x, initial_guess_[0].xk.y);
    const double s0 = track_.projectOntoSpline(pos0);
    initial_guess_[0].xk.s = s0;

    const double s_max = track_.getTotalLength();
    const bool is_open = !track_.isClosedTrack();

    for (int i = 1; i <= N; i++) {
        // Use the predicted velocity profile from the initial guess (warm-start)
        // to advance the reference arc-length.
        double v_pred = std::max(std::abs(initial_guess_[i-1].xk.v), 1.0);
        double s_next = initial_guess_[i-1].xk.s + v_pred * Ts_;
        
        // For open tracks: clamp s to [0, s_max] — prevents references from
        // wrapping to the start of the track when the horizon extends past the end.
        // This is the primary fix for hairpin tracking failure.
        if (is_open) {
            s_next = std::min(s_next, s_max);
            s_next = std::max(s_next, 0.0);
        }
        initial_guess_[i].xk.s = s_next;
    }

    // ── Build QP stages ───────────────────────────────────────────────────
    for (int i = 0; i <= N; i++) {
        setStage(initial_guess_[i].xk,
                 initial_guess_[i].uk,
                 initial_guess_[i < N ? i+1 : i].xk,
                 i);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// setStage — populate one stage of the QP
// ─────────────────────────────────────────────────────────────────────────────

void MPC::setStage(const state &xk, const control &uk,
                   const state &xk1, const int time_step)
{
    auto &stg = stages_[time_step];

    // ── 1. Constraint counts ──────────────────────────────────────────────
    if (time_step == 0) {
        stg.ng = 0;
        stg.ns = 0;
    } else {
        stg.ng = NPC;
        stg.ns = NS;
    }

    // ── 2. Guard against near-zero velocity (numerical stability) ─────────
    state xk_nz  = xk;
    if (std::abs(xk_nz.v) < 0.1) xk_nz.v = 0.1;

    // ── 3. Linearise dynamics: x_{k+1} = A*x_k + B*u_k + g ──────────────
    // BicycleModel::linearize already returns discrete-time (A_d, B_d)
    Eigen::MatrixXd A_d(NX, NX), B_d(NX, NU);
    model_->linearize(xk_nz, uk, A_d, B_d);

    // Affine offset: g = f(x_k, u_k) - A*x_k - B*u_k
    // This MUST be computed using the actual non-linear step, NOT the initial guess for xk1,
    // otherwise the solver will try to force physically impossible jumps if the initial guess is off-track.
    Eigen::VectorXd f_xk_uk = model_->step(xk_nz, uk, Ts_);
    StateVector x_next_vec = f_xk_uk.head<NX>();
    StateVector xk_vec  = StateToVector(xk_nz);
    ControlVector uk_vec = ControlToVector(uk);
    StateVector g_phys = x_next_vec - A_d * xk_vec - B_d * uk_vec;

    // Apply QP state/control normalization: x = Tx * x_tilde, u = Tu * u_tilde
    stg.lin_model.A = tx_inv_.asDiagonal() * A_d * tx_.asDiagonal();
    stg.lin_model.B = tx_inv_.asDiagonal() * B_d * tu_.asDiagonal();
    stg.lin_model.g = tx_inv_.cwiseProduct(g_phys);

    // ── 4. Cost matrices & lookahead speed target ─────────────────────────
    const double v_safe_k = computeSafeSpeedAt(xk_nz.s);
    // Pass full state struct to preserve s field for track reference lookup
    mpc_controller::CostMatrix cm = cost_->getCost(track_, xk_nz, time_step, v_safe_k);

    stg.cost_mat.Q = tx_.asDiagonal() * cm.Q * tx_.asDiagonal();
    stg.cost_mat.R = tu_.asDiagonal() * cm.R * tu_.asDiagonal();
    stg.cost_mat.S = tx_.asDiagonal() * cm.S * tu_.asDiagonal();
    stg.cost_mat.q = tx_.cwiseProduct(cm.q);
    stg.cost_mat.r = tu_.cwiseProduct(cm.r);
    stg.cost_mat.Z = cm.Z;
    stg.cost_mat.z = cm.z;

    // ── 5. State box bounds [x, y, theta, delta, v] ───────────────────────
    // ConstraintSet returns 4-D [x, y, theta, delta]; append v separately.
    Eigen::Vector4d slb = constraints_->getStateLowerBounds();
    Eigen::Vector4d sub = constraints_->getStateUpperBounds();

    // Enforce lookahead-safe speed (plus steering traction limit) as upper bound,
    // with a braking-feasibility floor so the QP never becomes infeasible.
    double v_stage_max = params_.v_max;
    if (time_step > 0) {
        double v_steer_lim = params_.v_max;
        if (std::abs(xk_nz.delta) > 0.05 && params_.a_lat_max > 0.0) {
            v_steer_lim = std::sqrt(
                params_.a_lat_max * params_.wheelbase / std::abs(std::tan(xk_nz.delta)));
        }
        double v_bound = std::min(v_safe_k, std::max(v_steer_lim, 2.5));
        double v_brake_floor = std::max(
            0.0, initial_guess_[0].xk.v + 0.85 * params_.a_min * Ts_ * time_step);
        v_stage_max = std::min(params_.v_max, std::max(v_bound, v_brake_floor));
    }

    StateVector l_x_phys, u_x_phys;
    l_x_phys << slb(0), slb(1), slb(2), slb(3), params_.v_min;
    u_x_phys << sub(0), sub(1), sub(2), sub(3), v_stage_max;
    stg.l_bounds_x = tx_inv_.cwiseProduct(l_x_phys);
    stg.u_bounds_x = tx_inv_.cwiseProduct(u_x_phys);

    // ── 6. Input box bounds [acceleration, delta_dot] ─────────────────────
    // Anti-slide traction-circle cap: reduce positive throttle when steering hard
    const double steer_ratio = std::min(
        1.0, std::abs(xk_nz.delta) / std::max(params_.delta_max, 1e-3));
    const double a_stage_max =
        params_.a_max * std::max(0.25, 1.0 - 0.75 * steer_ratio * steer_ratio);

    ControlVector l_u_phys, u_u_phys;
    l_u_phys << params_.a_min, params_.delta_dot_min;
    u_u_phys << a_stage_max,   params_.delta_dot_max;
    stg.l_bounds_u = tu_inv_.cwiseProduct(l_u_phys);
    stg.u_bounds_u = tu_inv_.cwiseProduct(u_u_phys);

    // ── 7. Polytopic constraints (track boundaries, non-first stages) ──────
    if (time_step != 0) {
        // hpipm-cpp convention: l_g <= C*x + D*u <= u_g  (C=state, D=input)
        // mpcc::Stage stores D (NPC×NX state) and C (NPC×NU input) with same
        // semantics when we swap before passing to hpipm (done in hpipm_interface).
        stg.D.setZero();   // (NPC×NX) — state constraint rows
        stg.C.setZero();   // (NPC×NU) — input constraint rows
        stg.l_g.setConstant(-mpcc::INF);
        stg.u_g.setConstant( mpcc::INF);

        // Row 0: track boundary (normal direction ⊥ centerline)
        // Because hpipm-cpp treats polytopic constraints as hard constraints,
        // expand the corridor smoothly if the car is currently near/outside the
        // boundary so the QP stays feasible and pulls the car back to centerline.
        TrackConstraint tc = track_constraints_.getTrackConstraints(
                                 track_, xk_nz.s);
        const Eigen::Vector2d pos0_xy(initial_guess_[0].xk.x, initial_guess_[0].xk.y);
        const Eigen::Vector2d ref0_xy = track_.getPosition(initial_guess_[0].xk.s);
        const double curr_lat = (pos0_xy - ref0_xy).norm();
        const double r_min_track = std::min(params_.r_inner, params_.r_outer);
        const double excess = std::max(0.0, curr_lat - r_min_track + 0.5);
        const double relax = excess * std::exp(-0.15 * static_cast<double>(time_step));

        stg.D(0, 0) = tc.C(0, 0) * tx_(0);   // normal_x * norm_x
        stg.D(0, 1) = tc.C(0, 1) * tx_(1);   // normal_y * norm_y
        stg.l_g(0)  = tc.lower - relax;
        stg.u_g(0)  = tc.upper + relax;

        // Soft-constraint slack bounds (allow small violations)
        stg.l_bounds_s.setConstant(-mpcc::INF);
        stg.u_bounds_s.setConstant( mpcc::INF);
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Initial guess management
// ─────────────────────────────────────────────────────────────────────────────

void MPC::updateInitialGuess(const state &x0)
{
    // Standard receding-horizon shift: move all N+1 entries left by one
    for (int i = 0; i < N; i++) {
        initial_guess_[i] = initial_guess_[i + 1];
    }
    // Fix slot 0 to the current measured state
    initial_guess_[0].xk = x0;
    initial_guess_[0].uk.setZero();

    // ── Dynamics-consistent forward propagation ───────────────────────────
    // After shifting, stages 1-N may be inconsistent with stage 0 (e.g.
    // stage 0 is off-track while stages 1-N are on-track from the old QP
    // solution).  This causes the affine offset g in the QP dynamics to be
    // unrealistically large, preventing the solver from correcting lateral
    // errors.  Re-propagate the states forward using the warm-started
    // controls so that g ≈ 0 and the cost linearisation is accurate.
    for (int i = 0; i < N; i++) {
        // Save the old s value before overwriting with VectorToState
        double s_prev = initial_guess_[i].xk.s;
        
        Eigen::VectorXd x_next = model_->step(
            initial_guess_[i].xk, initial_guess_[i].uk, Ts_);
        initial_guess_[i + 1].xk = VectorToState(x_next.head<NX>());
        
        // VectorToState zeroes the s field (it's not part of the 5D state vector).
        // Re-project the propagated (x,y) onto the track to get a valid s.
        Eigen::Vector2d pos_next(initial_guess_[i + 1].xk.x, initial_guess_[i + 1].xk.y);
        initial_guess_[i + 1].xk.s = track_.projectOntoSpline(pos_next, s_prev);
    }

    unwrapInitialGuess();
}

void MPC::generateNewInitialGuess(const state &x0)
{
    initial_guess_[0].xk = x0;
    
    // FIX: x0.s is uninitialized from the node. We must project the actual (x,y)
    // onto the track to find the starting arc-length, otherwise the guess will
    // start at s=0 (which is the origin (0,0) of the track).
    if (params_.horizon > 0) {
        Eigen::Vector2d pos0(x0.x, x0.y);
        initial_guess_[0].xk.s = track_.projectOntoSpline(pos0);
    }
    
    initial_guess_[0].uk.setZero();

    // Use actual velocity for realistic initial guess (not ref_velocity which may
    // far exceed current speed and create ill-conditioned QP)
    const double v_guess = std::max(x0.v, 1.0);

    for (int i = 1; i <= N; i++) {
        initial_guess_[i].xk.setZero();
        initial_guess_[i].uk.setZero();

        // Simple constant-velocity forward projection along arc-length
        initial_guess_[i].xk.s = initial_guess_[i-1].xk.s
                                  + Ts_ * v_guess;
        initial_guess_[i].xk.v = v_guess;

        // Project onto 2-D track when spline is initialised
        if (params_.horizon > 0) {
            double s_i = initial_guess_[i].xk.s;
            Eigen::Vector2d pos  = track_.getPosition(s_i);
            Eigen::Vector2d dpos = track_.getDerivative(s_i);
            initial_guess_[i].xk.x     = pos(0);
            initial_guess_[i].xk.y     = pos(1);
            initial_guess_[i].xk.theta = std::atan2(dpos(1), dpos(0));
        }
    }
    unwrapInitialGuess();
    valid_initial_guess_ = true;
}

void MPC::unwrapInitialGuess()
{
    const double L = track_.getTotalLength();
    const bool is_open = !track_.isClosedTrack();
    
    for (int i = 1; i <= N; i++) {
        double dtheta = initial_guess_[i].xk.theta
                      - initial_guess_[i-1].xk.theta;
        if (dtheta < -M_PI) initial_guess_[i].xk.theta += 2.0 * M_PI;
        if (dtheta >  M_PI) initial_guess_[i].xk.theta -= 2.0 * M_PI;

        if (L > 0.0) {
            if (is_open) {
                // Open track: clamp s to [0, L] — no wrap-around
                initial_guess_[i].xk.s = std::max(0.0, std::min(initial_guess_[i].xk.s, L));
            } else {
                // Closed track: periodic unwrap
                double ds = initial_guess_[i].xk.s - initial_guess_[i-1].xk.s;
                if (ds >  L * 0.5) initial_guess_[i].xk.s -= L;
                if (ds < -L * 0.5) initial_guess_[i].xk.s += L;
            }
        }
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// SQP blending
// ─────────────────────────────────────────────────────────────────────────────

std::array<OptVariables, N+1> MPC::sqpSolutionUpdate(
    const std::array<OptVariables, N+1> &last_solution,
    const std::array<OptVariables, N+1> &current_solution)
{
    std::array<OptVariables, N+1> out;
    for (int i = 0; i <= N; i++) {
        StateVector   cx = StateToVector(current_solution[i].xk);
        StateVector   lx = StateToVector(last_solution[i].xk);
        ControlVector cu = ControlToVector(current_solution[i].uk);
        ControlVector lu = ControlToVector(last_solution[i].uk);

        out[i].xk = VectorToState  (sqp_mixing_ * cx + (1.0 - sqp_mixing_) * lx);
        out[i].uk = VectorToControl(sqp_mixing_ * cu + (1.0 - sqp_mixing_) * lu);
    }
    return out;
}

// ─────────────────────────────────────────────────────────────────────────────
// extractOptVar — helper: mpcc::OptVariables → mpc_controller::OptVariables
// ─────────────────────────────────────────────────────────────────────────────

OptVariables MPC::extractOptVar(const mpcc::OptVariables &o)
{
    OptVariables v;
    v.xk = o.xk;
    v.uk = o.uk;
    return v;
}

// ─────────────────────────────────────────────────────────────────────────────
// runMPC — main entry point
// ─────────────────────────────────────────────────────────────────────────────

MPCReturn MPC::runMPC(state &x0)
{
    auto t1 = std::chrono::high_resolution_clock::now();
    int solver_status = -1;

    // ── Project state onto track spline ──────────────────────────────────
    Eigen::Vector2d x0_pos(x0.x, x0.y);
    x0.s = track_.projectOntoSpline(x0_pos);
    x0.unwrapTheta();

    // ── Warm-start or fresh initial guess ─────────────────────────────────
    if (valid_initial_guess_) {
        updateInitialGuess(x0);
    } else {
        generateNewInitialGuess(x0);
    }

    // ── SQP iterations ────────────────────────────────────────────────────
    n_no_solves_sqp_ = 0;
    std::array<OptVariables, N+1> last_guess = initial_guess_;

    for (int iter = 0; iter < n_sqp_; iter++) {
        setMPCProblem();

        // Call solver in normalized coordinates
        state x0_norm = VectorToState(tx_inv_.cwiseProduct(StateToVector(x0)));
        x0_norm.s = x0.s;
        std::array<mpcc::OptVariables, N+1> raw_sol =
            solver_->solveMPC(stages_, x0_norm, &solver_status);

        if (solver_status != 0) {
            n_no_solves_sqp_++;
            static int fail_log = 0;
            if (fail_log++ % 20 == 0)
                std::cerr << "[MPC] Solver failed (status=" << solver_status
                          << ") fails=" << n_non_solves_ << "/" << n_reset_ << "\n";
        } else {
            // Unscale solver output back to physical units
            for (int i = 0; i <= N; i++) {
                raw_sol[i].xk = VectorToState(tx_.cwiseProduct(StateToVector(raw_sol[i].xk)));
                raw_sol[i].xk.s = initial_guess_[i].xk.s;
                raw_sol[i].uk = VectorToControl(tu_.cwiseProduct(ControlToVector(raw_sol[i].uk)));
            }
            optimal_solution_ = raw_sol;

            // Convert to initial_guess_ format for next SQP iteration
            std::array<OptVariables, N+1> current_guess;
            for (int i = 0; i <= N; i++) {
                current_guess[i] = extractOptVar(optimal_solution_[i]);
            }

            // SQP step: blend with previous iterate (skip blend on first pass)
            if (iter > 0) {
                initial_guess_ = sqpSolutionUpdate(last_guess, current_guess);
            } else {
                initial_guess_ = current_guess;
            }
            last_guess = initial_guess_;
        }
    }

    // ── Failure tracking ──────────────────────────────────────────────────
    const int max_fails = std::max(n_sqp_ - 1, 1);
    if (n_no_solves_sqp_ >= max_fails) {
        n_non_solves_++;
    } else {
        n_non_solves_ = 0;
    }
    // If ALL SQP iterations failed in this call, immediately regenerate
    // the initial guess from current state. This prevents the stale-trajectory
    // drift that causes circling in hairpins.
    if (n_no_solves_sqp_ >= n_sqp_ || n_non_solves_ >= n_reset_) {
        valid_initial_guess_ = false;
        std::cerr << "[MPC] Resetting initial guess (fails=" << n_non_solves_ << ")\n";
    }

    // ── Timing ────────────────────────────────────────────────────────────
    auto t2 = std::chrono::high_resolution_clock::now();
    double time_mpc = std::chrono::duration<double>(t2 - t1).count();

    // ── Lateral error for diagnostics ─────────────────────────────────────
    Eigen::Vector2d ref_pos = track_.getPosition(x0.s);
    double lat_err = (Eigen::Vector2d(x0.x, x0.y) - ref_pos).norm();

    return { initial_guess_[0].uk, initial_guess_, time_mpc, lat_err };
}

// ─────────────────────────────────────────────────────────────────────────────
// setTrack
// ─────────────────────────────────────────────────────────────────────────────

void MPC::setTrack(const Eigen::VectorXd &X, const Eigen::VectorXd &Y)
{
    track_.generateSpline(X, Y);
    std::cout << "[MPC] Track spline generated: "
              << X.size() << " pts, total_length="
              << track_.getTotalLength() << " m, r_inner="
              << params_.r_inner << " r_outer=" << params_.r_outer << "\n";
}

} // namespace mpc_controller
