// NOTE: nlohmann/json.hpp must be included BEFORE mpc_controller_node.h to
// avoid a conflict with the macro  #define N <horizon>  in config.h.
#include "nlohmann/json.hpp"
using json = nlohmann::json;

#include "mpc_controller_node.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <filesystem>
#include <sys/stat.h>

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// Helper: open and parse a JSON file; returns empty object on any error
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
static json loadJson(const std::string& path, rclcpp::Logger log)
{
    std::ifstream f(path);
    if (!f.is_open()) {
        RCLCPP_WARN(log, "Cannot open JSON file: %s", path.c_str());
        return json{};
    }
    try {
        return json::parse(f);
    } catch (const json::exception& e) {
        RCLCPP_ERROR(log, "JSON parse error in %s: %s", path.c_str(), e.what());
        return json{};
    }
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// CONSTRUCTOR
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
MPCControllerNode::MPCControllerNode()
    : Node("mpc_controller"),
      x_meas_(0.0), y_meas_(0.0), theta_meas_(0.0),
      v_meas_(0.0), delta_meas_(0.0),
      delta_dot_(0.0), a_(0.0),
      delta_ref_(0.0), v_ref_(0.0),
      has_reference_path_(false), track_set_(false),
      autonomous_mode_(true),
      control_dt_(0.01), control_frequency_(100.0),
      max_steering_angle_(0.6109), max_velocity_(15.0)
{
    // ─── ROS 2 PARAMETERS (file paths + CSV settings from launch file) ──────
    const std::string cfg_dir =
        ament_index_cpp::get_package_share_directory("mpc_controller") + "/config/";
    declare_parameter("nodes_path",  cfg_dir + "nodes.json");
    declare_parameter("model_path",  cfg_dir + "model.json");
    declare_parameter("costs_path",  cfg_dir + "cost.json");
    declare_parameter("bounds_path", cfg_dir + "bounds.json");
    declare_parameter("norm_path",   cfg_dir + "normalization.json");
    declare_parameter("csv_enabled", true);
    declare_parameter("csv_lap_dir", std::string("/tmp/lap_tests"));

    const std::string nodes_path  = get_parameter("nodes_path").as_string();
    const std::string bounds_path = get_parameter("bounds_path").as_string();

    mpc_controller::PathToJson paths{
        get_parameter("model_path").as_string(),
        bounds_path,
        get_parameter("costs_path").as_string(),
        get_parameter("norm_path").as_string()
    };

    csv_enabled_ = get_parameter("csv_enabled").as_bool();
    csv_lap_dir_ = get_parameter("csv_lap_dir").as_string();

    // ─── LOAD nodes.json: topic names + control frequency ─────────────────
    const json nodes_cfg  = loadJson(nodes_path,  get_logger());
    const json topics     = nodes_cfg.value("topics",     json{});
    const json ros_params = nodes_cfg.value("ros_params", json{});

    const std::string t_odom = topics.value("odometry",       "/carmaker/Odometry");
    const std::string t_ackr = topics.value("ackermann_cmd",  "/ackr");
    const std::string t_path = topics.value("reference_path", "/path");
    const std::string t_pred = topics.value("predicted_path", "/mpc/predicted_path");

    control_frequency_ = ros_params.value("control_frequency", 100.0);

    // ─── LOAD bounds.json: steering and velocity limits ──────────────────
    const json bounds_cfg = loadJson(bounds_path, get_logger());
    max_steering_angle_  = bounds_cfg.value("delta_max", 0.6109);
    max_velocity_        = bounds_cfg.value("v_max",     15.0);

    control_dt_ = 1.0 / control_frequency_;

    RCLCPP_INFO(get_logger(), "nodes.json : %s", nodes_path.c_str());
    RCLCPP_INFO(get_logger(), "Topics     : odom=%s  cmd=%s  path=%s",
        t_odom.c_str(), t_ackr.c_str(), t_path.c_str());
    RCLCPP_INFO(get_logger(), "Limits     : max_delta=%.4f rad  max_v=%.1f m/s",
        max_steering_angle_, max_velocity_);

    if (csv_enabled_) {
        initCsvLogger(csv_lap_dir_);
    }

    // ─── MPC SOLVER ─────────────────────────────────────────────────────
    mpc_ = std::make_unique<mpc_controller::MPC>(
        3 /*n_sqp*/, 5 /*n_reset*/, 1.0 /*sqp_mix*/, control_dt_, paths);

    // ─── PUBLISHERS ─────────────────────────────────────────────────────
    ackermann_cmd_pub_ =
        create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            t_ackr, rclcpp::QoS(10));

    predicted_path_pub_ = create_publisher<nav_msgs::msg::Path>(
        t_pred, rclcpp::QoS(10));

    // ─── SUBSCRIBERS ────────────────────────────────────────────────────
    // Odometry (SensorDataQoS = Best Effort, compatible with both Best Effort
    // publishers like ASURT CARLA bridge and Reliable publishers like CarMaker)
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        t_odom, rclcpp::SensorDataQoS(),
        std::bind(&MPCControllerNode::odomCallback, this, std::placeholders::_1));

    // Track centerline arrives via reference_path topic (Volatile QoS, compatible
    // with both Volatile live planners like ASURT and Transient Local publishers)
    reference_path_sub_ = create_subscription<nav_msgs::msg::Path>(
        t_path, rclcpp::QoS(10),
        std::bind(&MPCControllerNode::pathCallback, this, std::placeholders::_1));

    // ASURT bridge autonomous-mode flag (defaults true if not published)
    autonomous_mode_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/sim/feedback/autonomous_mode", rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            if (!msg->data && autonomous_mode_) {
                RCLCPP_INFO(get_logger(), "Autonomous mode disabled — holding commands");
            } else if (msg->data && !autonomous_mode_) {
                RCLCPP_INFO(get_logger(), "Autonomous mode enabled — resuming MPC");
            }
            autonomous_mode_ = msg->data;
        });

    // ─── CONTROL TIMER ───────────────────────────────────────────────────
    using ns = std::chrono::nanoseconds;
    control_timer_ = create_wall_timer(
        std::chrono::duration_cast<ns>(std::chrono::duration<double>(control_dt_)),
        std::bind(&MPCControllerNode::controlLoop, this));

    RCLCPP_INFO(get_logger(),
        "MPC Controller (CarMaker) started: f=%.0f Hz, max_δ=%.4f rad, max_v=%.1f m/s",
        control_frequency_, max_steering_angle_, max_velocity_);
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// ODOMETRY CALLBACK  — position, heading, velocity from CarMaker
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
void MPCControllerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    x_meas_ = msg->pose.pose.position.x;
    y_meas_ = msg->pose.pose.position.y;
    // CarMaker publishes body-frame longitudinal speed in twist.linear.x
    v_meas_ = msg->twist.twist.linear.x;

    const auto& ori = msg->pose.pose.orientation;
    tf2::Quaternion q(ori.x, ori.y, ori.z, ori.w);
    double roll, pitch;
    tf2::Matrix3x3(q).getRPY(roll, pitch, theta_meas_);

    // Steering angle is not provided in CarMaker odometry.
    // delta_meas_ is updated from delta_ref_ in integrationLayer().
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// PATH CALLBACK — receives track centerline from /path topic
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
void MPCControllerNode::pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
    if (msg->poses.size() < 4) return;
    reference_path_     = *msg;
    has_reference_path_ = true;
    track_set_          = false;  // trigger spline re-fit
    RCLCPP_INFO(get_logger(), "Received reference path: %zu waypoints", msg->poses.size());
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// MAIN CONTROL LOOP — runs at control_frequency Hz
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
void MPCControllerNode::controlLoop()
{
    if (!autonomous_mode_) {
        v_ref_      = std::max(v_meas_, 0.0);
        delta_ref_  = 0.0;
        delta_meas_ = 0.0;
        return;
    }

    if (!has_reference_path_) {
        static int warn_count = 0;
        if (warn_count++ % 100 == 0)
            RCLCPP_WARN(get_logger(), "Waiting for /path reference trajectory...");
        return;
    }

    // Fit track spline once per new path message
    if (!track_set_) {
        const size_t n = reference_path_.poses.size();
        Eigen::VectorXd X(n), Y(n);
        for (size_t i = 0; i < n; ++i) {
            X(i) = reference_path_.poses[i].pose.position.x;
            Y(i) = reference_path_.poses[i].pose.position.y;
        }
        mpc_->setTrack(X, Y);
        track_set_ = true;
        RCLCPP_INFO(get_logger(), "Track spline fitted from %zu waypoints", n);
    }

    try {
        mpc_controller::state x0;
        x0.x     = x_meas_;
        x0.y     = y_meas_;
        x0.theta = theta_meas_;
        // FIX: Do not let the solver see negative velocities (rolling backward),
        // as it violates the hard v_min=0 constraint and causes HPIPM to crash.
        x0.v     = std::max(v_meas_, 0.0);
        x0.delta = delta_meas_;

        mpc_controller::MPCReturn result = mpc_->runMPC(x0);

        delta_dot_ = result.u0.delta_dot;
        a_         = result.u0.D_dot;

        integrationLayer();
        publishAckermannCommand();
        publishPredictedPath(result);

        if (csv_enabled_) writeCsvRow(x0, result);

        // Diagnostics at ~1 Hz
        static int log_count = 0;
        if (log_count++ % static_cast<int>(control_frequency_) == 0) {
            RCLCPP_INFO(get_logger(),
                "[MPC] meas: (x=%.2f, y=%.2f, θ=%.2f°, v=%.2f, δ=%.3f) "
                "cmd: (a=%.3f, δ̇=%.3f) ref: (v=%.2f, δ=%.3f) err=%.2fm t=%.1fms",
                x_meas_, y_meas_, theta_meas_ * 180.0 / M_PI, v_meas_, delta_meas_,
                a_, delta_dot_, v_ref_, delta_ref_,
                result.lateral_error, result.time_total * 1000.0);
        }

    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "MPC solve error: %s", e.what());
    }
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// INTEGRATION LAYER — convert MPC rate outputs to absolute reference commands
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
void MPCControllerNode::integrationLayer()
{
    // ─── STEERING ANGLE INTEGRATION ──────────────────────────────────────
    delta_ref_ = std::clamp(delta_meas_ + delta_dot_ * control_dt_,
                            -max_steering_angle_, max_steering_angle_);
    
    // ─── VELOCITY INTEGRATION ───────────────────────────────────────────
    // CARLA's Ackermann controller uses a proportional speed PID (kp=0.25), so
    // commanding a tiny step below v_meas barely engages the brakes. Give a
    // responsive braking lead when a_ < -0.5 so CARLA brakes hard before turns.
    const double v_meas_pos = std::max(v_meas_, 0.0);
    if (a_ < -0.5) {
        v_ref_ = std::clamp(v_meas_pos + a_ * 0.45, 0.0, max_velocity_);
    } else {
        const double v_base = std::min(v_ref_, v_meas_pos + 1.5);
        v_ref_ = std::clamp(v_base + a_ * control_dt_, 0.0, max_velocity_);
    }
    
    // Feed commanded steering back as measured (no direct steering sensor)
    delta_meas_ = delta_ref_;
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// PUBLISH: Ackermann command
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
void MPCControllerNode::publishAckermannCommand()
{
    ackermann_msgs::msg::AckermannDriveStamped cmd;
    cmd.header.stamp                  = now();
    cmd.header.frame_id               = "base_link";
    cmd.drive.steering_angle          = delta_ref_;
    cmd.drive.steering_angle_velocity = std::abs(delta_dot_);
    cmd.drive.speed                   = v_ref_;
    cmd.drive.acceleration            = a_;
    ackermann_cmd_pub_->publish(cmd);
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// PUBLISH: MPC predicted horizon path
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
void MPCControllerNode::publishPredictedPath(const mpc_controller::MPCReturn& result)
{
    nav_msgs::msg::Path path;
    path.header.stamp    = now();
    path.header.frame_id = "map";
    for (const auto& opt : result.mpc_horizon) {
        geometry_msgs::msg::PoseStamped ps;
        ps.header = path.header;
        ps.pose.position.x = opt.xk.x;
        ps.pose.position.y = opt.xk.y;
        tf2::Quaternion q;
        q.setRPY(0, 0, opt.xk.theta);
        ps.pose.orientation = tf2::toMsg(q);
        path.poses.push_back(ps);
    }
    predicted_path_pub_->publish(path);
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// CSV LOGGER: find next trial number, create directory, open file
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
void MPCControllerNode::initCsvLogger(const std::string& lap_dir)
{
    // Create directory if it doesn't exist
    std::error_code ec;
    std::filesystem::create_directories(lap_dir, ec);
    if (ec) {
        RCLCPP_WARN(get_logger(), "Cannot create lap dir '%s': %s",
                    lap_dir.c_str(), ec.message().c_str());
        return;
    }

    // Find next available trial number — never overwrites an existing file
    int trial = 1;
    while (true) {
        std::string candidate = lap_dir + "/trial" + std::to_string(trial) + ".csv";
        struct stat st{};
        if (stat(candidate.c_str(), &st) != 0) break;
        ++trial;
    }
    csv_output_path_ = lap_dir + "/trial" + std::to_string(trial) + ".csv";

    csv_file_.open(csv_output_path_, std::ios::out | std::ios::trunc);
    if (!csv_file_.is_open()) {
        RCLCPP_WARN(get_logger(), "Cannot open CSV log: %s", csv_output_path_.c_str());
        return;
    }
    csv_file_ << "time_s,x,y,theta_rad,v_ms,delta_rad,"
              << "acc_ms2,steering_rate_rads,s_m,lateral_error_m,solve_time_ms\n";
    csv_open_ = true;
    RCLCPP_INFO(get_logger(), "MPC CSV logger → %s", csv_output_path_.c_str());
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// CSV LOGGER: write one row per control step
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
void MPCControllerNode::writeCsvRow(const mpc_controller::state& x0,
                                    const mpc_controller::MPCReturn& result)
{
    if (!csv_open_) return;
    csv_file_ << std::fixed << std::setprecision(6)
              << now().seconds()              << ","
              << x0.x                         << ","
              << x0.y                         << ","
              << x0.theta                     << ","
              << x0.v                         << ","
              << x0.delta                     << ","
              << result.u0.D_dot              << ","
              << result.u0.delta_dot          << ","
              << x0.s                         << ","
              << result.lateral_error         << ","
              << result.time_total * 1000.0   << "\n";
    csv_file_.flush();
}

// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
// MAIN
// ―――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――――
int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MPCControllerNode>());
    rclcpp::shutdown();
    return 0;
}
