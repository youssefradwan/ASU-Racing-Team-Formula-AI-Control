"""
full_system.launch.py — Unified launch file for the MPC Controller stack

Default mode (full standalone simulation):
  • bicycle_sim.launch.py     (bicycle simulator + /path + /carmaker/Odometry)
  • mpc_controller.launch.py  (MPC controller node)
  • visualizer.launch.py      (mpc_visualizer + RViz)

Usage examples:
  # Default: full simulation (bicycle_sim + mpc_controller + visualizer)
  ros2 launch mpc_controller full_system.launch.py

  # Headless simulation (no RViz/visualizer)
  ros2 launch mpc_controller full_system.launch.py use_viz:=false

  # Custom track CSV and initial speed
  ros2 launch mpc_controller full_system.launch.py track_csv:=/abs/path/to/track.csv initial_v:=3.0

  # External simulator / CarMaker mode (disable bicycle_sim, enable standalone track_publisher)
  ros2 launch mpc_controller full_system.launch.py use_sim:=false use_track_pub:=true

  # External simulator that already publishes /path (MPC + visualizer only)
  ros2 launch mpc_controller full_system.launch.py use_sim:=false use_track_pub:=false
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('mpc_controller')
    launch_dir = os.path.join(pkg_dir, 'launch')
    default_track = os.path.join(pkg_dir, 'config', 'track.csv')

    # ── Launch arguments ─────────────────────────────────────────────────
    use_sim_arg = DeclareLaunchArgument(
        'use_sim',
        default_value='true',
        description='Launch standalone bicycle_simulator (set false for CarMaker / real car)',
    )
    use_track_pub_arg = DeclareLaunchArgument(
        'use_track_pub',
        default_value='false',
        description='Launch standalone track_csv_publisher (enable when use_sim:=false and external sim does not publish /path)',
    )
    use_viz_arg = DeclareLaunchArgument(
        'use_viz',
        default_value='true',
        description='Launch mpc_visualizer + RViz',
    )
    csv_enabled_arg = DeclareLaunchArgument(
        'csv_enabled',
        default_value='true',
        description='Enable lap CSV logging in mpc_controller_node (true/false)',
    )
    track_csv_arg = DeclareLaunchArgument(
        'track_csv',
        default_value=default_track,
        description='Path to track centerline CSV (x,y per row)',
    )
    initial_v_arg = DeclareLaunchArgument(
        'initial_v',
        default_value='2.0',
        description='Initial vehicle speed for bicycle_simulator [m/s]',
    )
    frame_id_arg = DeclareLaunchArgument(
        'frame_id',
        default_value='map',
        description='ROS frame_id for track_csv_publisher',
    )
    publish_rate_arg = DeclareLaunchArgument(
        'publish_rate_hz',
        default_value='1.0',
        description='Publish rate [Hz] for track_csv_publisher',
    )

    # ── Included launch files ────────────────────────────────────────────
    bicycle_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'bicycle_sim.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_sim')),
        launch_arguments=[
            ('track_csv', LaunchConfiguration('track_csv')),
            ('initial_v', LaunchConfiguration('initial_v')),
        ],
    )

    track_pub_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'track_publisher.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_track_pub')),
        launch_arguments=[
            ('csv_path', LaunchConfiguration('track_csv')),
            ('frame_id', LaunchConfiguration('frame_id')),
            ('publish_rate_hz', LaunchConfiguration('publish_rate_hz')),
        ],
    )

    mpc_controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'mpc_controller.launch.py')
        ),
        launch_arguments=[
            ('csv_enabled', LaunchConfiguration('csv_enabled')),
        ],
    )

    visualizer_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'visualizer.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_viz')),
    )

    return LaunchDescription([
        use_sim_arg,
        use_track_pub_arg,
        use_viz_arg,
        csv_enabled_arg,
        track_csv_arg,
        initial_v_arg,
        frame_id_arg,
        publish_rate_arg,
        bicycle_sim_launch,
        track_pub_launch,
        mpc_controller_launch,
        visualizer_launch,
    ])

