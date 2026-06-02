"""Camera-only autonomous frontier exploration for the stereo_robot AMR.

Pipeline:
    depth image --(depthimage_to_laserscan)--> /scan
    /scan + odom TF --(slam_toolbox)--> /map (+ map->odom TF)
    /map + /scan --(Nav2)--> /cmd_vel  (planning + obstacle avoidance)
    global costmap --(explore_lite)--> frontier goals -> Nav2

The depth sensor publishes in frame `stereo_robot/base_link/camera_depth`
(Gazebo body convention, +X forward). We publish a static transform that
places that frame at the sensor pose with the standard *optical* rotation
(rpy = -90, 0, -90) so the synthesized scan projects correctly into the world.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


CONFIG = "/app/config"
# Gazebo body frame the depth image is stamped with (+X forward, optical data).
DEPTH_FRAME = "stereo_robot/base_link/camera_depth"
# Frame the synthesized LaserScan is published in. depthimage_to_laserscan
# emits in LASER convention (angle 0 -> +X forward, +angle -> +Y left), so this
# frame must be x-forward / z-up like base_link -- NOT the camera optical frame.
SCAN_FRAME = "camera_depth_scan"


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")

    nav2_bringup_dir = get_package_share_directory("nav2_bringup")

    # Drive the robot into the map; exits when the base is in-bounds.
    bootstrap = ExecuteProcess(
        cmd=["python3", "/app/launch/explore_bootstrap.py"],
        output="screen",
    )

    # Frontier exploration -- started only after the bootstrap exits, so it
    # never starts while the robot is "out of costmap bounds" (which would make
    # explore_lite quit permanently).
    explore = Node(
        package="explore_lite",
        executable="explore",
        name="explore_node",
        output="screen",
        parameters=[
            os.path.join(CONFIG, "exploration", "explore.yaml"),
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),

        # --- Static TF: base_link -> depth optical frame (for the raw depth image) ---
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_depth_optical",
            arguments=[
                "--x", "0.21", "--y", "0.0", "--z", "0.05",
                "--roll", "-1.5708", "--pitch", "0.0", "--yaw", "-1.5708",
                "--frame-id", "base_link",
                "--child-frame-id", DEPTH_FRAME,
            ],
        ),

        # --- Static TF: base_link -> scan frame (x-forward, identity rotation) ---
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_depth_scan",
            arguments=[
                "--x", "0.21", "--y", "0.0", "--z", "0.05",
                "--frame-id", "base_link",
                "--child-frame-id", SCAN_FRAME,
            ],
        ),

        # --- Depth image -> /scan ---
        Node(
            package="depthimage_to_laserscan",
            executable="depthimage_to_laserscan_node",
            name="depthimage_to_laserscan",
            parameters=[{
                "use_sim_time": use_sim_time,
                "output_frame": SCAN_FRAME,
                "scan_height": 10,
                "range_min": 0.2,
                "range_max": 18.0,
            }],
            remappings=[
                ("depth", "/front_stereo_camera/depth/image"),
                ("depth_camera_info", "/front_stereo_camera/depth/camera_info"),
                ("scan", "/scan"),
            ],
        ),

        # --- 2D SLAM: /scan + odom -> /map (+ map->odom TF) ---
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[
                os.path.join(CONFIG, "slam_toolbox", "mapper_online_async.yaml"),
                {"use_sim_time": use_sim_time},
            ],
        ),

        # --- Nav2 (controller, planner, behaviors, bt_navigator, smoother, ...) ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, "launch", "navigation_launch.py")
            ),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "autostart": "true",
                "params_file": os.path.join(CONFIG, "nav2", "nav2_params.yaml"),
            }.items(),
        ),

        # --- Bootstrap motion, then frontier exploration on its exit ---
        bootstrap,
        RegisterEventHandler(
            OnProcessExit(target_action=bootstrap, on_exit=[explore]),
        ),
    ])
