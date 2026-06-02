"""
ROS 2 launch file for the SuperPoint + LightGlue stereo SLAM node.

Runs the node as a plain python process (it is a single-file rclpy node, no
colcon package needed) and publishes a static map -> odom identity TF to match
the Nav2 convention used by the ORB-SLAM3 launch file.

Usage:
  ros2 launch superpoint_slam.launch.py \
      params_file:=/app/config/superpoint_slam/superpoint_stereo.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'node_path',
            default_value='/opt/superpoint_slam/superpoint_slam/stereo_slam_node.py',
            description='Path to the stereo SLAM node script'),

        DeclareLaunchArgument(
            'params_file',
            default_value='/opt/config/superpoint_slam/superpoint_stereo.yaml',
            description='Path to the SuperPoint SLAM params YAML'),

        # SuperPoint + LightGlue stereo SLAM node.
        ExecuteProcess(
            cmd=[
                'python3', LaunchConfiguration('node_path'),
                '--ros-args',
                '--params-file', LaunchConfiguration('params_file'),
            ],
            output='screen',
        ),

        # Static TF: map -> odom (identity), same bridge as the ORB-SLAM3 stack.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'map',
                '--child-frame-id', 'odom',
            ],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
