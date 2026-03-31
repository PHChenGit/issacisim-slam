"""
ROS2 launch file for the ORB-SLAM3 stereo SLAM system.

Launches:
  - ORB-SLAM3 stereo node with topic remapping
  - Static TF publisher: map -> odom (identity)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Arguments
        DeclareLaunchArgument(
            'vocab_path',
            default_value='/opt/ORB_SLAM3/Vocabulary/ORBvoc.txt',
            description='Path to ORB vocabulary file'),

        DeclareLaunchArgument(
            'config_path',
            default_value='/root/config/carter_stereo.yaml',
            description='Path to ORB-SLAM3 stereo config YAML'),

        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time from /clock topic'),

        # ORB-SLAM3 stereo node
        ExecuteProcess(
            cmd=[
                'ros2', 'run', 'orbslam3', 'stereo',
                LaunchConfiguration('vocab_path'),
                LaunchConfiguration('config_path'),
                'false',  # images are NOT pre-rectified (Isaac Sim = ideal pinhole)
                '--ros-args',
                '-r', '/cam0/image_raw:=/front_stereo_camera/left/image_raw',
                '-r', '/cam1/image_raw:=/front_stereo_camera/right/image_raw',
                '-p', 'use_sim_time:=true',
            ],
            output='screen',
        ),

        # Static TF: map -> odom (identity transform)
        # SLAM provides map->camera; this bridges the Nav2 convention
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
