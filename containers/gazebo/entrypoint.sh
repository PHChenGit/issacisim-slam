#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/cyclonedds.xml
export IGN_GAZEBO_RESOURCE_PATH=/app/config/gazebo:${IGN_GAZEBO_RESOURCE_PATH}

WORLD="${WORLD:-/app/config/gazebo/stereo_world.sdf}"
WORLD_NAME="${WORLD_NAME:-stereo_world}"   # must match <world name=...> in the SDF

# ------------------------------------------------------------
# ros_gz parameter_bridge
#   @  bidirectional      [  GZ -> ROS        ]  ROS -> GZ
# Camera topics are named in the SDF so they arrive in ROS
# exactly where ORB-SLAM3 expects them -- no remap needed.
# Only /clock is remapped (Gazebo scopes it under the world).
# ------------------------------------------------------------
echo "[INFO] Starting ros_gz parameter_bridge..."
ros2 run ros_gz_bridge parameter_bridge \
    "/world/${WORLD_NAME}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock" \
    "/front_stereo_camera/left/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image" \
    "/front_stereo_camera/left/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo" \
    "/front_stereo_camera/right/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image" \
    "/front_stereo_camera/right/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo" \
    "/front_stereo_camera/depth/image@sensor_msgs/msg/Image[ignition.msgs.Image" \
    "/front_stereo_camera/depth/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo" \
    "/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist" \
    "/model/stereo_robot/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry" \
    "/model/stereo_robot/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V" \
    --ros-args \
    -r "/world/${WORLD_NAME}/clock:=/clock" \
    -r "/model/stereo_robot/odometry:=/odom" \
    -r "/model/stereo_robot/tf:=/tf" &
BRIDGE_PID=$!

# Stop the bridge when Gazebo exits
trap 'kill ${BRIDGE_PID} 2>/dev/null || true' EXIT

# ------------------------------------------------------------
# Gazebo Fortress
#   -r run unpaused   HEADLESS=1 -> server-only with sensor rendering
# ------------------------------------------------------------
if [ "${HEADLESS:-0}" = "1" ]; then
    echo "[INFO] Launching Gazebo Fortress (headless) world: ${WORLD}"
    ign gazebo -s -r -v 3 --headless-rendering "${WORLD}"
else
    echo "[INFO] Launching Gazebo Fortress (GUI) world: ${WORLD}"
    ign gazebo -r -v 3 "${WORLD}"
fi
