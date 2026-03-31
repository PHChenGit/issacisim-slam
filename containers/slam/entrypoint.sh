#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /root/colcon_ws/install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/cyclonedds.xml

# ORB-SLAM3 and Pangolin libraries
export LD_LIBRARY_PATH=/opt/ORB_SLAM3/lib:/usr/local/lib:${LD_LIBRARY_PATH}

echo "[INFO] Waiting for Isaac Sim stereo camera topics..."
until ros2 topic list 2>/dev/null | grep -q "front_stereo_camera"; do
    sleep 2
    echo "  ...waiting for topics"
done
echo "[INFO] Isaac Sim topics detected."

VOCAB="/opt/ORB_SLAM3/Vocabulary/ORBvoc.txt"
CONFIG="/root/config/carter_stereo.yaml"

# Use mounted config if available, else fallback to baked-in
if [ -f /app/config/orbslam3/carter_stereo.yaml ]; then
    CONFIG="/app/config/orbslam3/carter_stereo.yaml"
fi

echo "[INFO] Starting ORB-SLAM3 via launch file..."
echo "  Vocabulary: ${VOCAB}"
echo "  Config:     ${CONFIG}"

# Use launch file if mounted (includes static TF map->odom and use_sim_time)
LAUNCH_FILE="/app/launch/slam_system.launch.py"
if [ -f "${LAUNCH_FILE}" ]; then
    echo "  Launch:     ${LAUNCH_FILE}"
    exec ros2 launch "${LAUNCH_FILE}" \
        vocab_path:="${VOCAB}" \
        config_path:="${CONFIG}" \
        use_sim_time:=true
else
    # Fallback: direct ros2 run (no static TF, no use_sim_time)
    echo "[WARN] Launch file not found, running directly without use_sim_time"
    exec ros2 run orbslam3 stereo \
        "${VOCAB}" \
        "${CONFIG}" \
        false \
        --ros-args \
        -r /cam0/image_raw:=/front_stereo_camera/left/image_raw \
        -r /cam1/image_raw:=/front_stereo_camera/right/image_raw
fi
