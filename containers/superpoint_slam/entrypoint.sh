#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/cyclonedds.xml

# Prefer live-mounted sources / config (for iteration) over the baked copies.
SRC_DIR=/opt/superpoint_slam
[ -d /app/superpoint_slam ] && SRC_DIR=/app/superpoint_slam
export PYTHONPATH=${SRC_DIR}:${PYTHONPATH}

PARAMS=/opt/config/superpoint_slam/superpoint_stereo.yaml
[ -f /app/config/superpoint_slam/superpoint_stereo.yaml ] && \
    PARAMS=/app/config/superpoint_slam/superpoint_stereo.yaml

echo "[INFO] Waiting for stereo camera topics..."
until ros2 topic list 2>/dev/null | grep -q "front_stereo_camera"; do
    sleep 2
    echo "  ...waiting for topics"
done
echo "[INFO] Stereo camera topics detected."

echo "[INFO] Starting SuperPoint + LightGlue stereo SLAM"
echo "  sources: ${SRC_DIR}"
echo "  params:  ${PARAMS}"

exec python3 "${SRC_DIR}/superpoint_slam/stereo_slam_node.py" \
    --ros-args --params-file "${PARAMS}"
