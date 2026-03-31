#!/usr/bin/env bash
set -e

# Isaac Sim 4.5.0 bundles its own ROS2 Humble libraries.
# LD_LIBRARY_PATH must include them BEFORE starting the app.
export LD_LIBRARY_PATH="/isaac-sim/exts/isaacsim.ros2.bridge/humble/lib:${LD_LIBRARY_PATH}"

# Configure ROS2 DDS
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/root/.ros/fastdds.xml

cd /isaac-sim

echo "Starting Isaac Sim with GUI (Carter stereo scene)..."
./python.sh /app/isaacsim_carter_stereo.py "$@"
