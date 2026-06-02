#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /root/expl_ws/install/setup.bash

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///etc/cyclonedds.xml

# ------------------------------------------------------------
# Wait for the simulator: the depth image (our /scan source) and
# odometry must exist before slam_toolbox / Nav2 come up, or they
# start without a TF tree and never recover.
# ------------------------------------------------------------
echo "[INFO] Waiting for /front_stereo_camera/depth/image and /odom ..."
until ros2 topic list 2>/dev/null | grep -q "/front_stereo_camera/depth/image"; do sleep 2; done
until ros2 topic list 2>/dev/null | grep -q "/odom"; do sleep 2; done
echo "[INFO] Simulator topics present. Launching exploration stack."

exec ros2 launch /app/launch/exploration.launch.py use_sim_time:=true
