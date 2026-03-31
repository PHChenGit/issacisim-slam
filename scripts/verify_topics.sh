#!/usr/bin/env bash
#
# Diagnostic script to verify SLAM system health.
# Run this from the host after both containers are up.
#
set -euo pipefail

echo "=== Container Status ==="
podman ps --filter name=slam- --format "table {{.Names}}\t{{.Status}}\t{{.Image}}"

echo ""
echo "=== ROS2 Topic List ==="
ros2 topic list 2>/dev/null || echo "(No topics found -- is ROS2 sourced?)"

echo ""
echo "=== Isaac Sim Camera Topics (5s sample) ==="
echo "Left image:"
timeout 5 ros2 topic hz /front_stereo_camera/left/image_raw 2>/dev/null || echo "  (not publishing)"

echo ""
echo "Right image:"
timeout 5 ros2 topic hz /front_stereo_camera/right/image_raw 2>/dev/null || echo "  (not publishing)"

echo ""
echo "=== ORB-SLAM3 Output Topics (5s sample) ==="
echo "Camera pose:"
timeout 5 ros2 topic hz /orbslam3/camera_pose 2>/dev/null || echo "  (not publishing)"

echo ""
echo "Map points:"
timeout 5 ros2 topic hz /orbslam3/map_points 2>/dev/null || echo "  (not publishing)"

echo ""
echo "=== Camera Intrinsics (Left) ==="
timeout 5 ros2 topic echo /front_stereo_camera/left/camera_info --once 2>/dev/null || echo "  (not available)"

echo ""
echo "=== TF Frames ==="
ros2 run tf2_tools view_frames 2>/dev/null && echo "  -> Saved to frames.pdf" || echo "  (tf2_tools not available)"

echo ""
echo "=== Node List ==="
ros2 node list 2>/dev/null || echo "(No nodes found)"

echo ""
echo "=== GPU Status ==="
nvidia-smi --query-gpu=name,memory.used,memory.total,utilization.gpu --format=csv,noheader 2>/dev/null || echo "(nvidia-smi not available)"
