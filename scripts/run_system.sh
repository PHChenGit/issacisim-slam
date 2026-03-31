#!/usr/bin/env bash
#
# Fallback script for starting the SLAM system when podman-compose
# GPU passthrough (nvidia.com/gpu=all) doesn't work.
#
# Usage: ./scripts/run_system.sh [--headless]
#
set -euo pipefail

PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
HEADLESS_FLAG=""

if [[ "${1:-}" == "--headless" ]]; then
    HEADLESS_FLAG="--headless"
fi

# Allow X11 access from containers
xhost +local: 2>/dev/null || true

# Clean up any previous containers
echo "[INFO] Cleaning up previous containers..."
podman rm -f slam-isaacsim slam-orbslam3 2>/dev/null || true

# ============================================================
# Start Isaac Sim container
# ============================================================
echo "[INFO] Starting Isaac Sim container..."
podman run -d --name slam-isaacsim \
    --device nvidia.com/gpu=all \
    --network=host \
    --security-opt=label=disable \
    -e ACCEPT_EULA=Y \
    -e PRIVACY_CONSENT=N \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e "FASTRTPS_DEFAULT_PROFILES_FILE=/root/.ros/fastdds.xml" \
    -e "DISPLAY=${DISPLAY}" \
    -v "${PROJECT_DIR}/volumes/isaacsim_cache/kit:/isaac-sim/kit/cache:rw" \
    -v "${PROJECT_DIR}/volumes/isaacsim_cache/ov:/root/.cache/ov:rw" \
    -v "${PROJECT_DIR}/volumes/isaacsim_cache/pip:/root/.cache/pip:rw" \
    -v "${PROJECT_DIR}/volumes/isaacsim_cache/glcache:/root/.cache/nvidia/GLCache:rw" \
    -v "${PROJECT_DIR}/volumes/isaacsim_cache/computecache:/root/.nv/ComputeCache:rw" \
    -v "${PROJECT_DIR}/scripts:/app/scripts:ro" \
    -v "${PROJECT_DIR}/config:/app/config:ro" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    slam-isaacsim:latest ${HEADLESS_FLAG}

echo "[INFO] Waiting for Isaac Sim to initialize (this takes 60-90 seconds)..."
echo "[INFO] Monitor with: podman logs -f slam-isaacsim"

# Wait for Isaac Sim to start publishing topics
TIMEOUT=120
ELAPSED=0
while ! podman exec slam-isaacsim bash -c "ros2 topic list 2>/dev/null | grep -q front_stereo_camera" 2>/dev/null; do
    sleep 5
    ELAPSED=$((ELAPSED + 5))
    if [ $ELAPSED -ge $TIMEOUT ]; then
        echo "[ERROR] Timeout waiting for Isaac Sim topics after ${TIMEOUT}s"
        echo "[ERROR] Check logs: podman logs slam-isaacsim"
        exit 1
    fi
    echo "  ...waiting (${ELAPSED}s / ${TIMEOUT}s)"
done
echo "[INFO] Isaac Sim topics detected."

# ============================================================
# Start ORB-SLAM3 container
# ============================================================
echo "[INFO] Starting ORB-SLAM3 container..."
podman run -d --name slam-orbslam3 \
    --device nvidia.com/gpu=all \
    --network=host \
    --security-opt=label=disable \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
    -e "CYCLONEDDS_URI=file:///etc/cyclonedds.xml" \
    -e "DISPLAY=${DISPLAY}" \
    -v "${PROJECT_DIR}/config:/app/config:ro" \
    -v "${PROJECT_DIR}/launch:/app/launch:ro" \
    -v "${PROJECT_DIR}/volumes/slam_output:/app/output:rw" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    slam-orbslam3:latest

echo ""
echo "============================================"
echo " Both containers are running."
echo "============================================"
echo ""
echo " Isaac Sim logs:  podman logs -f slam-isaacsim"
echo " SLAM logs:       podman logs -f slam-orbslam3"
echo " Stop all:        podman rm -f slam-isaacsim slam-orbslam3"
echo ""
echo " RViz2 (on host):"
echo "   source /opt/ros/humble/setup.bash"
echo "   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
echo "   rviz2 -d ${PROJECT_DIR}/config/rviz/slam_view.rviz --ros-args -p use_sim_time:=true"
echo ""
