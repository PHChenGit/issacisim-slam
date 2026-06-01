# Visual SLAM in Simulation

A containerized stereo **visual SLAM** stack: a simulator publishes synthetic
stereo camera images over ROS 2, and [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)
consumes them to estimate the camera trajectory and build a sparse map — all in
[Podman](https://podman.io/) containers with NVIDIA GPU passthrough.

Two simulator backends are provided:

| Backend | Compose file | Notes |
|---|---|---|
| **Gazebo Fortress** (recommended) | `podman-compose.gazebo.yml` | Lightweight, runs on any RTX GPU, fully open source |
| **NVIDIA Isaac Sim 4.5** | `podman-compose.yml` | Photorealistic, heavier, requires a capable RTX GPU |

Both backends publish the **same camera topics**, so the ORB-SLAM3 container is
identical for either — only the simulator container changes.

> New to SLAM? [`slam.md`](slam.md) is a long-form tutorial covering the theory,
> ORB-SLAM3 internals, coordinate frames, and debugging.

---

## Architecture

```
┌─────────────────────────┐         ROS 2 topics          ┌─────────────────────────┐
│   Simulator container   │  /front_stereo_camera/...     │   ORB-SLAM3 container   │
│  (Gazebo or Isaac Sim)  │ ─── /clock, /tf, /odom ──────▶ │     (ROS 2 Humble)      │
│                         │                               │                         │
│  stereo camera + robot  │  ◀── /cmd_vel (teleop) ────── │  pose + map + Pangolin  │
└─────────────────────────┘                               └─────────────────────────┘
        host network, CycloneDDS RMW, NVIDIA GPU passthrough, X11 forwarding
```

**Shared topic contract** (so SLAM works against either simulator unchanged):

| Topic | Type | Direction |
|---|---|---|
| `/front_stereo_camera/left/image_raw` | `sensor_msgs/Image` | sim → SLAM |
| `/front_stereo_camera/right/image_raw` | `sensor_msgs/Image` | sim → SLAM |
| `/front_stereo_camera/{left,right}/camera_info` | `sensor_msgs/CameraInfo` | sim → SLAM |
| `/clock` | `rosgraph_msgs/Clock` | sim → SLAM (`use_sim_time`) |
| `/cmd_vel` | `geometry_msgs/Twist` | teleop → sim (Gazebo only) |
| `/odom`, `/tf` | odom / TF | sim → tools (Gazebo only) |
| `/orbslam3/camera_pose`, `/orbslam3/map_points` | pose / point cloud | SLAM → tools |

---

## Repository layout

```
.
├── podman-compose.gazebo.yml      # Gazebo Fortress + ORB-SLAM3 stack
├── podman-compose.yml             # Isaac Sim + ORB-SLAM3 stack
├── containers/
│   ├── gazebo/                    # Gazebo Fortress image + ros_gz bridge entrypoint
│   ├── isaacsim/                  # Isaac Sim 4.5 image
│   └── slam/                      # ORB-SLAM3 (built from source) + ROS 2 wrapper
├── config/
│   ├── gazebo/stereo_world.sdf    # Stereo robot + feature-rich world (Fortress)
│   ├── orbslam3/carter_stereo.yaml# Stereo camera intrinsics / ORB-SLAM3 settings
│   └── rviz/slam_view.rviz        # RViz2 layout for the SLAM output
├── launch/slam_system.launch.py   # Launches ORB-SLAM3 stereo node + static TF
├── scripts/                       # Helper / fallback / diagnostic scripts
└── slam.md                        # SLAM theory & ORB-SLAM3 deep-dive
```

---

## Prerequisites

- Linux with an **NVIDIA RTX GPU** + recent driver
- **Podman** and **podman-compose**
- [**NVIDIA Container Toolkit**](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
  with CDI configured, so `--device nvidia.com/gpu=all` works:
  ```bash
  nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml
  ```
- An X server (for the Gazebo GUI / ORB-SLAM3 Pangolin viewer)

> The compose files request the GPU via CDI (`nvidia.com/gpu=all`). If that path
> doesn't work on your setup, `scripts/run_system.sh` is a `podman run` fallback.

---

## Quick start (Gazebo Fortress)

```bash
# 1. Allow the containers to reach your X server
xhost +local:

# 2. Build and launch both containers
podman-compose -f podman-compose.gazebo.yml up --build
```

This opens the Gazebo GUI with a two-wheeled robot carrying a 0.12 m-baseline
stereo camera, starts the `ros_gz` bridge, and brings up ORB-SLAM3 (which waits
for the camera topics, then opens its Pangolin viewer).

**Drive the robot** to generate motion for SLAM (in a second terminal):

```bash
podman exec -it slam-gazebo bash -lc \
  'source /opt/ros/humble/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard'
```

**Visualize in RViz2** (on the host, with ROS 2 Humble sourced):

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
rviz2 -d config/rviz/slam_view.rviz --ros-args -p use_sim_time:=true
```

**Tear down:**

```bash
podman-compose -f podman-compose.gazebo.yml down
```

### Gazebo environment variables

Set in `podman-compose.gazebo.yml` under the `gazebo` service:

| Variable | Default | Purpose |
|---|---|---|
| `WORLD` | `/app/config/gazebo/stereo_world.sdf` | World file to load |
| `WORLD_NAME` | `stereo_world` | Must match `<world name=...>` (used for the `/clock` bridge) |
| `HEADLESS` | `0` | `1` = server-only with sensor rendering, no GUI |

---

## Quick start (Isaac Sim 4.5)

```bash
xhost +local:
podman-compose up --build          # uses podman-compose.yml
```

Isaac Sim takes ~60–90 s to initialize before it publishes camera topics; the
SLAM container waits for them automatically. Monitor with
`podman logs -f slam-isaacsim`.

> Isaac Sim is heavy. 32 GB RAM is the bare minimum; 64 GB is recommended for
> smooth operation alongside SLAM, RViz, and recording.

---

## Camera configuration

ORB-SLAM3 reads its stereo intrinsics from
[`config/orbslam3/carter_stereo.yaml`](config/orbslam3/carter_stereo.yaml).
The Gazebo world's camera (1920×1200, 90° FOV → `fx=fy=960`, `cx=960`, `cy=600`,
baseline `0.12 m`) is **set to match this file**, so no recalibration is needed.

If you change camera resolution/FOV in the world, update the YAML to match —
or extract the live values:

```bash
ros2 topic echo /front_stereo_camera/left/camera_info --once
```

> **Performance:** 1920×1200 stereo at 30 Hz is heavy on the CPU (ORB-SLAM3 is
> CPU-bound). If tracking stutters, lower the resolution in both
> `config/gazebo/stereo_world.sdf` and `config/orbslam3/carter_stereo.yaml`
> (e.g. 1280×720) together.

---

## Diagnostics

With both containers up and ROS 2 sourced on the host:

```bash
./scripts/verify_topics.sh
```

This reports container status, camera publish rates, ORB-SLAM3 output rates,
camera intrinsics, the TF tree, and GPU utilization.

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| GUI window doesn't appear | Run `xhost +local:`; confirm `DISPLAY` is exported and `/tmp/.X11-unix` is mounted |
| `nvidia.com/gpu=all` not found | Regenerate CDI: `nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml`; or use `scripts/run_system.sh` |
| SLAM stuck on "waiting for topics" | Check the simulator is publishing: `ros2 topic list | grep front_stereo_camera` |
| Containers can't see each other's topics | Both must use the same RMW (`rmw_cyclonedds_cpp`) and `network_mode: host` |
| Tracking lost / jittery | Drive more slowly; ensure the scene has enough texture; verify intrinsics match |
| Black camera images in Gazebo | GPU not reaching the container — sensor rendering needs the NVIDIA device + `ogre2` |
