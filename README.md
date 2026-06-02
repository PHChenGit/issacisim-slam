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
| `/orbslam3/camera_pose`, `/orbslam3/map_points` | pose / point cloud | ORB-SLAM3 → tools |
| `/superpoint_slam/{camera_pose,path,map_points,tracking_image}` | pose / path / cloud / image | SuperPoint SLAM → tools |

---

## Repository layout

```
.
├── podman-compose.gazebo.yml      # Gazebo Fortress + ORB-SLAM3 stack
├── podman-compose.yml             # Isaac Sim + ORB-SLAM3 stack
├── containers/
│   ├── gazebo/                    # Gazebo Fortress image + ros_gz bridge entrypoint
│   ├── isaacsim/                  # Isaac Sim 4.5 image
│   ├── slam/                      # ORB-SLAM3 (built from source) + ROS 2 wrapper
│   └── superpoint_slam/           # SuperPoint + LightGlue stereo SLAM (PyTorch/CUDA)
├── src/superpoint_slam/           # SuperPoint SLAM rclpy node (front-end + geometry)
├── config/
│   ├── gazebo/factory_world.sdf  # Stereo robot + enclosed indoor factory hall (default)
│   ├── gazebo/stereo_world.sdf    # Stereo robot + open feature-rich world (Fortress)
│   ├── orbslam3/carter_stereo.yaml# Stereo camera intrinsics / ORB-SLAM3 settings
│   ├── superpoint_slam/superpoint_stereo.yaml  # SuperPoint SLAM parameters
│   └── rviz/slam_view.rviz        # RViz2 layout for the SLAM output
├── launch/slam_system.launch.py   # Launches ORB-SLAM3 stereo node + static TF
├── launch/superpoint_slam.launch.py  # Launches the SuperPoint SLAM node + static TF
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

This opens the Gazebo GUI on the **indoor factory hall** (`factory_world.sdf`) —
an enclosed ~24 × 16 m building with perimeter walls, structural columns, storage
racks, a conveyor line, machine cells and pallet/crate stacks — with a two-wheeled
robot carrying a 0.12 m-baseline stereo camera. It starts the `ros_gz` bridge and
brings up ORB-SLAM3 (which waits for the camera topics, then opens its Pangolin
viewer).

> **Switch worlds:** the factory hall is the default. To use the original open
> world instead, set `WORLD=/app/config/gazebo/stereo_world.sdf` and
> `WORLD_NAME=stereo_world` in `podman-compose.gazebo.yml`. Both worlds share the
> identical robot, camera topics and diff-drive plugin, so nothing else changes.

**Drive the robot** to generate motion for SLAM (in a second terminal):

```bash
podman exec -it slam-gazebo bash -lc \
  'source /opt/ros/humble/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard'
```

**Visualize in RViz2** with the [`config/rviz/slam_view.rviz`](config/rviz/slam_view.rviz)
layout (TF tree, map point cloud, camera pose, odometry, and the live image).

The `slam-orbslam3` image is built from `osrf/ros:humble-desktop-full-jammy`,
which already includes `rviz2`, and the compose file already mounts the X11
socket and sets `DISPLAY` — so the simplest option is to run RViz2 **inside the
already-running SLAM container** (no host ROS 2 install needed):

```bash
xhost +local:                          # if not already run

podman exec -it slam-orbslam3 bash -lc \
  'source /opt/ros/humble/setup.bash && \
   source /root/colcon_ws/install/setup.bash && \
   rviz2 -d /app/config/rviz/slam_view.rviz --ros-args -p use_sim_time:=true'
```

> `./config` is mounted read-only at `/app/config` in the container, so the RViz
> layout lives at `/app/config/rviz/slam_view.rviz`.

Alternatively, if you have **ROS 2 Humble installed on the host**, run it there
(host network + CycloneDDS let it see the container's topics):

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
| `WORLD` | `/app/config/gazebo/factory_world.sdf` | World file to load (`stereo_world.sdf` also available) |
| `WORLD_NAME` | `factory_world` | Must match `<world name=...>` (used for the `/clock` bridge) |
| `HEADLESS` | `0` | `1` = server-only with sensor rendering, no GUI |

---

## SuperPoint visual SLAM (deep-feature front-end)

An alternative front-end that swaps ORB-SLAM3's hand-crafted ORB features for a
learned pipeline: **SuperPoint** keypoints + descriptors matched with
**LightGlue**, then classic stereo geometry (triangulation + PnP) for the pose.
It lives in its own container (`containers/superpoint_slam/`, PyTorch + CUDA)
and subscribes to the **same camera topics** as ORB-SLAM3 — so you can run it
alone or **side-by-side** with the `slam` service to compare the two.

```
left/right image_raw ─▶ SuperPoint ─▶ LightGlue stereo match ─▶ triangulate (3D)
                                          │
              previous frame ─▶ LightGlue temporal match ─▶ PnP+RANSAC ─▶ pose
```

**Run it** (the SuperPoint service is wired into the Gazebo compose file and
starts after `gazebo`):

```bash
xhost +local:
podman-compose -f podman-compose.gazebo.yml up --build gazebo superpoint
```

The first build downloads the CUDA PyTorch wheels and bakes the SuperPoint +
LightGlue weights into the image (so later runs work offline). It waits for the
stereo topics, then begins publishing:

| Topic | Type | Contents |
|---|---|---|
| `/superpoint_slam/camera_pose` | `geometry_msgs/PoseStamped` | current camera pose in `map` |
| `/superpoint_slam/path` | `nav_msgs/Path` | full estimated trajectory |
| `/superpoint_slam/map_points` | `sensor_msgs/PointCloud2` | accumulated triangulated map |
| `/superpoint_slam/tracking_image` | `sensor_msgs/Image` | left view with keypoints (green = has stereo depth) |
| `map → superpoint_camera` | TF | camera pose broadcast |

Watch it live (rates + a pose sample):

```bash
podman exec -it slam-superpoint bash -lc \
  'source /opt/ros/humble/setup.bash && \
   ros2 topic hz /superpoint_slam/camera_pose & \
   ros2 topic echo /superpoint_slam/camera_pose --once'
```

**Visualize in RViz2.** The `slam-superpoint` image is built from
`osrf/ros:humble-desktop-full-jammy` (which includes `rviz2`), and its compose
service mounts the X11 socket and sets `DISPLAY` — so run RViz2 **inside the
already-running container** (no host ROS 2 install needed):

```bash
xhost +local:                          # if not already run

podman exec -it slam-superpoint bash -lc \
  'source /opt/ros/humble/setup.bash && \
   rviz2 -d /app/config/rviz/slam_view.rviz --ros-args -p use_sim_time:=true'
```

> Unlike the ORB-SLAM3 container, this node runs off `PYTHONPATH`, not a colcon
> overlay — so there is **no** `colcon_ws/install/setup.bash` to source.

Then add the `Path` (`/superpoint_slam/path`), the `PointCloud2`
(`/superpoint_slam/map_points`), and an `Image` (`/superpoint_slam/tracking_image`),
with **Fixed Frame = `map`**.

### Tuning

Edit [`config/superpoint_slam/superpoint_stereo.yaml`](config/superpoint_slam/superpoint_stereo.yaml)
(mounted into the container — no rebuild needed, just restart the service):

| Parameter | Default | Purpose |
|---|---|---|
| `baseline` | `0.12` | Stereo baseline (m); **sets the metric scale** |
| `max_keypoints` | `1024` | SuperPoint features per image (more = slower, denser) |
| `match_score_thr` | `0.2` | LightGlue confidence floor for accepted matches |
| `max_depth` | `40.0` | Reject far points with unreliable stereo depth (m) |
| `min_track_matches` | `12` | Min 3D-2D inliers for a valid PnP pose (else "tracking lost") |
| `device` | `""` (auto) | `cuda` / `cpu` override |

> **Scope:** this is stereo visual *odometry* — metric and accurate frame-to-frame,
> but it has **no loop closure or global bundle adjustment**, so it drifts over
> long trajectories. ORB-SLAM3 (the `slam` service) is the full SLAM backend with
> relocalization and loop closing; run both to see the difference.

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
The Gazebo world's camera (960×600, 90° FOV → `fx=fy=480`, `cx=480`, `cy=300`,
baseline `0.12 m`) is **set to match this file**, so no recalibration is needed.

If you change camera resolution/FOV in the world, update the YAML to match —
or extract the live values:

```bash
ros2 topic echo /front_stereo_camera/left/camera_info --once
```

> **Image size vs. DDS:** the cameras run at **960×600** (≈1.7 MB/frame) on
> purpose. A single raw 1920×1200 RGB frame is ≈6.9 MB — larger than a typical
> host's `net.core.rmem_max` UDP receive buffer (often 4 MB), so CycloneDDS
> silently drops the fragmented image while small topics (`camera_info`, `odom`)
> still arrive. If you want full resolution over raw transport, raise the buffer
> (`sudo sysctl -w net.core.rmem_max=16777216`, persist via `/etc/sysctl.d/`) and
> bump the resolution in both the active world and `carter_stereo.yaml` together.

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
