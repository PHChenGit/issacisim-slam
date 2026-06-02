#!/usr/bin/env python3
"""
SuperPoint + LightGlue stereo visual SLAM node (ROS 2 Humble).

A deep-feature alternative front-end to the ORB-SLAM3 container: it subscribes
to the *same* stereo camera topics, so it runs side-by-side with ORB-SLAM3 for
A/B comparison, and publishes its own pose / path / map / debug topics.

Pipeline, per synchronized stereo pair:

  1. SuperPoint features on left and right images.
  2. LightGlue stereo match (left<->right) -> disparity -> triangulated 3D
     points in the left-camera frame (this is where metric scale comes from).
  3. LightGlue temporal match (previous left <-> current left) -> 3D-2D
     correspondences between the previous frame's world points and the current
     observations.
  4. PnP + RANSAC -> absolute camera pose in the world frame.
  5. Publish pose, trajectory, accumulated map cloud, TF, and a debug overlay.

Scope: this is stereo visual *odometry* with a persistent map cloud — accurate
and metric, but frame-to-frame, so it drifts over long runs. There is no loop
closure or global bundle adjustment (that is ORB-SLAM3's job here).

Frames: the world frame ``map`` is fixed to the first camera's optical frame
(X right, Y down, Z forward). Pose / path / cloud are all published in ``map``.
"""
from __future__ import annotations

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

import cv2
import message_filters

from superpoint_slam.geometry import (
    estimate_pose_pnp,
    rotation_to_quaternion,
    transform_points,
    triangulate_stereo,
)
from superpoint_slam.superpoint_frontend import SuperPointFrontend


class _FrameState:
    """Everything carried from one frame to the next for temporal tracking."""

    __slots__ = ("feats_left", "kpts_left", "world_pts", "T_wc")

    def __init__(self, feats_left, kpts_left, world_pts, T_wc):
        self.feats_left = feats_left      # batched LightGlue dict (kept on GPU)
        self.kpts_left = kpts_left        # (N,2) all left keypoints, px
        self.world_pts = world_pts        # (N,3) world point per left kpt; NaN if none
        self.T_wc = T_wc                  # (4,4) camera-to-world pose


class SuperPointStereoSLAM(Node):
    def __init__(self):
        super().__init__("superpoint_stereo_slam")

        # --- Parameters -------------------------------------------------
        p = self.declare_parameter
        self.left_topic = p("left_topic", "/front_stereo_camera/left/image_raw").value
        self.right_topic = p("right_topic", "/front_stereo_camera/right/image_raw").value
        self.left_info_topic = p(
            "left_info_topic", "/front_stereo_camera/left/camera_info"
        ).value
        self.frame_id = p("frame_id", "map").value
        self.child_frame_id = p("child_frame_id", "superpoint_camera").value

        self.baseline = float(p("baseline", 0.12).value)
        self.max_keypoints = int(p("max_keypoints", 1024).value)
        self.min_disparity = float(p("min_disparity", 1.0).value)
        self.max_depth = float(p("max_depth", 40.0).value)
        self.epipolar_tol = float(p("epipolar_tol", 2.0).value)
        self.match_score_thr = float(p("match_score_thr", 0.2).value)
        self.min_track_matches = int(p("min_track_matches", 12).value)
        self.max_map_points = int(p("max_map_points", 200_000).value)
        self.publish_debug_image = bool(p("publish_debug_image", True).value)
        device = p("device", "").value or None

        # Fixed intrinsics fallback; overwritten by the first CameraInfo.
        self.fx = float(p("fx", 480.0).value)
        self.fy = float(p("fy", 480.0).value)
        self.cx = float(p("cx", 480.0).value)
        self.cy = float(p("cy", 300.0).value)
        self._have_info = False

        # --- Front-end (SuperPoint + LightGlue) -------------------------
        self.get_logger().info("Loading SuperPoint + LightGlue ...")
        self.frontend = SuperPointFrontend(
            max_keypoints=self.max_keypoints, device=device
        )
        self.get_logger().info(f"Front-end ready on device: {self.frontend.device}")

        self.bridge = CvBridge()
        self.prev: _FrameState | None = None
        self.map_points: list[np.ndarray] = []
        self.path = Path()
        self.frame_count = 0

        # --- Publishers -------------------------------------------------
        self.pose_pub = self.create_publisher(
            PoseStamped, "/superpoint_slam/camera_pose", 10
        )
        self.path_pub = self.create_publisher(Path, "/superpoint_slam/path", 10)
        self.map_pub = self.create_publisher(
            PointCloud2, "/superpoint_slam/map_points", 1
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        if self.publish_debug_image:
            self.debug_pub = self.create_publisher(
                Image, "/superpoint_slam/tracking_image", 1
            )

        # --- Subscribers ------------------------------------------------
        self.info_sub = self.create_subscription(
            CameraInfo, self.left_info_topic, self._on_camera_info, 1
        )
        left_sub = message_filters.Subscriber(
            self, Image, self.left_topic, qos_profile=qos_profile_sensor_data
        )
        right_sub = message_filters.Subscriber(
            self, Image, self.right_topic, qos_profile=qos_profile_sensor_data
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [left_sub, right_sub], queue_size=10, slop=0.02
        )
        self.sync.registerCallback(self._on_stereo)

        self.get_logger().info(
            f"Subscribed to stereo:\n  {self.left_topic}\n  {self.right_topic}"
        )

    # ------------------------------------------------------------------
    @property
    def K(self) -> np.ndarray:
        return np.array(
            [[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]],
            dtype=np.float64,
        )

    def _on_camera_info(self, msg: CameraInfo):
        if self._have_info:
            return
        k = msg.k
        if k[0] > 0.0:
            self.fx, self.fy = float(k[0]), float(k[4])
            self.cx, self.cy = float(k[2]), float(k[5])
            self._have_info = True
            self.get_logger().info(
                f"Intrinsics from CameraInfo: fx={self.fx:.1f} fy={self.fy:.1f} "
                f"cx={self.cx:.1f} cy={self.cy:.1f}"
            )

    # ------------------------------------------------------------------
    def _to_rgb(self, msg: Image) -> np.ndarray:
        """ROS Image -> HxWx3 uint8 RGB, regardless of source encoding."""
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

    def _on_stereo(self, left_msg: Image, right_msg: Image):
        try:
            self._process(left_msg, right_msg)
        except Exception as exc:  # never let one bad frame kill the node
            self.get_logger().error(f"Frame processing failed: {exc}")

    # ------------------------------------------------------------------
    def _process(self, left_msg: Image, right_msg: Image):
        stamp = left_msg.header.stamp
        left_rgb = self._to_rgb(left_msg)
        right_rgb = self._to_rgb(right_msg)

        # 1. SuperPoint features on both images.
        feats_left = self.frontend.extract(left_rgb)
        feats_right = self.frontend.extract(right_rgb)

        # 2. Stereo match -> triangulate -> per-left-kpt 3D in camera frame.
        kptsL, kptsR, m_lr, s_lr = self.frontend.match(feats_left, feats_right)
        n_left = len(kptsL)
        # world_pts[i] holds the world point for left keypoint i (NaN if none).
        cam_pts = np.full((n_left, 3), np.nan, dtype=np.float32)

        if len(m_lr) > 0:
            keep = s_lr >= self.match_score_thr
            m_lr = m_lr[keep]
        n_stereo = 0
        if len(m_lr) > 0:
            li, ri = m_lr[:, 0], m_lr[:, 1]
            pts3d, valid = triangulate_stereo(
                kptsL[li],
                kptsR[ri],
                self.fx,
                self.fy,
                self.cx,
                self.cy,
                self.baseline,
                self.min_disparity,
                self.max_depth,
                self.epipolar_tol,
            )
            cam_pts[li[valid]] = pts3d[valid]
            n_stereo = int(valid.sum())

        # 3-4. Localize against the previous frame, or bootstrap the world.
        if self.prev is None:
            T_wc = np.eye(4, dtype=np.float64)          # first frame defines world
            tracked = n_stereo
        else:
            T_wc, tracked = self._localize(feats_left, kptsL)
            if T_wc is None:                            # tracking lost -> coast
                T_wc = self.prev.T_wc
                self.get_logger().warn(
                    f"[frame {self.frame_count}] tracking lost "
                    f"(stereo={n_stereo}); holding last pose"
                )

        # 5. Current frame's world points (for the map + next-frame tracking).
        world_pts = np.full((n_left, 3), np.nan, dtype=np.float32)
        has_depth = np.isfinite(cam_pts[:, 2])
        if has_depth.any():
            world_pts[has_depth] = transform_points(T_wc, cam_pts[has_depth])
            self._append_map(world_pts[has_depth])

        self.prev = _FrameState(feats_left, kptsL, world_pts, T_wc)
        self.frame_count += 1

        # 6. Publish.
        self._publish_pose(T_wc, stamp)
        self._publish_map(stamp)
        if self.publish_debug_image:
            self._publish_debug(left_rgb, kptsL, has_depth, stamp, tracked, n_stereo)

    # ------------------------------------------------------------------
    def _localize(self, feats_left, kptsL):
        """PnP the current frame against the previous frame's world points."""
        kp_prev, kp_cur, m_t, s_t = self.frontend.match(
            self.prev.feats_left, feats_left
        )
        if len(m_t) == 0:
            return None, 0

        keep = s_t >= self.match_score_thr
        m_t = m_t[keep]
        if len(m_t) == 0:
            return None, 0

        prev_idx, cur_idx = m_t[:, 0], m_t[:, 1]
        prev_world = self.prev.world_pts[prev_idx]
        good = np.isfinite(prev_world[:, 2])
        if good.sum() < self.min_track_matches:
            return None, int(good.sum())

        obj = prev_world[good]
        img = kptsL[cur_idx[good]]
        T_wc, inliers = estimate_pose_pnp(
            obj, img, self.K, min_inliers=self.min_track_matches
        )
        if T_wc is None:
            return None, int(good.sum())
        return T_wc, int(len(inliers))

    # ------------------------------------------------------------------
    def _append_map(self, pts: np.ndarray):
        self.map_points.append(pts)
        total = sum(len(p) for p in self.map_points)
        # Drop oldest chunks once the rolling map exceeds the cap.
        while total > self.max_map_points and len(self.map_points) > 1:
            total -= len(self.map_points.pop(0))

    def _publish_pose(self, T_wc: np.ndarray, stamp):
        header = Header(stamp=stamp, frame_id=self.frame_id)
        t = T_wc[:3, 3]
        qx, qy, qz, qw = rotation_to_quaternion(T_wc[:3, :3])

        pose = PoseStamped(header=header)
        pose.pose.position.x = float(t[0])
        pose.pose.position.y = float(t[1])
        pose.pose.position.z = float(t[2])
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.pose_pub.publish(pose)

        self.path.header = header
        self.path.poses.append(pose)
        self.path_pub.publish(self.path)

        tf = TransformStamped()
        tf.header = header
        tf.child_frame_id = self.child_frame_id
        tf.transform.translation.x = float(t[0])
        tf.transform.translation.y = float(t[1])
        tf.transform.translation.z = float(t[2])
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

    def _publish_map(self, stamp):
        if not self.map_points:
            return
        pts = np.concatenate(self.map_points, axis=0)
        header = Header(stamp=stamp, frame_id=self.frame_id)
        cloud = point_cloud2.create_cloud_xyz32(header, pts.tolist())
        self.map_pub.publish(cloud)

    def _publish_debug(self, left_rgb, kptsL, has_depth, stamp, tracked, n_stereo):
        img = cv2.cvtColor(left_rgb, cv2.COLOR_RGB2BGR)
        for (u, v), d in zip(kptsL, has_depth):
            color = (0, 255, 0) if d else (0, 0, 255)  # green=has depth, red=2D only
            cv2.circle(img, (int(u), int(v)), 2, color, -1)
        cv2.putText(
            img,
            f"frame {self.frame_count}  kpts {len(kptsL)}  "
            f"stereo {n_stereo}  tracked {tracked}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (255, 255, 0),
            2,
        )
        msg = self.bridge.cv2_to_imgmsg(img, encoding="bgr8")
        msg.header.stamp = stamp
        msg.header.frame_id = self.child_frame_id
        self.debug_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SuperPointStereoSLAM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
