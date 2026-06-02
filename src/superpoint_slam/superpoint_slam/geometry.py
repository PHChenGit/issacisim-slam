"""
Stereo geometry helpers for the SuperPoint SLAM pipeline.

Everything here is plain NumPy / OpenCV:
  - stereo triangulation of matched left/right keypoints into the left-camera
    optical frame (X right, Y down, Z forward), and
  - absolute pose estimation by PnP of 3D world points against 2D observations.

The stereo rig is assumed *rectified* (Gazebo / Isaac Sim publish ideal pinhole
images with a pure-horizontal baseline), so depth comes straight from disparity.
"""
from __future__ import annotations

import cv2
import numpy as np


def triangulate_stereo(
    pts_left: np.ndarray,
    pts_right: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline: float,
    min_disparity: float = 1.0,
    max_depth: float = 40.0,
    epipolar_tol: float = 2.0,
):
    """Triangulate matched stereo keypoints into the left-camera frame.

    Parameters
    ----------
    pts_left, pts_right : (K,2) pixel coordinates of stereo-matched keypoints.
    baseline : metric stereo baseline in metres (Tx between left and right).
    min_disparity : reject near-zero / negative disparity (points at infinity).
    max_depth : reject far points where stereo depth is unreliable.
    epipolar_tol : max |y_left - y_right| in px for a match to be trusted.

    Returns
    -------
    pts3d : (K,3) float32 points in the left-camera optical frame.
    valid : (K,) bool mask of geometrically sane points.
    """
    disparity = pts_left[:, 0] - pts_right[:, 0]
    epipolar = np.abs(pts_left[:, 1] - pts_right[:, 1])

    with np.errstate(divide="ignore", invalid="ignore"):
        z = fx * baseline / disparity
        x = (pts_left[:, 0] - cx) * z / fx
        y = (pts_left[:, 1] - cy) * z / fy

    pts3d = np.stack([x, y, z], axis=1).astype(np.float32)
    valid = (
        (disparity > min_disparity)
        & (epipolar < epipolar_tol)
        & np.isfinite(z)
        & (z > 0.0)
        & (z < max_depth)
    )
    return pts3d, valid


def estimate_pose_pnp(
    pts3d_world: np.ndarray,
    pts2d: np.ndarray,
    K: np.ndarray,
    reproj_error: float = 3.0,
    min_inliers: int = 12,
):
    """Estimate the camera pose in world from 3D-2D correspondences.

    Solves PnP+RANSAC for the world->camera transform, then inverts it to the
    camera pose in world (``T_wc``).

    Parameters
    ----------
    pts3d_world : (N,3) 3D points expressed in the world frame.
    pts2d : (N,2) their observed pixel coordinates in the current image.
    K : (3,3) camera intrinsic matrix.

    Returns
    -------
    T_wc : (4,4) camera-to-world transform, or None if estimation failed.
    inliers : (M,) index array into the input correspondences, or None.
    """
    if len(pts3d_world) < min_inliers:
        return None, None

    obj = np.ascontiguousarray(pts3d_world, dtype=np.float32).reshape(-1, 1, 3)
    img = np.ascontiguousarray(pts2d, dtype=np.float32).reshape(-1, 1, 2)

    ok, rvec, tvec, inliers = cv2.solvePnPRansac(
        obj,
        img,
        K,
        None,
        iterationsCount=200,
        reprojectionError=reproj_error,
        confidence=0.999,
        flags=cv2.SOLVEPNP_ITERATIVE,
    )
    if not ok or inliers is None or len(inliers) < min_inliers:
        return None, None

    inliers = inliers.reshape(-1)

    # Refine on the inlier set for a tighter estimate.
    cv2.solvePnPRefineLM(
        obj[inliers], img[inliers], K, None, rvec, tvec
    )

    R_cw, _ = cv2.Rodrigues(rvec)          # world -> camera rotation
    t_cw = tvec.reshape(3)
    R_wc = R_cw.T                          # camera -> world
    t_wc = -R_wc @ t_cw

    T_wc = np.eye(4, dtype=np.float64)
    T_wc[:3, :3] = R_wc
    T_wc[:3, 3] = t_wc
    return T_wc, inliers


def transform_points(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """Apply a 4x4 homogeneous transform to (N,3) points."""
    if len(pts) == 0:
        return pts.astype(np.float32)
    return (pts @ T[:3, :3].T + T[:3, 3]).astype(np.float32)


def rotation_to_quaternion(R: np.ndarray):
    """Convert a 3x3 rotation matrix to a (x, y, z, w) quaternion."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0.0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)
