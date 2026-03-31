# SLAM from Scratch

## Table of Contents

1. [What is SLAM?](#1-what-is-slam)
2. [The Core Problem](#2-the-core-problem)
3. [Mathematical Foundations](#3-mathematical-foundations)
4. [Sensor Types](#4-sensor-types)
5. [Front-End: Perception](#5-front-end-perception)
6. [Back-End: Estimation](#6-back-end-estimation)
7. [Loop Closure](#7-loop-closure)
8. [Filter-Based SLAM](#8-filter-based-slam)
9. [Graph-Based SLAM](#9-graph-based-slam)
10. [Visual SLAM Deep Dive](#10-visual-slam-deep-dive)
11. [ORB-SLAM3 Architecture](#11-orb-slam3-architecture)
12. [Coordinate Frames and Transforms](#12-coordinate-frames-and-transforms)
13. [Evaluation Metrics](#13-evaluation-metrics)
14. [Common Failure Modes](#14-common-failure-modes)
15. [Further Reading](#15-further-reading)
16. [Worked Example: 1D Kalman Filter](#16-worked-example-1d-kalman-filter)
17. [Worked Example: 2D EKF-SLAM](#17-worked-example-2d-ekf-slam)
18. [Python Pseudocode for Core Algorithms](#18-python-pseudocode-for-core-algorithms)
19. [Stereo Vision and Depth in Detail](#19-stereo-vision-and-depth-in-detail)
20. [Image Pyramid and Multi-Scale Features](#20-image-pyramid-and-multi-scale-features)
21. [Visual-Inertial SLAM (VI-SLAM)](#21-visual-inertial-slam-vi-slam)
22. [Dense, Semi-Dense, and Sparse Maps](#22-dense-semi-dense-and-sparse-maps)
23. [SLAM System Taxonomy](#23-slam-system-taxonomy)
24. [How to Debug a SLAM System](#24-how-to-debug-a-slam-system)
25. [SLAM in the Context of the Full Autonomy Stack](#25-slam-in-the-context-of-the-full-autonomy-stack)
26. [Hands-On Exercises](#26-hands-on-exercises)
27. [Glossary](#27-glossary)

---

## 1. What is SLAM?

**SLAM** stands for **Simultaneous Localization and Mapping**. It answers two questions at the same time:

- **Where am I?** (Localization)
- **What does the world around me look like?** (Mapping)

These two questions are deeply intertwined. To build a map you need to know where you are, but to know where you are you need a map. This circular dependency is the core challenge of SLAM.

### Why not solve them separately?

- **Localization only (GPS)**: GPS works outdoors with clear sky, but fails indoors, in tunnels, underwater, or in space. It also requires pre-existing infrastructure.
- **Mapping only**: If you don't know your own position, how do you place observations in a consistent global map?
- **SLAM**: No external infrastructure needed. The robot builds a map *and* figures out where it is, simultaneously, from scratch.

### Real-world applications

| Domain | Application |
|--------|-------------|
| Autonomous vehicles | Building HD maps, real-time positioning |
| Mobile robots | Warehouse navigation, vacuum robots (Roomba) |
| Augmented reality | Placing virtual objects in real space (ARKit, HoloLens) |
| Drones | Indoor flight without GPS |
| Mars rovers | Navigation on an unknown planet |
| Surgical robots | Mapping inside the human body |

---

## 2. The Core Problem

### 2.1 Notation

Let's define the variables:

- **x₁:ₜ** = robot poses (positions + orientations) from time 1 to t
- **mⱼ** = position of the j-th landmark in the map
- **uₜ** = control input at time t (wheel encoder, velocity command)
- **zₜ** = observation (sensor measurement) at time t

The robot's **state** at time t is its pose **xₜ** = (x, y, θ) in 2D or (x, y, z, roll, pitch, yaw) in 3D.

### 2.2 Two Sub-Problems

**Motion model** (how the robot moves):
```
xₜ = f(xₜ₋₁, uₜ) + noise
```
Given the previous pose and a control command, predict the new pose. Odometry (wheel encoders, IMU) provides uₜ. But motion is noisy — wheels slip, IMU drifts.

**Observation model** (what the sensor sees):
```
zₜ = h(xₜ, mⱼ) + noise
```
Given the robot's pose and a landmark's position, predict what the sensor should measure. Compare prediction to actual measurement to correct the estimate.

### 2.3 Why It's Hard

1. **Uncertainty accumulates**: Small errors in odometry compound over time (dead reckoning drift).
2. **Data association**: When the robot sees a feature, which landmark does it correspond to? A wrong association corrupts the entire map.
3. **Consistency**: The map and trajectory estimates must remain consistent as new information arrives.
4. **Computational cost**: Maintaining all past poses and all map points is expensive.

```
Start                     After 100m                After 500m
  *                          *
  |                         /|                          ???
  |                        / |                       ->      <-
  |  true path            /  |                     ->    drift  <-
  v                      /   v                   ->                <-
  *                     *    *                  *~~~~~~~~~~~~~~~~*
                    estimated  true          estimated          true
```

---

## 3. Mathematical Foundations

### 3.1 Probability and Bayes' Theorem

SLAM is fundamentally a **probabilistic estimation** problem. We don't know the robot's pose exactly — we maintain a **probability distribution** over possible poses.

**Bayes' theorem**:
```
P(x | z) = P(z | x) * P(x) / P(z)
```

- **P(x)** = prior: what we believed before the measurement
- **P(z | x)** = likelihood: how likely is this measurement given pose x?
- **P(x | z)** = posterior: updated belief after seeing measurement z
- **P(z)** = normalizing constant

In SLAM, we compute:
```
P(x1:t, m | z1:t, u1:t)  proportional to  P(z1:t | x1:t, m) * P(x1:t | u1:t)
                                            <--- likelihood --->  <-- motion prior -->
```

### 3.2 Gaussian Distributions

Most SLAM systems represent uncertainty as **Gaussian (Normal) distributions** because:
- They are fully described by just a **mean** (mu) and **covariance** (Sigma)
- Multiplying Gaussians stays Gaussian (conjugate prior)
- Linear transformations of Gaussians stay Gaussian

A 2D robot pose state: **x** = (x, y, theta) has mean **mu** and 3x3 covariance **Sigma**:
```
Sigma = | s_xx   s_xy   s_xth |
        | s_yx   s_yy   s_yth |
        | s_thx  s_thy  s_thth|
```
The diagonal entries are the variance of each dimension; the off-diagonal entries capture correlations.

### 3.3 The Predict-Update Cycle

All SLAM algorithms follow this two-step cycle:

**Predict step** (motion update):
```
Use the motion model and control input to propagate the state estimate forward.
Uncertainty GROWS because motion is noisy.

mu_bar_t  = f(mu_{t-1}, u_t)
Sig_bar_t = F_t * Sigma_{t-1} * F_t' + Q_t
```
where F_t is the Jacobian of f, and Q_t is the motion noise covariance.

**Update step** (measurement correction):
```
Use the sensor measurement to correct the prediction.
Uncertainty SHRINKS because measurements provide information.

K_t     = Sig_bar_t * H_t' * inv(H_t * Sig_bar_t * H_t' + R_t)   <- Kalman gain
mu_t    = mu_bar_t + K_t * (z_t - h(mu_bar_t))                    <- correct mean
Sigma_t = (I - K_t * H_t) * Sig_bar_t                             <- shrink covariance
```
where H_t is the Jacobian of h, and R_t is the sensor noise covariance.

### 3.4 Rigid Body Transformations

A robot in 3D space has a **pose** = position + orientation.

**Rotation matrix** R (3x3, orthonormal):
- Describes orientation in 3D
- 9 numbers but only 3 degrees of freedom
- R * R' = I, det(R) = 1

**Transformation matrix** T (4x4 homogeneous):
```
T = | R  t |   where R = 3x3 rotation, t = 3x1 translation
    | 0  1 |
```

To transform a point p from frame A to frame B:
```
p_B = T_BA * p_A
```

**Composing transforms** (chain rule):
```
T_CA = T_CB * T_BA
```

**Lie groups** (SO(3), SE(3)):
- The space of rotation matrices is the Lie group SO(3)
- The space of rigid body transforms is SE(3)
- Lie algebra (so(3), se(3)) lets us do calculus on these curved spaces
- ORB-SLAM3 uses the Sophus library for SE(3)/SO(3) math

---

## 4. Sensor Types

### 4.1 Wheel Odometry

**How it works**: Count wheel rotations to estimate displacement.

```
dx    = (d_left + d_right) / 2 * cos(theta)
dy    = (d_left + d_right) / 2 * sin(theta)
dtheta = (d_right - d_left) / wheel_base
```

**Pros**: Cheap, high frequency (100-1000 Hz), no external dependency.
**Cons**: Accumulates drift, fails on wheel slip, doesn't work for aerial/underwater robots.

### 4.2 IMU (Inertial Measurement Unit)

Measures **linear acceleration** and **angular velocity**.

- Integrating acceleration -> velocity (drift grows as sqrt(t))
- Integrating velocity -> position (drift grows as t^1.5)
- Integrating gyroscope -> orientation (drift grows as sqrt(t))

**Pros**: Very high rate (100-1000 Hz), measures absolute acceleration.
**Cons**: Integrating noise leads to rapid drift. Must be fused with other sensors.

**IMU pre-integration**: In visual-inertial SLAM (ORB-SLAM3-VI), IMU measurements between two camera frames are pre-integrated into a single relative pose factor, making optimization efficient.

### 4.3 LiDAR

**How it works**: Emits laser pulses and measures the time of flight to compute distance to surfaces.

- **2D LiDAR**: Single plane scan, gives (distance, angle) per point
- **3D LiDAR**: Rotating multi-beam, gives point clouds (x, y, z, intensity)
- **Solid-state LiDAR**: No rotating parts, small field of view

**Point cloud from a 3D scan**:
```
p_i = (d_i * cos(az_i) * cos(el_i),
       d_i * sin(az_i) * cos(el_i),
       d_i * sin(el_i))
```

**Pros**: Direct 3D geometry, works in low light, large range (up to 200m).
**Cons**: Expensive, sparse point cloud, struggles with reflective/transparent surfaces.

**Key LiDAR SLAM algorithms**: LOAM, LIO-SAM, FAST-LIO2, SLAM Toolbox (2D)

### 4.4 Camera

**Monocular camera**: Single lens. Cannot directly measure depth (scale ambiguous). Must infer depth from feature motion across frames.

**Stereo camera**: Two cameras separated by a known **baseline** b.
- Depth from disparity: `Z = f * b / disparity`
- Where `disparity = x_left - x_right` (pixel difference of same point)
- Depth precision degrades with distance: sigma_Z ~ Z^2 / (f * b)

```
Left camera          Right camera
      *                    *
      |                    |
      |<------ baseline b -|
      |                    |
      v                    v
   [L image]            [R image]

   Point P projects to:
   - Left:  x_L
   - Right: x_R = x_L - disparity

   Depth: Z = f * b / (x_L - x_R)
```

**RGB-D camera**: Combines RGB image with per-pixel depth (structured light or ToF).
- Cheap depth (Intel RealSense, Kinect)
- Short range (0.3-8m typical), unreliable outdoors

**Event camera**: New sensor type. Outputs asynchronous events when pixel brightness changes. Extremely high temporal resolution (microseconds), ideal for fast motion.

### 4.5 The Carter / Hawk Stereo Camera (Isaac Sim)

Nova Carter uses the **HAWK stereo camera**:
- Resolution: 1920x1200 per eye
- Frame rate: 30 FPS
- Baseline: ~12 cm
- Horizontal FoV: ~120 degrees
- No distortion in simulation (ideal pinhole model)

---

## 5. Front-End: Perception

The front-end processes raw sensor data to extract **relative pose changes** between frames. This is also called **odometry**.

### 5.1 Feature-Based Visual Odometry

**Pipeline**:
```
Frame t-1                    Frame t
[image]                      [image]
   |                            |
   v                            v
Detect features            Detect features
   |                            |
   v                            v
Compute descriptors        Compute descriptors
        |                  |
        v                  v
        Match features
              |
              v
        Estimate relative pose
              |
              v
        Update trajectory
```

### 5.2 Feature Detection

A **feature** is a distinctive point in an image that can be reliably detected across different viewpoints and lighting conditions.

Good features should be:
- **Repeatable**: Found at the same location in different images of the same scene
- **Distinctive**: Unique enough to be matched correctly
- **Invariant**: Stable under rotation, scale, illumination changes

**FAST (Features from Accelerated Segment Test)**:
A point is a corner if a circle of 16 pixels around it has at least 12 consecutive pixels all brighter or all darker than the center + threshold.
- Very fast (hence the name)
- Not scale-invariant by itself

**Harris Corner**:
Computes the second moment matrix M of image gradients. A corner has two large eigenvalues of M.
- Corner response: R = det(M) - k * trace(M)^2

**ORB (Oriented FAST and Rotated BRIEF)**:
- Uses FAST for detection
- Adds orientation via intensity centroid
- Uses BRIEF descriptor with learned optimal pairs
- Scale-invariant via image pyramid
- ~100x faster than SIFT, used in ORB-SLAM3

### 5.3 Feature Descriptors

A **descriptor** is a compact vector that describes the local appearance around a feature point. It enables matching.

**BRIEF (Binary Robust Independent Elementary Features)**:
- Compares intensity of n pairs of pixels in a patch
- Outputs a binary string of n bits
- Matching = Hamming distance (count differing bits)
- 256-bit descriptor for ORB

```
Patch around keypoint:
. . . . . .
. . p1 . .  -> compare I(p1) vs I(p2) -> 0 or 1
. . .  p2 .
. . . . . .

Repeat for 256 pairs -> 256-bit descriptor
```

**Matching**: For each feature in frame A, find the feature in frame B with minimum Hamming distance. Apply ratio test: the best match distance must be < 0.7 * second-best distance (Lowe's ratio test).

### 5.4 Pose Estimation from Feature Matches

Given matched features between two frames, how do we compute the relative pose?

**Essential Matrix (E)** for calibrated cameras:
- Encodes the rotation R and translation t (up to scale) between two views
- `x2' * E * x1 = 0` (epipolar constraint)
- Computed from 5+ point correspondences (5-point algorithm) or 8 (8-point)
- Decompose E into 4 possible (R, t) solutions; disambiguate with depth check

**Perspective-n-Point (PnP)** when 3D map points are known:
- Given n 2D-3D correspondences, solve for camera pose
- Used in ORB-SLAM3 tracking: project map points into current frame, find 2D matches, solve PnP
- RANSAC wraps PnP to handle outliers

### 5.5 RANSAC (Random Sample Consensus)

Robust estimation in the presence of outliers (mismatched features):

```
Repeat N times:
  1. Randomly sample minimum points (e.g. 8 for E matrix)
  2. Compute model from sample
  3. Count inliers (points consistent with model within threshold)
  4. Keep model with most inliers

Final: Refit model using all inliers of best model
```

With w = inlier fraction and s = sample size, needed iterations:
```
N = log(1 - p) / log(1 - w^s)
```
Example: 50% inliers, 8-point algorithm, 99% confidence -> N ~1177 iterations.

### 5.6 Direct Methods vs Feature-Based

| Property | Feature-Based (ORB-SLAM3) | Direct (DSO, LSD-SLAM) |
|----------|--------------------------|------------------------|
| Uses | Sparse keypoints + descriptors | Raw pixel intensities |
| Speed | Moderate | Fast |
| Texture requirement | Needs textured surfaces | Works on weak texture |
| Illumination | Descriptor is somewhat invariant | Sensitive |
| Accuracy | High in textured scenes | High in any scene |
| Relocalization | Easy via bag-of-words | Hard |

---

## 6. Back-End: Estimation

The back-end takes noisy relative pose measurements from the front-end and produces a globally **consistent** map and trajectory.

### 6.1 The SLAM Graph

Every SLAM system eventually builds a **pose graph**:
- **Nodes**: Robot poses x1, x2, ..., xn (and optionally landmark positions mj)
- **Edges**: Relative pose measurements between nodes (from odometry or loop closures)

```
x1 --e12-- x2 --e23-- x3 --e34-- x4
                                  |
                            (loop closure)
                                  |
x1 --------e14--------------------+
```

Each edge carries:
- Measurement **zij**: relative pose from xi to xj (as seen by sensors)
- Information matrix **Omega_ij** (inverse covariance): how much to trust this edge

### 6.2 Maximum A Posteriori (MAP) Estimation

SLAM solves:
```
x* = argmin  sum_ij  || z_ij - h(x_i, x_j) ||^2_Omega_ij
```

This is a **nonlinear least squares** problem. We minimize the sum of squared residuals (errors between predicted and measured relative poses), weighted by information matrices.

### 6.3 Bundle Adjustment (BA)

In visual SLAM, BA jointly optimizes:
- Camera poses (keyframe positions and orientations)
- 3D map point positions
- Minimizes reprojection error: distance between observed 2D feature and projected 3D point

```
Reprojection error for point j seen from camera i:
e_ij = u_ij - pi(T_i * m_j)

where:
  u_ij = observed 2D pixel
  pi() = projection function (pinhole camera model)
  T_i  = camera pose
  m_j  = 3D map point

Minimize: sum_i sum_j  rho( ||e_ij||^2_Sigma )
where rho() = robust loss function (Huber) to downweight outliers
```

**Types of BA in ORB-SLAM3**:
- **Local BA**: Optimize only recent keyframes + their visible map points (bounded cost, runs in mapping thread)
- **Global BA**: Optimize all keyframes + map points (expensive, triggered after loop closure)

### 6.4 Nonlinear Optimization

BA is solved iteratively using:

**Gauss-Newton**:
```
H * dx = -b
H = J' * Omega * J       (approximation of Hessian)
b = J' * Omega * r       (gradient)
dx = -inv(H) * b         (solve linear system)
x  <-  x + dx            (update)
```

**Levenberg-Marquardt (LM)**:
```
(H + lambda * I) * dx = -b
```
- lambda large -> gradient descent (robust far from minimum)
- lambda small -> Gauss-Newton (fast near minimum)
- lambda adapts based on whether step improves cost

**Sparse structure of H**: In SLAM, H has a sparse block structure because each observation only connects a camera to a map point. **Schur complement** exploits this to efficiently solve the linear system by marginalizing map points.

**Libraries**:
- **g2o** (used by ORB-SLAM3): General Graph Optimization
- **Ceres Solver** (Google): General nonlinear least squares
- **GTSAM** (Georgia Tech): Factor graph optimization
- **iSAM2**: Incremental smoothing and mapping with Bayes trees

---

## 7. Loop Closure

### 7.1 Why Loop Closure Matters

As the robot navigates, odometry drift accumulates. After a long path, when the robot returns to a previously visited place, its estimated position may be far off:

```
True path:              Estimated path (with drift):
    *--*--*                 *--*--*
    |       |               |       \
    |       |               |        \
    *--*--*                 *--*      *  <- drift: doesn't close
```

Loop closure detects that the robot has returned to a known place and **corrects** the entire trajectory to be globally consistent.

### 7.2 Place Recognition

**Problem**: Given the current sensor reading, has the robot been here before?

**Bag-of-Words (BoW)** for cameras (DBoW2 in ORB-SLAM3):

1. **Build vocabulary offline**: Cluster millions of feature descriptors into a tree of **visual words** (k-means, tree structure for fast lookup)
2. **Represent each keyframe as a BoW vector**: Histogram of visual word frequencies, weighted by tf-idf
3. **Query**: Find keyframes with highest BoW similarity score to current frame
4. **Geometric verification**: Run RANSAC to verify candidate has sufficient inlier feature matches

```
BoW vector for a frame:
[word1: 0.03, word2: 0.0, word3: 0.12, word4: 0.0, word5: 0.07, ...]
                                                  ^
                                        similarity = dot product
```

### 7.3 Loop Correction

Once a loop is detected between keyframe xi and xj:

1. Compute relative pose between them (Sim3 including scale in monocular case)
2. Add a loop edge to the pose graph
3. **Pose graph optimization**: Distribute the accumulated error across all keyframes along the loop
4. Optionally run **global bundle adjustment** to refine map points

---

## 8. Filter-Based SLAM

### 8.1 Extended Kalman Filter (EKF-SLAM)

The classical SLAM approach (circa 2001, Thrun, Burgard, Fox).

**State vector** augments robot pose with all landmark positions:
```
mu = [x, y, theta, m1x, m1y, m2x, m2y, ..., mNx, mNy]'
```

Size: (3 + 2N) x 1 for N 2D landmarks.

**Covariance matrix** (3+2N) x (3+2N):
```
Sigma = | Sigma_xx   Sigma_xm |
        | Sigma_mx   Sigma_mm |

Sigma_xx = robot pose uncertainty
Sigma_mm = landmark position uncertainty
Sigma_xm = correlation between robot and landmarks
```

**Problems with EKF-SLAM**:
- **O(N^2) memory**: Covariance matrix grows quadratically with number of landmarks
- **O(N^2) update cost**: Computing Kalman gain is expensive
- **Linearization errors**: EKF linearizes nonlinear models (Jacobians), inaccurate for large uncertainties
- Practical limit: ~1000 landmarks

### 8.2 Particle Filter SLAM (FastSLAM)

Instead of one Gaussian, maintain **M particles**, each representing a possible trajectory:

```
Particle i: { x_i_1:t,  m1_i, m2_i, ..., mN_i }
              trajectory    individual landmark maps
```

The key insight: **given the trajectory**, each landmark is independent, so each particle carries N independent Kalman filters for landmarks.

**Pros**:
- Handles multimodal distributions (multiple hypotheses)
- O(M * N * log N) complexity
- Handles non-Gaussian noise

**Cons**:
- Particle degeneracy in high-dimensional spaces
- Memory proportional to M (number of particles)

**GMapping**: Popular particle filter SLAM for 2D LiDAR, used in ROS Navigation Stack.

---

## 9. Graph-Based SLAM

Modern SLAM systems use **graph optimization** rather than filters. This is the approach used by ORB-SLAM3, Cartographer, RTAB-Map, and most current systems.

### 9.1 Pose Graph Formulation

```
                    Observation edges
Robot trajectory:   from odometry / VO
x1 --------> x2 --------> x3 --------> x4
^                                        ^
|                                        |
+------------ loop closure edge ---------+
```

Each edge represents a **constraint**:
- **Odometry edges**: From wheel encoders, IMU pre-integration
- **Visual odometry edges**: From feature matching between keyframes
- **Loop closure edges**: From place recognition + geometric verification
- **Landmark edges**: From feature-to-3D-point associations (full SLAM)

### 9.2 Factor Graphs

Factor graphs explicitly separate **variables** (nodes) from **factors** (constraints/measurements):

```
x1 --[f12]-- x2 --[f23]-- x3
|                           |
+--------[f_loop]-----------+

x1, x2, x3 = variable nodes (robot poses)
f12, f23   = odometry factors
f_loop     = loop closure factor
```

The joint probability factorizes:
```
P(x1:n | z1:m)  proportional to  product_i  f_i(x_i, z_i)
```

MAP estimation = minimizing sum of negative log factors = nonlinear least squares.

### 9.3 iSAM2 / Incremental Solving

Running full BA after every frame is expensive. **iSAM2** uses a **Bayes tree** data structure to:
1. Update only the variables affected by new measurements
2. Re-linearize only the changed parts of the graph
3. Maintain full smoothing solution incrementally

Result: Near-constant time updates for typical SLAM operation, with full batch optimization only when needed (loop closures).

---

## 10. Visual SLAM Deep Dive

### 10.1 The Visual SLAM Pipeline

```
Raw images
    |
    v
[1. Feature Detection & Description]
    |
    v
[2. Feature Tracking / Matching]
    |
    v
[3. Pose Estimation] <-- Map points (3D)
    |                          ^
    v                          |
[4. Keyframe Selection]        |
    |                          |
    v                          |
[5. Local Mapping] ------------+
    |
    v
[6. Loop Detection]
    |
    v
[7. Pose Graph / Bundle Adjustment Optimization]
    |
    v
Trajectory + 3D Map
```

### 10.2 Keyframes

Processing every frame is wasteful. A **keyframe** is a selected frame that carries sufficient new information:

**Keyframe selection criteria** (ORB-SLAM3):
- Current frame shares < 90% features with reference keyframe (robot moved enough)
- More than 50 frames since last keyframe OR tracking is weak (few matches)
- Camera has moved enough (translation threshold)

Keyframes are the "backbone" of the map. Between keyframes, we only track features (fast). Keyframes trigger map point creation and local BA.

### 10.3 Map Points

A **map point** is a 3D point in the world that has been observed from multiple keyframes.

Each map point stores:
- 3D world position **X**
- Descriptor (mean of all descriptors from observing keyframes)
- Normal direction (mean viewing direction)
- Min/max observable distance (scale bounds)

Map point creation:
1. A feature in one keyframe is matched to a feature in another keyframe
2. The 3D position is triangulated from the two observations
3. The map point is added to the map

### 10.4 Triangulation

Given two camera poses T1, T2 and two matched image points u1, u2, find the 3D point X:

```
u1 = pi(T1 * X)
u2 = pi(T2 * X)

This is overdetermined (4 equations, 3 unknowns).
Solved via SVD (Direct Linear Transform):

A * X = 0
A = | u1 x P1 |   (2x4 from each camera)
    | u2 x P2 |

X = last column of V in SVD(A) = U * S * V'
```

Quality check: triangulated point must have positive depth in both cameras and small reprojection error.

### 10.5 Relocalization

When tracking fails (fast motion, occlusion, low texture), the system enters **Lost** state. Relocalization:

1. Compute BoW vector for current frame
2. Find keyframe candidates with high BoW similarity
3. For each candidate: match features, run PnP-RANSAC
4. Accept if enough inliers found
5. Resume tracking from matched keyframe

---

## 11. ORB-SLAM3 Architecture

ORB-SLAM3 (2020, Campos et al.) is the state-of-the-art feature-based visual SLAM system. It runs **three parallel threads**:

```
+--------------------------------------------------+
|                  ORB-SLAM3                       |
|                                                  |
|  +--------------+  +--------------+  +---------+ |
|  |   Tracking   |  |Local Mapping |  |  Loop   | |
|  |   Thread     |  |   Thread     |  | Closing | |
|  |              |  |              |  | Thread  | |
|  | - ORB extract|  | - New KF     |  |         | |
|  | - Pose est.  |  | - Map point  |  | - BoW   | |
|  | - KF decide  |->|   creation   |->| query   | |
|  |              |  | - Local BA   |  | - Sim3  | |
|  |              |  | - Culling    |  | - PGO   | |
|  +--------------+  +--------------+  | - Gbl BA| |
|                                      +---------+ |
|                                                  |
|           Atlas (Multi-Map Manager)              |
|  +-----------------------------------------+    |
|  |  Active Map  |  Stored Maps  |  Merge   |    |
|  +-----------------------------------------+    |
+--------------------------------------------------+
```

### 11.1 Tracking Thread (Real-Time, ~30 Hz)

Runs on every frame. Must complete within one frame period.

**State machine**:
```
NOT_INITIALIZED -> OK -> RECENTLY_LOST -> LOST
                   ^                        |
                   +---- Relocalization ----+
```

**Steps**:
1. Extract ORB features (left + right for stereo)
2. Stereo matching -> get 3D depth for features with disparity
3. Predict pose using constant velocity motion model
4. **Track local map**: Project nearby map points into frame, search for matches, refine pose with motion-only BA
5. Decide if new keyframe needed

### 11.2 Local Mapping Thread (Near Real-Time)

Processes new keyframes, enriches the map:

1. **Process new keyframe**: Compute BoW, update map point observations, update covisibility graph
2. **Cull recent map points**: Remove points seen by too few keyframes
3. **Create new map points**: Triangulate matches between current KF and covisible KFs
4. **Local Bundle Adjustment**: Optimize current KF + covisible KFs + their map points
5. **Cull keyframes**: Remove redundant keyframes (90% points visible from 3+ other KFs)

**Covisibility graph**: A graph where KFs are nodes and edges connect KFs sharing >= 15 map points. Used to find which KFs to include in local BA.

### 11.3 Loop Closing Thread (Occasional)

Runs whenever a new keyframe is added:

1. **Candidate detection**: Query DBoW2 database, find keyframes with similar BoW
2. **Consistency check**: Candidate must appear in 3 consecutive frames
3. **Compute Sim3**: Find similarity transform (scale + rotation + translation)
4. **Loop fusion**: Merge map points from the two sides of the loop
5. **Essential graph optimization**: Pose graph optimization over essential graph
6. **Global BA**: Full bundle adjustment (can take seconds)

### 11.4 Atlas: Multi-Map

ORB-SLAM3 introduces the **Atlas** — a collection of maps:

- When tracking is lost and relocalization fails -> start a **new sub-map**
- When place recognition connects two sub-maps -> **merge** them
- Enables SLAM in scenarios with extended periods of visual deprivation (elevators, tunnels)

### 11.5 Stereo-Specific Details

In stereo mode:
- Left camera is the reference; right provides depth
- Features with stereo match get depth: `Z = f * b / disparity`
- Features without stereo match (only in left): treated as monocular features
- Initialization is immediate (no scale ambiguity unlike monocular)
- **Stereo odometry** is robust to pure rotation (monocular is degenerate)

---

## 12. Coordinate Frames and Transforms

### 12.1 TF Tree in ROS2

ROS2 uses **tf2** to manage coordinate frame transforms. Every robot has a tree of frames:

```
map  (global, fixed frame - set by SLAM)
 |
 +-- odom  (local, drifting-ok frame - set by odometry)
      |
      +-- base_link  (robot body)
           |
           +-- imu_link
           +-- front_stereo_camera_left_optical
           +-- front_stereo_camera_right_optical
           +-- front_2d_lidar
           +-- front_3d_lidar
```

**REP 105** (ROS Enhancement Proposal) defines frame conventions:
- `map`: World-fixed. Set by SLAM. Large discrete jumps allowed (loop closures).
- `odom`: World-fixed. Odometry-based. Continuous, no jumps, but drifts over time.
- `base_link`: Robot base. Rigid body frame.

**REP 103** coordinate conventions:
- x = forward
- y = left
- z = up
- Right-hand coordinate system

### 12.2 Camera Coordinate Conventions

**ROS convention** (camera_optical frame):
- z = forward (into scene)
- x = right
- y = down

**Isaac Sim world frame**:
- z = up
- x = forward
- y = left

The ROS2 bridge in Isaac Sim handles the convention conversion automatically.

### 12.3 Projection Model (Pinhole Camera)

The **pinhole camera model** maps 3D points to 2D pixels:

```
Intrinsic matrix K:
K = | fx   0   cx |
    |  0  fy   cy |
    |  0   0    1 |

Projection of 3D point P = (X, Y, Z) in camera frame:
u = fx * X/Z + cx
v = fy * Y/Z + cy
```

**Parameters**:
- `fx`, `fy`: focal lengths in pixels
- `cx`, `cy`: principal point (image center, typically)

**From camera_info in ROS2**:
- `K` = 3x3 intrinsic matrix (above)
- `D` = distortion coefficients [k1, k2, p1, p2, k3] (all zeros in Isaac Sim)
- `P` = 3x4 projection matrix (for stereo: P_right[0,3] = -fx * baseline)
- `R` = rectification rotation (identity for ideal stereo)

---

## 13. Evaluation Metrics

### 13.1 Absolute Trajectory Error (ATE)

Measures global consistency of the estimated trajectory vs. ground truth:

```
ATE_rmse = sqrt( (1/n) * sum_i  ||p_i_est - S * p_i_gt||^2 )
```

S is the optimal alignment (Sim3) between estimated and ground truth trajectories. Lower is better. This is the primary metric for SLAM accuracy.

### 13.2 Relative Pose Error (RPE)

Measures local consistency over segments of length delta:

```
RPE_i = (T_i_gt^-1 * T_{i+d}_gt)^-1 * (T_i_est^-1 * T_{i+d}_est)
```

Reports translation error (m/m or m) and rotation error (deg/m). Better for measuring odometry drift independent of global alignment.

### 13.3 Standard Benchmark Datasets

| Dataset | Sensors | Environment | Note |
|---------|---------|-------------|------|
| EuRoC MAV | Stereo + IMU | Indoor | UAV sequences, used for ORB-SLAM3 evaluation |
| KITTI | Stereo + LiDAR + GPS | Outdoor driving | Classic outdoor benchmark |
| TUM RGB-D | RGB-D | Indoor | Handheld, various motions |
| TartanAir | Stereo + depth + IMU | Simulation | Challenging environments |

---

## 14. Common Failure Modes

### 14.1 Tracking Loss

**Symptoms**: "SLAM Lost" state, no pose output

**Causes**:
- Fast rotational motion (motion blur, feature tracking fails)
- Moving into a textureless area (blank wall, ceiling)
- Sudden illumination change
- Camera obscured

**Mitigations**:
- Increase `ORBextractor.nFeatures`
- Lower `ORBextractor.iniThFAST` to detect weaker corners
- Add IMU for inertial odometry during visual failure
- Use direct methods alongside feature methods

### 14.2 Scale Drift (Monocular Only)

**Symptoms**: Map shape is correct but scale is wrong. Accumulated scale error.

**Cause**: Monocular SLAM cannot observe absolute scale. Scale drifts over time.

**Mitigations**:
- Use stereo (no scale ambiguity -- this is our setup)
- Fuse with IMU (gravity provides scale)
- Use known-size objects for scale initialization

### 14.3 Incorrect Loop Closure

**Symptoms**: Map suddenly deforms; areas overlap incorrectly

**Cause**: Two geometrically similar but different places incorrectly identified as the same (perceptual aliasing). e.g., Two identical corridors.

**Mitigations**:
- Geometric verification (RANSAC must find enough inliers)
- Require consistency over multiple frames
- Raise similarity score threshold

### 14.4 Map Point Bloat

**Symptoms**: Memory grows unbounded; system slows down

**Cause**: Too many keyframes and map points; redundant keyframes not culled

**Mitigations**:
- Tune keyframe culling (90% threshold in ORB-SLAM3)
- Enable map compression / subsampling
- Limit map extent (sliding window)

---

## 15. Further Reading

### Textbooks

- **Probabilistic Robotics** (Thrun, Burgard, Fox, 2005) -- foundational text, covers EKF/particle SLAM
- **State Estimation for Robotics** (Barfoot, 2017) -- rigorous Lie group approach, free PDF available
- **Multiple View Geometry in Computer Vision** (Hartley & Zisserman, 2003) -- camera geometry bible
- **A micro Lie theory** (Joan Sola) -- short, intuitive intro to Lie groups for SLAM

### Key Papers

- **ORB-SLAM3** (Campos et al., 2021) -- arXiv:2007.11898
- **ORB-SLAM2** (Mur-Artal & Tardos, 2017) -- IEEE Transactions on Robotics
- **g2o** (Kummerle et al., 2011) -- general graph optimization framework
- **DBoW2** (Galvez-Lopez & Tardos, 2012) -- bag-of-words for place recognition
- **LIO-SAM** (Shan et al., 2020) -- tightly-coupled LiDAR-IMU SLAM
- **VINS-Mono** (Qin et al., 2018) -- monocular visual-inertial SLAM

### Online Resources

- **Cyrill Stachniss lectures** (YouTube) -- best free SLAM course, covers EKF to graph SLAM to modern systems
- **OpenSLAM.org** -- collection of open-source SLAM implementations
- **SLAM Toolbox** (Steve Macenski) -- production-quality ROS2 2D LiDAR SLAM

### Code to Study

- `UZ-SLAMLab/ORB_SLAM3` -- read `Tracking.cc`, `LocalMapping.cc`, `LoopClosing.cc`
- `RainerKuemmerle/g2o` -- understand how pose graph optimization works
- `dorian3d/DBoW2` -- bag-of-words vocabulary tree implementation
- `stevenlovegrove/Pangolin` -- visualization library used by ORB-SLAM3

---

## 16. Worked Example: 1D Kalman Filter

Before tackling full SLAM, build intuition with the simplest possible case: a robot moving along a 1D line, estimating its own position.

### 16.1 Setup

```
State:       x = position (scalar)
Motion:      x_t = x_{t-1} + u_t + noise,   noise ~ N(0, Q)
Observation: z_t = x_t + noise,              noise ~ N(0, R)
```

Numbers for this example:
- True start position: x = 0
- Motion noise variance Q = 1.0 (odometry is noisy)
- Sensor noise variance R = 0.5 (sensor is more precise)
- Initial estimate: mu = 0, sigma^2 = 1.0

### 16.2 Step-by-Step: Three Time Steps

**Time t=1: Robot moves forward u=1**

Predict:
```
mu_bar  = mu + u       = 0 + 1   = 1.0
sig_bar = sigma^2 + Q  = 1.0 + 1.0 = 2.0
```
Uncertainty grew because we applied noisy motion.

Observe: sensor reads z=1.2

Update:
```
K = sig_bar / (sig_bar + R)  = 2.0 / (2.0 + 0.5) = 0.8

mu    = mu_bar + K*(z - mu_bar)  = 1.0 + 0.8*(1.2 - 1.0) = 1.16
sigma^2 = (1 - K) * sig_bar      = 0.2 * 2.0            = 0.4
```
Uncertainty shrank (0.4 < 2.0) because the observation provided information.

**Time t=2: Robot moves forward u=1**

Predict:
```
mu_bar  = 1.16 + 1    = 2.16
sig_bar = 0.4 + 1.0   = 1.4
```

Observe: z=2.8

Update:
```
K       = 1.4 / (1.4 + 0.5) = 0.737
mu      = 2.16 + 0.737*(2.8 - 2.16) = 2.16 + 0.472 = 2.63
sigma^2 = (1 - 0.737) * 1.4 = 0.368
```

**Time t=3: Robot stops u=0**

Predict:
```
mu_bar  = 2.63 + 0   = 2.63
sig_bar = 0.368 + 1.0 = 1.368
```

Observe: z=2.7 (two consecutive observations to show convergence)

Update 1:
```
K       = 1.368 / (1.368 + 0.5) = 0.733
mu      = 2.63 + 0.733*(2.7 - 2.63) = 2.681
sigma^2 = 0.267 * 1.368 = 0.365
```

Update 2 (another sensor reading z=2.65):
```
K       = 0.365 / (0.365 + 0.5) = 0.422
mu      = 2.681 + 0.422*(2.65 - 2.681) = 2.668
sigma^2 = 0.578 * 0.365 = 0.211
```

### 16.3 Key Observations

1. **Predict always increases uncertainty** (sigma grows by Q each step)
2. **Update always decreases uncertainty** (sigma shrinks toward R)
3. **Kalman gain K** balances: K near 1 = trust sensor; K near 0 = trust prediction
4. Steady-state sigma is determined by Q/R ratio, not initial value
5. More sensor updates -> lower uncertainty, regardless of motion

---

## 17. Worked Example: 2D EKF-SLAM

Now a robot in 2D space with two landmarks. This shows the full EKF-SLAM cycle.

### 17.1 Setup

```
Robot state: [x, y, theta] (position + heading)
Landmarks:   m1 = [4, 2],  m2 = [2, 5]  (unknown to robot)
Start:       x=[0,0,0],  all uncertainty = 0

Motion model (differential drive):
  x_new     = x + d * cos(theta + alpha/2)
  y_new     = y + d * sin(theta + alpha/2)
  theta_new = theta + alpha

  where d = distance traveled, alpha = turn angle

Observation model (range-bearing):
  r   = sqrt((mx - x)^2 + (my - y)^2)      (distance to landmark)
  phi = atan2(my - y, mx - x) - theta      (bearing angle)
  z   = [r, phi]
```

### 17.2 Step 1: Move forward d=1, alpha=0

State before: mu = [0, 0, 0]

Predict (apply motion model):
```
mu_bar = [0 + 1*cos(0), 0 + 1*sin(0), 0] = [1, 0, 0]
```

Compute Jacobian F of motion model w.r.t. state:
```
F = | 1  0  -d*sin(theta+alpha/2) |   = | 1  0  0 |
    | 0  1   d*cos(theta+alpha/2) |     | 0  1  1 |
    | 0  0   1                    |     | 0  0  1 |
```

Propagate covariance (assume Q = diag(0.01, 0.01, 0.001)):
```
Sigma_bar = F * Sigma * F' + Q
          = I * 0 * I' + Q   (zero initial covariance)
          = Q = diag(0.01, 0.01, 0.001)
```

### 17.3 Step 2: Observe Landmark 1

Sensor detects: r=3.606, phi=-0.464  (true values from geometry)

Predict what sensor should see given mu_bar = [1, 0, 0]:
```
dx = mx - x = 4 - 1 = 3
dy = my - y = 2 - 0 = 2
q  = dx^2 + dy^2 = 9 + 4 = 13

r_pred   = sqrt(q) = 3.606
phi_pred = atan2(dy, dx) - theta = atan2(2,3) - 0 = 0.588 - 0 = 0.588
```

Wait -- observed phi=-0.464 but predicted 0.588. The discrepancy:
```
innovation = z - z_pred = [3.606-3.606, -0.464-0.588] = [0, -1.052]
```

This large bearing discrepancy means our landmark position estimate (which is [4,2] from our prediction) needs correcting. But wait: on first observation, there IS no landmark estimate yet!

**First observation of a new landmark: Initialization**
```
mx = x + r * cos(phi + theta) = 1 + 3.606 * cos(-0.464 + 0) = 1 + 3 = 4
my = y + r * sin(phi + theta) = 0 + 3.606 * sin(-0.464 + 0) = 0 + (-1.67)...
```

Hmm, let me recalculate phi correctly. If robot is at [1,0,0] facing 0 degrees (along +x), landmark at [4,2]:
```
dx = 4-1=3, dy=2-0=2
r   = sqrt(13) = 3.606
phi = atan2(2, 3) - 0 = 33.69 degrees = 0.588 rad
```

Initialize landmark:
```
m1_x = 1 + 3.606 * cos(0.588 + 0) = 1 + 3 = 4.0
m1_y = 0 + 3.606 * sin(0.588 + 0) = 0 + 2 = 2.0
```

Landmark 1 is now in the map. On subsequent observations it will be refined via EKF update.

### 17.4 The Full Augmented State

After seeing landmark 1, the state vector becomes:
```
mu = [x, y, theta, m1x, m1y]   (5 elements)
```

And the 5x5 covariance:
```
Sigma = | Sigma_robot    Sigma_robot_m1  |
        | Sigma_m1_robot  Sigma_m1        |
```

The key insight: **the robot-to-landmark cross-covariance** Sigma_robot_m1 is NOT zero. When the robot moves, we become less sure about both the robot position AND the landmark positions (because we observed those landmarks relative to the robot).

### 17.5 The Benefit of Closing a Loop

After the robot travels around and re-observes landmark 1 from a different angle:

```
Before loop closure:  robot uncertainty = large ellipse
                      landmark uncertainty = medium ellipse

After loop closure:   robot uncertainty = shrinks dramatically
                      landmark uncertainty = also shrinks
                      (because now two independent constraints exist)
```

The correlation in the covariance matrix is what allows this. Updating the robot position propagates uncertainty reduction to all correlated landmarks, and vice versa.

---

## 18. Python Pseudocode for Core Algorithms

These are not runnable code — they are algorithm skeletons to make the math concrete.

### 18.1 EKF-SLAM

```python
import numpy as np

class EKF_SLAM:
    def __init__(self, n_landmarks):
        N = n_landmarks
        # State: [x, y, theta, m1x, m1y, ..., mNx, mNy]
        self.mu = np.zeros(3 + 2*N)
        self.Sigma = np.zeros((3+2*N, 3+2*N))
        # Start with infinite uncertainty on landmarks
        self.Sigma[3:, 3:] = np.eye(2*N) * 1e6
        self.observed = [False] * N

    def predict(self, u_d, u_alpha, Q):
        """Apply motion model: move distance u_d, turn u_alpha."""
        x, y, theta = self.mu[:3]

        # Motion model
        x_new     = x + u_d * np.cos(theta + u_alpha/2)
        y_new     = y + u_d * np.sin(theta + u_alpha/2)
        theta_new = theta + u_alpha

        # Jacobian of motion model w.r.t. state
        F = np.eye(len(self.mu))
        F[0, 2] = -u_d * np.sin(theta + u_alpha/2)
        F[1, 2] =  u_d * np.cos(theta + u_alpha/2)

        # Motion noise only affects robot, not landmarks
        Q_full = np.zeros_like(self.Sigma)
        Q_full[:3, :3] = Q

        self.mu[0] = x_new
        self.mu[1] = y_new
        self.mu[2] = theta_new
        self.Sigma = F @ self.Sigma @ F.T + Q_full

    def update(self, j, z_r, z_phi, R):
        """Update from observation of landmark j: range r, bearing phi."""
        x, y, theta = self.mu[:3]
        mx = self.mu[3 + 2*j]
        my = self.mu[3 + 2*j + 1]

        # Initialize landmark on first observation
        if not self.observed[j]:
            self.mu[3+2*j]   = x + z_r * np.cos(z_phi + theta)
            self.mu[3+2*j+1] = y + z_r * np.sin(z_phi + theta)
            self.observed[j] = True
            mx = self.mu[3+2*j]
            my = self.mu[3+2*j+1]

        dx = mx - x
        dy = my - y
        q  = dx**2 + dy**2

        # Predicted observation
        r_pred   = np.sqrt(q)
        phi_pred = np.arctan2(dy, dx) - theta
        z_pred   = np.array([r_pred, phi_pred])
        z_obs    = np.array([z_r, z_phi])
        innovation = z_obs - z_pred
        # Normalize angle
        innovation[1] = np.arctan2(np.sin(innovation[1]),
                                    np.cos(innovation[1]))

        # Jacobian of observation model w.r.t. full state
        n = len(self.mu)
        H = np.zeros((2, n))
        # w.r.t. robot pose
        H[0, 0] = -dx / r_pred
        H[0, 1] = -dy / r_pred
        H[0, 2] =  0
        H[1, 0] =  dy / q
        H[1, 1] = -dx / q
        H[1, 2] = -1
        # w.r.t. landmark position
        H[0, 3+2*j]   =  dx / r_pred
        H[0, 3+2*j+1] =  dy / r_pred
        H[1, 3+2*j]   = -dy / q
        H[1, 3+2*j+1] =  dx / q

        # Kalman gain
        S = H @ self.Sigma @ H.T + R
        K = self.Sigma @ H.T @ np.linalg.inv(S)

        # Update
        self.mu    = self.mu + K @ innovation
        self.Sigma = (np.eye(n) - K @ H) @ self.Sigma
```

### 18.2 RANSAC for Pose Estimation

```python
import numpy as np

def ransac_essential_matrix(pts1, pts2, K, threshold=1.0, n_iters=1000):
    """
    Find essential matrix E from matched point pairs using RANSAC.
    pts1, pts2: Nx2 arrays of matched pixel coordinates
    K: 3x3 camera intrinsic matrix
    Returns: E, inlier_mask
    """
    best_E = None
    best_inliers = []
    n = len(pts1)

    # Normalize points
    pts1_n = (pts1 - K[:2, 2]) / np.array([K[0,0], K[1,1]])
    pts2_n = (pts2 - K[:2, 2]) / np.array([K[0,0], K[1,1]])

    for _ in range(n_iters):
        # Sample 8 random correspondences (8-point algorithm)
        idx = np.random.choice(n, 8, replace=False)
        sample1 = pts1_n[idx]
        sample2 = pts2_n[idx]

        # Estimate E from 8 points (simplified)
        E = estimate_essential_8pt(sample1, sample2)

        # Count inliers: check epipolar constraint |x2' E x1| < threshold
        inliers = []
        for i in range(n):
            x1 = np.array([pts1_n[i,0], pts1_n[i,1], 1.0])
            x2 = np.array([pts2_n[i,0], pts2_n[i,1], 1.0])
            error = abs(x2 @ E @ x1)
            if error < threshold:
                inliers.append(i)

        if len(inliers) > len(best_inliers):
            best_inliers = inliers
            best_E = E

    # Refit using all inliers
    best_E = estimate_essential_8pt(pts1_n[best_inliers],
                                     pts2_n[best_inliers])
    mask = np.zeros(n, dtype=bool)
    mask[best_inliers] = True
    return best_E, mask


def estimate_essential_8pt(pts1, pts2):
    """8-point algorithm for essential matrix."""
    n = len(pts1)
    A = np.zeros((n, 9))
    for i, (p1, p2) in enumerate(zip(pts1, pts2)):
        x1, y1 = p1
        x2, y2 = p2
        A[i] = [x2*x1, x2*y1, x2,
                y2*x1, y2*y1, y2,
                x1,    y1,    1 ]
    # E is last column of V in SVD
    _, _, Vt = np.linalg.svd(A)
    E = Vt[-1].reshape(3, 3)
    # Enforce rank-2 constraint on E
    U, s, Vt = np.linalg.svd(E)
    s[2] = 0
    E = U @ np.diag(s) @ Vt
    return E
```

### 18.3 ORB Feature Extraction (Conceptual)

```python
class ORBExtractor:
    def __init__(self, n_features=500, scale_factor=1.2, n_levels=8,
                 ini_th_fast=20, min_th_fast=7):
        self.n_features = n_features
        self.scale_factor = scale_factor
        self.n_levels = n_levels
        self.ini_th_fast = ini_th_fast
        self.min_th_fast = min_th_fast

        # Precompute scale pyramid parameters
        self.scale_factors = [scale_factor**i for i in range(n_levels)]
        self.inv_scale_factors = [1.0/s for s in self.scale_factors]

    def extract(self, image):
        """
        Returns: keypoints (list of (x, y, level, angle)),
                 descriptors (Nx256 bit array)
        """
        keypoints = []
        descriptors = []

        # 1. Build image pyramid (n_levels of downscaled images)
        pyramid = self._build_pyramid(image)

        for level, img_level in enumerate(pyramid):
            # 2. Detect FAST corners in this pyramid level
            kps = self._detect_fast(img_level, self.ini_th_fast)

            # If too few features, lower threshold
            if len(kps) < self.n_features // self.n_levels:
                kps = self._detect_fast(img_level, self.min_th_fast)

            # 3. Compute orientation (IC_Angle: intensity centroid)
            kps = self._compute_orientation(img_level, kps)

            # 4. Scale keypoints back to original image coordinates
            scale = self.scale_factors[level]
            kps_scaled = [(x*scale, y*scale, level, angle)
                          for (x, y, angle) in kps]

            # 5. Compute BRIEF descriptors (rotated by keypoint angle)
            descs = self._compute_brief(img_level, kps)

            keypoints.extend(kps_scaled)
            descriptors.extend(descs)

        # 6. Retain best n_features using quadtree distribution
        #    (ensures spatial spread, not all features in one corner)
        keypoints, descriptors = self._distribute_quadtree(
            keypoints, descriptors, self.n_features)

        return keypoints, descriptors

    def _compute_orientation(self, img, keypoints):
        """IC_Angle: intensity centroid within circular patch."""
        result = []
        for (x, y) in keypoints:
            patch = img[y-15:y+15, x-15:x+15]  # 31x31 patch
            m10 = sum(i * patch[r, c]
                      for r in range(31) for c, i in enumerate(range(-15, 16)))
            m01 = sum(j * patch[r, c]
                      for c in range(31) for r, j in enumerate(range(-15, 16)))
            angle = np.arctan2(m01, m10)  # Radians
            result.append((x, y, angle))
        return result
```

### 18.4 Bundle Adjustment (Conceptual)

```python
class BundleAdjustment:
    """
    Minimizes reprojection error:
      sum over all (camera i, point j) pairs:
        || u_ij - project(T_i, m_j, K) ||^2
    """

    def __init__(self, keyframes, map_points, observations, K):
        """
        keyframes:    list of 4x4 pose matrices T_i
        map_points:   list of 3D points m_j
        observations: dict {(i,j): (u, v)} -- pixel observation of point j from camera i
        K:            camera intrinsic matrix
        """
        self.keyframes = keyframes
        self.map_points = map_points
        self.observations = observations
        self.K = K

    def project(self, T, point_3d):
        """Project 3D point through camera pose T."""
        # Transform point to camera frame
        p_cam = T[:3, :3] @ point_3d + T[:3, 3]
        # Project to image
        u = self.K[0,0] * p_cam[0] / p_cam[2] + self.K[0,2]
        v = self.K[1,1] * p_cam[1] / p_cam[2] + self.K[1,2]
        return np.array([u, v])

    def reprojection_error(self, i, j):
        """Residual for observation of point j from camera i."""
        u_obs = np.array(self.observations[(i, j)])
        u_pred = self.project(self.keyframes[i], self.map_points[j])
        return u_obs - u_pred

    def total_cost(self):
        """Sum of squared reprojection errors."""
        cost = 0
        for (i, j), uv in self.observations.items():
            e = self.reprojection_error(i, j)
            cost += e @ e
        return cost

    def optimize(self, n_iters=20):
        """
        Gauss-Newton optimization.
        In practice, uses g2o / Ceres with analytic Jacobians.
        """
        for iteration in range(n_iters):
            # Build system: H * dx = -b
            n_params = len(self.keyframes)*6 + len(self.map_points)*3
            H = np.zeros((n_params, n_params))
            b = np.zeros(n_params)

            for (i, j), uv in self.observations.items():
                e = self.reprojection_error(i, j)
                J = self._compute_jacobian(i, j)  # 2 x (6 + 3)
                # Accumulate into H and b using Schur structure
                H += J.T @ J
                b += J.T @ e

            # Solve linear system (Schur complement for efficiency)
            dx = np.linalg.solve(H + 1e-6*np.eye(n_params), b)

            # Update poses and points
            self._apply_update(dx)

            cost = self.total_cost()
            print(f"Iter {iteration}: cost={cost:.4f}")
```

---

## 19. Stereo Vision and Depth in Detail

### 19.1 The Epipolar Geometry

When the same 3D point P is seen from two cameras, the two image points u1 and u2 lie on **conjugate epipolar lines**:

```
Camera 1 center: O1          Camera 2 center: O2
                   \               /
                    \             /
                     P (3D point)
                    / \
                   /   \
      u1 (in img1)     u2 (in img2)

The plane (O1, O2, P) is the epipolar plane.
The intersection of this plane with each image is an epipolar line.
u2 must lie on the epipolar line in image 2 (and vice versa).

Constraint: u2' * F * u1 = 0     (fundamental matrix)
            x2' * E * x1 = 0     (essential matrix, calibrated)
```

### 19.2 Stereo Rectification

For a stereo camera, we want to simplify matching by making epipolar lines horizontal (aligned with image rows). This is called **rectification**:

```
Original stereo:              Rectified stereo:
  Left     Right               Left       Right
 -------  -------            -------    -------
  . o                          . o            o
        o                              o
                (epipolar lines at angles)

After rectification, same row in both images = same epipolar line.
Search for matches only in 1D (along the row) instead of 2D.
```

Isaac Sim produces already-rectified stereo images (ideal pinhole cameras, no rotation between them). Real cameras require a calibration + rectification step.

### 19.3 Stereo Matching and Disparity

Finding the same point in both images = **correspondence problem**.

**Block matching** (simple approach):
```python
def compute_disparity(left_img, right_img, block_size=15, max_disparity=64):
    h, w = left_img.shape
    disparity = np.zeros((h, w))
    half_b = block_size // 2

    for y in range(half_b, h - half_b):
        for x in range(half_b, w - half_b):
            # Template: patch from left image
            template = left_img[y-half_b:y+half_b+1,
                                 x-half_b:x+half_b+1]
            best_d = 0
            best_cost = float('inf')

            # Search along epipolar line (same row) in right image
            # Right image point is always to the LEFT of left image point
            for d in range(0, min(max_disparity, x - half_b)):
                patch = right_img[y-half_b:y+half_b+1,
                                   x-d-half_b:x-d+half_b+1]
                cost = np.sum((template - patch)**2)  # SSD
                if cost < best_cost:
                    best_cost = cost
                    best_d = d

            disparity[y, x] = best_d

    return disparity
```

Real systems use **Semi-Global Matching (SGM)** which adds smoothness constraints.

### 19.4 Depth from Disparity

```
Z = f * b / disparity

where:
  f          = focal length in pixels
  b          = baseline (distance between camera centers) in meters
  disparity  = x_left - x_right  (in pixels)
  Z          = depth in meters

Example (Carter Hawk camera):
  f = 960 pixels  (at 1920 width)
  b = 0.12 m
  disparity = 10 pixels

  Z = 960 * 0.12 / 10 = 11.52 meters

Depth uncertainty: sigma_Z = Z^2 * sigma_d / (f * b)
  At Z=5m,   sigma_d=0.5px: sigma_Z = 25 * 0.5 / (960*0.12) = 0.109m
  At Z=20m,  sigma_d=0.5px: sigma_Z = 400 * 0.5 / 115.2     = 1.74m

=> Stereo depth degrades quadratically with distance.
   Good for close range; unreliable beyond ~50m for 12cm baseline.
```

### 19.5 The Effect of Baseline Length

Longer baseline = better depth precision, but:
- Harder to find correspondences (views are very different)
- Objects may be visible in one camera but not the other (occlusion)

Short baseline = easier matching, but coarser depth:

```
Baseline 6cm  (Intel RealSense):   good depth 0.3-3m
Baseline 12cm (Carter Hawk):       good depth 0.5-15m
Baseline 54cm (typical car stereo): good depth 2-100m
```

---

## 20. Image Pyramid and Multi-Scale Features

### 20.1 Why Multi-Scale?

A feature detector looking for a corner at one scale will miss the same corner when the robot is farther away (the corner looks smaller). The image pyramid solves this by processing the image at multiple resolutions.

```
Level 0 (original):  1920 x 1200 pixels  (scale 1.0)
Level 1:              1600 x 1000         (scale 1.2)
Level 2:              1333 x 833          (scale 1.44)
...
Level 7:              510 x 319           (scale 3.58)

Each level = previous level / scale_factor
Features from each level are rescaled back to original coordinates.
```

### 20.2 Detecting Features Across Scales

```
Original image:               Pyramid level 4 (smaller):
+------------------+          +---------+
|                  |          |         |
|   [big corner]   |          | [same   |
|                  |          |  corner |
|                  |          |  looks  |
+------------------+          |  small] |
                               +---------+

The corner is detected at the appropriate pyramid level where
its size matches the detector's preferred scale.
```

### 20.3 Scale-Consistent Descriptors

ORB computes the BRIEF descriptor on the image at the pyramid level where the feature was detected. This makes the descriptor scale-invariant: whether the feature is detected as a large corner (level 0) or small corner (level 7), the descriptor describes the same amount of local structure.

---

## 21. Visual-Inertial SLAM (VI-SLAM)

### 21.1 Why Fuse Camera and IMU?

Camera alone:
- No absolute scale (monocular)
- Fails during fast motion (blur), low texture, low light
- Slow update rate (30-60 Hz)

IMU alone:
- Provides scale via gravity
- High rate (100-1000 Hz)
- Measures rotation accurately (short term)
- Position/velocity drift rapidly due to double integration of accelerometer noise

Together they complement each other perfectly:
- IMU provides short-term pose between camera frames
- Camera corrects IMU drift over time
- Together: robust, scaled, accurate SLAM

### 21.2 IMU Measurement Model

The IMU measures in its own body frame:

```
Accelerometer: a_m = R_wb' * (a_w - g_w) + b_a + n_a
Gyroscope:     w_m = w_b + b_g + n_g

where:
  a_w = true acceleration in world frame
  g_w = gravity vector in world frame = [0, 0, -9.81]
  R_wb = rotation from body to world
  b_a  = accelerometer bias (slowly drifting, modeled as random walk)
  b_g  = gyroscope bias (slowly drifting)
  n_a, n_g = measurement noise
```

### 21.3 IMU Pre-Integration

Between two camera frames at times i and j, the IMU fires K times. Pre-integration summarizes these K measurements into a single relative pose measurement:

```
Delta_R_ij = product of incremental rotations from i to j
Delta_v_ij = sum of velocity changes
Delta_p_ij = sum of position changes

These are computed ONCE and reused during optimization.
When biases are updated during optimization, a first-order correction
is applied without re-integrating.
```

### 21.4 VI-SLAM State Vector

```
At each keyframe i, the state includes:
  - Pose: T_i = (R_i, p_i)
  - Velocity: v_i
  - IMU biases: b_a_i, b_g_i   (accelerometer + gyroscope)

Total per keyframe: 6 (pose) + 3 (vel) + 6 (biases) = 15 DOF
```

### 21.5 ORB-SLAM3 VI Initialization

Initialization is the hardest part of VI-SLAM (must estimate initial gravity direction, velocity, and biases from scratch):

1. Initialize vision-only SLAM (ORB-SLAM3 monocular)
2. Get a few seconds of keyframes with IMU data
3. Solve a closed-form linear system for:
   - Scale factor s (monocular scale)
   - Gravity direction g
   - Initial velocity v
   - Gyroscope bias b_g
4. Refine with full VI bundle adjustment

---

## 22. Dense, Semi-Dense, and Sparse Maps

SLAM systems differ in how many 3D points they maintain:

### 22.1 Sparse Maps (ORB-SLAM3)

```
Scene (bird's eye):            Sparse map:
[  wall  |  obj  |  wall  ]   . . .  . .
[  floor             floor]   (hundreds to thousands of points)
[  obj      table   chair ]   . .   .  . .
```

- Only keypoints (corners, blobs) are mapped
- Typically 1,000-10,000 points per map
- Fast to build and optimize
- Not useful for navigation obstacle avoidance (too sparse)
- Used for: localization, loop closure

### 22.2 Semi-Dense Maps (LSD-SLAM, DSO)

```
Semi-dense map:
(edges, high-gradient regions only)
|----edge----|  |--edge--|
              --           ---
```

- Track pixels with strong gradients (edges, texture boundaries)
- ~10x more points than sparse
- Still fast enough for real-time
- Better for visualization

### 22.3 Dense Maps

**Volumetric (OctoMap, VoxBlox)**:
- Divide space into voxels (3D pixels)
- Each voxel: occupied / free / unknown
- Used for: path planning, obstacle avoidance
- Memory: O(resolution^3), uses octree to compress empty space

**TSDF (Truncated Signed Distance Function)** (KinectFusion, TSDF++):
- Each voxel stores the signed distance to the nearest surface
- Positive = outside object, Negative = inside, Zero = on surface
- Allows high-quality mesh extraction (marching cubes)
- Requires depth sensor (RGB-D or stereo)
- GPU-accelerated in practice

**Neural Radiance Fields (NeRF)** (iMAP, NICE-SLAM):
- Implicit scene representation using a neural network
- Can synthesize novel views, high quality appearance
- Computationally expensive
- Active research area (2021-present)

### 22.4 Comparison

| Type | Points | Memory | Speed | Use Case |
|------|--------|--------|-------|----------|
| Sparse | ~5K | Low | Fast | Localization, loop closure |
| Semi-dense | ~50K | Med | Medium | Visualization |
| Dense voxel | Millions | High | Slow | Path planning |
| Dense TSDF | Millions | High | GPU needed | Mesh reconstruction |
| Neural | Continuous | Medium | Very slow | Photo-realistic rendering |

---

## 23. SLAM System Taxonomy

A map of the major SLAM systems and how they relate:

```
SLAM Systems
|
+-- Filter-based
|    +-- EKF-SLAM           (Thrun 2001) - classic, O(N^2), landmark-based
|    +-- UKF-SLAM           (sigma points, better nonlinear handling)
|    +-- Particle Filter
|         +-- FastSLAM 1.0  (Montemerlo 2002) - particle trajectory + EKF per landmark
|         +-- FastSLAM 2.0  (uses proposal from obs, more efficient)
|         +-- GMapping       (Grisetti 2007) - 2D LiDAR, grid maps, in ROS
|
+-- Graph-based / Smoothing
|    +-- 2D LiDAR
|    |    +-- Cartographer  (Google, 2016) - submaps + loop closure, ROS2
|    |    +-- SLAM Toolbox  (Macenski, 2019) - ROS2, lifelong SLAM
|    |    +-- Hector SLAM   (no odometry needed, uses scan matching)
|    |
|    +-- 3D LiDAR
|    |    +-- LOAM           (Zhang 2014) - feature-based, 6DOF
|    |    +-- LeGO-LOAM      (lightweight, for ground vehicles)
|    |    +-- LIO-SAM        (Shan 2020) - tightly-coupled LiDAR-IMU
|    |    +-- FAST-LIO2      (Xu 2022) - iterated EKF, very fast
|    |
|    +-- Visual (Feature-based)
|    |    +-- MonoSLAM       (Davison 2003) - first real-time monoSLAM
|    |    +-- PTAM           (Klein 2007) - parallel tracking & mapping
|    |    +-- ORB-SLAM       (Mur-Artal 2015)
|    |    +-- ORB-SLAM2      (Mur-Artal 2017) - stereo + RGB-D
|    |    +-- ORB-SLAM3      (Campos 2021) - VI + multi-map  <-- WE USE THIS
|    |
|    +-- Visual (Direct)
|    |    +-- DTAM           (Newcombe 2011) - dense, GPU
|    |    +-- LSD-SLAM       (Engel 2014) - semi-dense, large scale
|    |    +-- DSO            (Engel 2018) - photometric, sparse
|    |    +-- SVO            (Forster 2014) - semi-direct, fast
|    |
|    +-- Visual-Inertial
|         +-- MSCKF          (Mourikis 2007) - multi-state constraint KF
|         +-- VINS-Mono      (Qin 2018) - tightly coupled, monocular
|         +-- VINS-Fusion    (Qin 2019) - stereo + IMU
|         +-- ORB-SLAM3 VI   (Campos 2021) - visual inertial mode
|         +-- Kimera          (Rosinol 2020) - 3D mesh + semantics
|
+-- Learning-based (active research)
     +-- DeepVO             (CNN for VO)
     +-- UnDeepVO           (unsupervised)
     +-- TartanVO           (generalization across environments)
     +-- DROID-SLAM         (Teed 2021) - differentiable, recurrent
     +-- NeRF-SLAM variants (implicit map representation)
```

---

## 24. How to Debug a SLAM System

### 24.1 Debugging Checklist

When your SLAM system fails, work through this checklist in order:

**Step 1: Verify sensor data**
```bash
# Check that topics are publishing
ros2 topic hz /front_stereo_camera/left/image_raw

# Check image quality (open in viewer)
ros2 run rqt_image_view rqt_image_view

# Check that camera_info is correct
ros2 topic echo /front_stereo_camera/left/camera_info --once
# Verify K matrix looks like:
# [fx, 0, cx, 0, fy, cy, 0, 0, 1]
# Not zeros or garbage
```

**Step 2: Verify TF tree**
```bash
ros2 run tf2_tools view_frames
# Look for: correct parent-child relationships, reasonable timestamps
# Common issue: map->odom->base_link chain broken
```

**Step 3: Verify ORB feature extraction**
- Enable visualization in ORB-SLAM3 config
- You should see green dots (tracked features) in the viewport
- Too few = lower FAST threshold or increase nFeatures
- All clustered in one area = check quadtree distribution

**Step 4: Verify initialization**
- ORB-SLAM3 stereo should initialize immediately on first frame
- Check log for "Stereo Initialization" message
- If no initialization: calibration wrong, or no features detected

**Step 5: Check reprojection error**
- Good SLAM: reprojection error < 1-2 pixels
- Bad SLAM: reprojection error > 5 pixels
- Very bad: calibration is wrong (check fx, fy, cx, cy, baseline)

**Step 6: Verify DDS communication**
```bash
# In SLAM container: check if Isaac Sim topics are visible
ros2 topic list | grep stereo

# Check message rate
ros2 topic hz /front_stereo_camera/left/image_raw
# Should be ~30 Hz

# Check that timestamps are valid (not zero, not future)
ros2 topic echo /front_stereo_camera/left/image_raw --field header.stamp
```

### 24.2 Visualization Workflow

```
Layer 1: Raw sensor data
  - View left/right images in rqt_image_view
  - Check they are synchronized (same timestamp)

Layer 2: Feature extraction
  - Enable Pangolin viewer in ORB-SLAM3
  - See: keypoint dots, current frame, reference frame

Layer 3: Local map
  - RViz2: PointCloud2 on /orbslam3/map_points
  - Should see 3D point cloud of environment

Layer 4: Trajectory
  - RViz2: Path on /orbslam3/camera_pose
  - Should trace a sensible path through the warehouse

Layer 5: TF tree
  - RViz2: TF display (enable all frames)
  - map -> odom -> base_link should be connected
```

### 24.3 Calibration Verification

Wrong calibration is the #1 cause of poor SLAM performance. Verify with:

```bash
# 1. Get camera_info from Isaac Sim
ros2 topic echo /front_stereo_camera/left/camera_info --once

# 2. Compare to carter_stereo.yaml
# K[0] = fx (should match Camera1.fx in yaml)
# K[4] = fy (should match Camera1.fy in yaml)
# K[2] = cx (should match Camera1.cx in yaml)
# K[5] = cy (should match Camera1.cy in yaml)

# 3. Verify stereo baseline from right camera P matrix
# P_right[0,3] = -fx * baseline
# So: baseline = -P_right[0,3] / fx
# Should be ~0.12m for Carter Hawk

# 4. Quick sanity check: at 5m depth, disparity should be:
#    d = fx * b / Z = 960 * 0.12 / 5 = 23 pixels
#    Verify this against actual disparity map
```

### 24.4 Common Error Messages and Fixes

| Error Message | Cause | Fix |
|--------------|-------|-----|
| `System not ready to process F, waiting for more info` | Waiting for IMU/stereo init | Normal on startup; wait 2-5 seconds |
| `Track lost (id N), relocalization...` | Tracking failure | Check camera motion speed, feature count |
| `Initialize stereo failed` | Bad calibration or no features | Verify intrinsics; lower FAST threshold |
| `New map created with X KFs` | Atlas started new sub-map | Normal after tracking loss recovery |
| `Loop found with KF N` | Loop closure triggered | Normal; verify map doesn't deform |
| `Global BA finished` | Post-loop-closure optimization | Normal; check map quality after |

---

## 25. SLAM in the Context of the Full Autonomy Stack

SLAM is one layer in the full robot autonomy stack. Understanding where it fits helps you design the right interfaces.

```
+----------------------------------------------------------+
|                    ROBOT AUTONOMY STACK                   |
+----------------------------------------------------------+
|                                                          |
|  Mission Planning          "Go to warehouse Bay 3"       |
|       |                                                  |
|       v                                                  |
|  Task Planning             "Navigate route A->B->C"      |
|       |                                                  |
|       v                                                  |
|  Path Planning    (Nav2)   Compute collision-free path   |
|       |           Uses SLAM map for obstacle data        |
|       v                                                  |
|  +--SLAM--+                WHERE AM I?                   |
|  | map    |  <---          WHAT IS AROUND ME?            |
|  | pose   |                                              |
|  +--------+                                              |
|       |                                                  |
|       v                                                  |
|  Motion Control   (ROS2 controllers)  Execute trajectory |
|       |                                                  |
|       v                                                  |
|  Actuators        (wheels, joints)    Physical motion    |
|                                                          |
+----------------------------------------------------------+
|  Sensors: Camera, LiDAR, IMU, Encoders                   |
+----------------------------------------------------------+

SLAM receives:   raw sensor data (images, point clouds, IMU, encoders)
SLAM provides:   pose (map->base_link TF), map (occupancy grid or point cloud)
Nav2 uses:       SLAM pose for localization, SLAM map for path planning
```

### 25.1 SLAM Outputs Used by Nav2

```
/map            (nav_msgs/OccupancyGrid)   - 2D occupancy for path planning
/tf             map -> odom -> base_link   - robot pose for localization
/slam_pose      (geometry_msgs/PoseStamped) - current robot pose

Nav2 costmap subscribes to /map and adds inflation layers around obstacles.
Nav2 planner uses the costmap to find paths.
Nav2 controller follows the path using odometry + /tf.
```

### 25.2 Sensor Fusion Layer

In practice, SLAM is combined with additional localization:

```
              Rough global position
                    |
                    v
    SLAM initial pose -----> Localization (AMCL / NDT matching)
                                |
                                v
                         Accurate pose
                                |
                     fused with IMU + encoder
                                |
                                v
                        /tf: odom -> base_link   (high rate, smooth)
                        /tf: map -> odom         (lower rate, corrects drift)
```

**AMCL** (Adaptive Monte Carlo Localization): Given an existing map from SLAM, use particle filter to localize in real-time. This is what ROS2 Nav2 uses when the map is already built.

---

## 26. Hands-On Exercises

Work through these in order. Each builds on the previous.

### Exercise 1: Understand the Kalman Filter (30 min)

Write a Python script that implements the 1D Kalman filter from Section 16:

```python
# kalman_1d.py
import numpy as np
import matplotlib.pyplot as plt

Q = 1.0   # motion noise
R = 0.5   # sensor noise
mu = 0.0
sigma = 1.0

true_positions = [0, 1, 2, 2, 2]
commands = [1, 1, 0, 0]
true_noise_std = 0.3
sensor_noise_std = 0.7

estimates = [mu]
uncertainties = [sigma]

for u, x_true in zip(commands, true_positions[1:]):
    # Predict
    mu_bar  = mu + u
    sig_bar = sigma + Q

    # Simulate sensor (true pos + noise)
    z = x_true + np.random.normal(0, sensor_noise_std)

    # Update
    K     = sig_bar / (sig_bar + R)
    mu    = mu_bar + K * (z - mu_bar)
    sigma = (1 - K) * sig_bar

    estimates.append(mu)
    uncertainties.append(sigma)

# Plot: compare true vs estimated, show uncertainty bands
```

**Questions to answer:**
- What happens when you increase Q (more motion noise)?
- What happens when you decrease R (more accurate sensor)?
- What is the steady-state sigma (run for 100 steps)?

### Exercise 2: Visualize Feature Detection (30 min)

Use OpenCV to detect ORB features in an image and visualize them:

```python
import cv2
import numpy as np

# Load an image (or capture from webcam)
img = cv2.imread('warehouse.jpg', cv2.IMREAD_GRAYSCALE)

# Create ORB detector
orb = cv2.ORB_create(nfeatures=500, scaleFactor=1.2, nlevels=8)

# Detect keypoints and compute descriptors
keypoints, descriptors = orb.detectAndCompute(img, None)
print(f"Detected {len(keypoints)} features")

# Draw keypoints (with scale and orientation)
img_kp = cv2.drawKeypoints(img, keypoints, None,
                            flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS)

# Show the image pyramid
pyramid = [img]
for i in range(7):
    pyramid.append(cv2.resize(pyramid[-1],
                              (int(pyramid[-1].shape[1]/1.2),
                               int(pyramid[-1].shape[0]/1.2))))

# Experiment: what is the effect of scaleFactor, nlevels, nfeatures?
```

### Exercise 3: Stereo Depth Estimation (45 min)

Using two Isaac Sim stereo images:

```python
import cv2
import numpy as np

# Load stereo pair from Isaac Sim (save with: ros2 run image_view extract_images)
left  = cv2.imread('left.png',  cv2.IMREAD_GRAYSCALE)
right = cv2.imread('right.png', cv2.IMREAD_GRAYSCALE)

# Method 1: OpenCV StereoBM (block matching)
stereo = cv2.StereoBM_create(numDisparities=64, blockSize=15)
disparity = stereo.compute(left, right).astype(np.float32) / 16.0

# Convert to depth (use actual fx and baseline from camera_info)
fx       = 960.0   # pixels
baseline = 0.12    # meters
depth    = fx * baseline / (disparity + 1e-6)
depth[disparity < 1] = 0  # Invalid pixels

print(f"Depth range: {depth[depth>0].min():.2f}m to {depth.max():.2f}m")

# Visualize disparity map
cv2.imshow('Disparity', disparity / disparity.max())
cv2.imshow('Depth (clipped at 15m)', np.clip(depth, 0, 15) / 15.0)
cv2.waitKey(0)

# Questions:
# - Where is the depth most reliable?
# - What is the depth at the center of the image?
# - At what distance does disparity become < 1 pixel?
```

### Exercise 4: Run ORB-SLAM3 on a Dataset (1 hour)

Download the EuRoC Machine Hall 01 dataset (the benchmark ORB-SLAM3 was evaluated on):

```bash
# Download MH_01_easy sequence (1.2 GB)
wget http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/machine_hall/MH_01_easy/MH_01_easy.zip
unzip MH_01_easy.zip

# Run ORB-SLAM3 stereo on the dataset (from the SLAM container)
cd /opt/ORB_SLAM3
./Examples/Stereo/stereo_euroc \
    Vocabulary/ORBvoc.txt \
    Examples/Stereo/EuRoC.yaml \
    /data/MH_01_easy/mav0 \
    Examples/Stereo/EuRoC_TimeStamps/MH01.txt \
    dataset-MH01_stereo

# The output will be:
#   dataset-MH01_stereo_CameraTrajectory.txt  (estimated trajectory)
# Compare with ground truth using EVO:
pip install evo
evo_ape euroc dataset-MH01_stereo_CameraTrajectory.txt \
             /data/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv \
             --align --plot
```

**Expected RMSE on MH_01**: approximately 0.035m (3.5 cm). If you get much worse, check your calibration yaml.

### Exercise 5: Debug a Broken SLAM Configuration (30 min)

Intentionally break the SLAM config and observe the effects:

```yaml
# Experiment 1: Wrong focal length (50% of correct value)
Camera1.fx: 480.0   # should be 960.0
# Effect: scale wrong, map shrinks/grows

# Experiment 2: Wrong baseline (2x correct)
Stereo.T_c1_c2 data: [1.0, 0, 0, 0.24, ...]  # should be 0.12
# Effect: all depth estimates halved

# Experiment 3: Too few features
ORBextractor.nFeatures: 100   # should be ~1500
# Effect: tracking loss in textured scenes

# Experiment 4: Wrong image size
Camera.width: 960    # should be 1920
Camera.height: 600   # should be 1200
# Effect: projection errors, immediate tracking failure
```

For each experiment:
1. Make the change in carter_stereo.yaml
2. Run SLAM on the same sequence
3. Measure the ATE error and observe visual difference
4. Restore the correct value

---

## 27. Glossary

| Term | Definition |
|------|-----------|
| **ATE** | Absolute Trajectory Error -- global accuracy metric comparing estimated vs ground-truth trajectory |
| **Atlas** | ORB-SLAM3's multi-map manager that stores and merges multiple sub-maps |
| **BA** | Bundle Adjustment -- joint optimization of camera poses and 3D point positions |
| **BoW** | Bag of Words -- visual vocabulary representation of an image for place recognition |
| **Covisibility graph** | Graph connecting keyframes that share observed map points |
| **DBoW2** | Dictionary Bag of Words version 2 -- library used by ORB-SLAM3 for loop detection |
| **Dead reckoning** | Estimating position using only motion commands (no correction), accumulates drift |
| **Disparity** | Horizontal pixel offset of the same point in left vs right stereo image |
| **EKF** | Extended Kalman Filter -- Kalman filter linearized around current estimate |
| **Epipolar constraint** | A 3D point seen from two cameras must lie on conjugate epipolar lines |
| **Essential matrix** | 3x3 matrix encoding rotation+translation between two calibrated cameras |
| **Factor graph** | Graph where variables (poses) and factors (constraints/measurements) are separate nodes |
| **FAST** | Features from Accelerated Segment Test -- fast corner detector |
| **Fundamental matrix** | 3x3 matrix encoding epipolar geometry for uncalibrated cameras |
| **g2o** | General Graph Optimization -- library for nonlinear least squares on graphs |
| **IMU** | Inertial Measurement Unit -- measures acceleration and angular velocity |
| **Jacobian** | Matrix of partial derivatives -- linearizes nonlinear functions for EKF/optimization |
| **Keyframe** | Selected image frames retained as the backbone of the SLAM map |
| **Lie group** | Mathematical group with smooth manifold structure (SO(3) for rotations, SE(3) for poses) |
| **Loop closure** | Detection that robot has returned to a previously visited location; corrects drift |
| **MAP** | Maximum A Posteriori -- find the most likely state given measurements |
| **Map point** | 3D point in the world observed by multiple keyframes |
| **ORB** | Oriented FAST and Rotated BRIEF -- fast, rotation-invariant feature detector + descriptor |
| **Pangolin** | C++ visualization library used by ORB-SLAM3 to display the map and trajectory |
| **PnP** | Perspective-n-Point -- estimate camera pose from n 2D-3D correspondences |
| **Pose** | Combined position (x,y,z) + orientation (roll,pitch,yaw or quaternion) |
| **Pose graph** | Graph of robot poses connected by relative pose measurements (odometry, loop closures) |
| **RANSAC** | Random Sample Consensus -- robust estimation rejecting outliers |
| **Relocalization** | Re-finding the robot's position after tracking loss using place recognition |
| **Reprojection error** | Distance between observed 2D feature and projected 3D map point |
| **RPE** | Relative Pose Error -- local accuracy metric for odometry |
| **SE(3)** | Special Euclidean group in 3D -- the Lie group of rigid body poses |
| **Sim3** | Similarity transform (rotation + translation + scale) -- used in monocular loop closure |
| **SO(3)** | Special Orthogonal group in 3D -- the Lie group of 3D rotations |
| **Sophus** | C++ library for Lie group math (SE(3), SO(3)) used by ORB-SLAM3 |
| **TSDF** | Truncated Signed Distance Function -- volumetric representation of surfaces |
| **VI-SLAM** | Visual-Inertial SLAM -- fuses camera + IMU measurements |
