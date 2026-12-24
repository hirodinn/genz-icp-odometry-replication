// IEEE-style report (Typst) — Combination 9

#set page(
  paper: "a4",
  margin: (top: 17mm, bottom: 17mm, left: 15mm, right: 15mm),
  numbering: "1",
  number-align: center + bottom,
  columns: 2,
)
#set text(font: ("Liberation Serif", "DejaVu Serif"), size: 9.0pt, lang: "en")
#set par(justify: true, leading: 0.55em, first-line-indent: 0em)
#set heading(numbering: "1.")

#show heading.where(level: 1): it => block(
  above: 1.0em,
  below: 0.45em,
  text(size: 10.4pt, weight: "bold", smallcaps(it))
)
#show heading.where(level: 2): it => block(
  above: 0.72em,
  below: 0.32em,
  text(size: 9.3pt, weight: "bold", style: "italic", it)
)
#show figure.caption: set text(size: 7.9pt)
#set table(stroke: 0.45pt + rgb("#888888"), inset: (x: 3.8pt, y: 3.2pt))

// Title block + Abstract spanning both columns at top of page 1 (IEEE style)
#place(top + center, scope: "parent", float: true, clearance: 1.1em)[
  #align(center)[
    #text(size: 15.2pt, weight: "bold")[Odometry from Papers to Real Data:\ Replicating GenZ-ICP on Hilti'22 `exp07_long_corridor` and Comparing with FAST-LIVO2]
    #v(0.5em)
    #text(size: 9.8pt, weight: "bold")[Hire Bikila] #h(0.8em) | #h(0.8em) Student ID: `UGR/8021/16` #h(0.8em) | #h(0.8em) December 24, 2026
    #v(0.22em)
    #text(size: 8.7pt, style: "italic")[
      Combination 9 #h(0.5em) — #h(0.5em)
      P1: GenZ-ICP (Lee et al., IEEE RA-L, accepted Nov. 2024) #h(0.5em) | #h(0.5em)
      P2: FAST-LIVO2 (Zheng et al., arXiv:2408.14035v2, 2024)
    ]
  ]
  #line(length: 100%, stroke: 0.8pt + rgb("#333333"))
  #v(0.35em)
  #block(inset: (x: 5mm, y: 2pt))[
    #text(weight: "bold", size: 8.8pt)[Abstract—]
    #text(size: 8.6pt)[
      This report replicates GenZ-ICP (P1), a degeneracy-robust LiDAR odometry system, on the Hilti SLAM Challenge 2022 `exp07_long_corridor` sequence using ROS 2 Jazzy and compares its methodology and reported performance against FAST-LIVO2 (P2), a tightly coupled LiDAR-inertial-visual odometry framework. Across all 1,322 Hesai PandarXT-32 scans (127.48 m path), our `measurement_tip`-corrected baseline achieves an SE(3)-aligned translation ATE RMSE of 0.0464 m (max 0.0609 m), a sparse consecutive-pair RPE RMSE of 0.0597 m across five intervals (18–37 s), and a local Hilti-threshold score of 31.67 (versus 33.33 officially reported in P1 Table IV, p. 6). Real-time execution averages 21.69 ms per matched scan (p95 53.76 ms, 96.6 MB peak RSS) on AC power without RViz. A seven-point `voxel_size` sensitivity study (0.10–1.00 m) reveals a sharp accuracy sweet spot at 0.20–0.30 m, with CPU-bound frame drops at 0.10 m and corridor slip above 0.50 m.
    ]
  ]
  #v(0.2em)
  #line(length: 100%, stroke: 0.45pt + rgb("#bbbbbb"))
]

= Introduction

Accurate ego-motion estimation (odometry) in GPS-denied indoor and subterranean environments is a foundational capability for mobile robots, handheld mapping rigs, and autonomous aerial vehicles. Long corridors, tunnels, and featureless walls pose a particularly severe failure mode known as *geometric degeneracy*, where point clouds constrain motion laterally and vertically but provide little information along the corridor axis.

This assignment (Combination 9) studies two contrasting recent approaches to odometry in challenging environments:
- *P1: GenZ-ICP* @lee2024genzicp, a pure LiDAR odometry method built on KISS-ICP @vizzo2023kissicp that adaptively blends point-to-plane and point-to-point residuals based on local planarity to maintain numerical conditioning inside corridors.
- *P2: FAST-LIVO2* @zheng2024fastlivo2, a tightly coupled LiDAR-inertial-visual odometry (LIVO) framework that fuses raw LiDAR points, IMU measurements, and sparse-direct image patches within a single sequential Error-State Iterated Kalman Filter (ESIKF).

The scope of this work is to replicate P1 from its exact official ROS 2 repository (`cocel-postech/genz-icp`), evaluate it quantitatively on the only sequence reported by both papers—Hilti'22 `exp07_long_corridor`—test concrete hypotheses explaining discrepancies with the published score, document all technical issues encountered, and perform a bonus parameter sensitivity study on `voxel_size`. P2's repository (`FASTLIVO2_ROS2`) is treated strictly as a reference and is not built.

= Background

== Visual Odometry

Visual odometry (VO) estimates camera motion from sequences of RGB or grayscale images by tracking photometric or geometric consistency across frames. A standard pipeline comprises five stages: (1) *image acquisition and rectification* using calibrated intrinsics and distortion parameters; (2) *feature extraction and matching* (indirect methods such as ORB-SLAM @murartal2017orbslam2) or *intensity gradient selection* (direct methods such as DSO @engel2018dso); (3) *relative pose estimation* via epipolar geometry (essential/fundamental matrix or PnP) or nonlinear photometric error minimization (Gauss-Newton / Levenberg-Marquardt); (4) *local triangulation and sliding-window bundle adjustment* to maintain short-term 3D map consistency; and (5) *pose propagation* by concatenating frame-to-frame or frame-to-keyframe transforms.

*Drift sources:* Because monocular VO cannot directly observe metric scale, scale drift accumulates whenever depth uncertainty grows or baselines shrink. Even in stereo VO, pixel quantization, imperfect calibration, rolling-shutter distortion, and small errors in relative rotation compound super-linearly into global position drift over long trajectories. Direct methods additionally suffer from brightness/exposure variations violating the constant-brightness assumption.

*Role of the IMU:* Integrating an IMU (forming visual-inertial odometry, VIO) provides high-rate angular velocity and linear acceleration measurements (typically 100–400 Hz) between camera frames (10–30 Hz). Pre-integrated inertial factors supply a strong short-term motion prior, resolve metric scale and gravity direction (roll and pitch observability), and bridge brief visual outages during rapid rotations or occlusion.

*Failure case and cause:* *Featureless, dark, or severely motion-blurred scenes* (e.g., walking into a black screen, unlit tunnel, or rapid camera panning). When image gradients vanish or blur smears corners across pixels, indirect matchers produce too few inliers for PnP and direct photometric Jacobians become ill-conditioned, causing sudden scale collapse, pose jumps, or total tracking loss.

== LiDAR Odometry

LiDAR odometry (LO) estimates 3D sensor motion by registering successive 3D range scans against a previous scan or a rolling local map. A standard pipeline consists of: (1) *range/noise preprocessing* (minimum and maximum range cropping, invalid-point removal) and optional *motion deskewing* to undo distortion incurred during a spinning scan; (2) *spatial downsampling* (e.g., voxel grid filtering) to achieve real-time throughput; (3) *motion prediction* from a constant-velocity model (pure LO) or IMU propagation (LIO); (4) *data association* via nearest-neighbor search (k-d tree or voxel hash map) to build correspondences with point-to-point, point-to-plane, or distribution-to-distribution (G-ICP) residuals; (5) *robust iterative optimization* (ICP with outlier rejection / M-estimator kernel); and (6) *local map update* inserting registered points into a sliding map.

*Drift sources:* Because LO integrates sequential scan-to-map transforms without global loop closure, small registration biases accumulate with distance traveled. Finite angular resolution, sparse distant returns, inaccurate surface normals on vegetation or edges, dynamic objects, and uncompensated intra-scan motion during fast turns all bias individual scan registrations and induce slow rotational and translational drift.

*Role of the IMU:* Fusing an IMU (LiDAR-inertial odometry, LIO, such as FAST-LIO2 @xu2022fastlio2) enables accurate intra-scan point deskewing, anchors roll and pitch to gravity, and provides a reliable initial guess for ICP during aggressive rotations or accelerations where a constant-velocity model fails.

*Failure case and cause:* *Self-similar, geometrically degenerate corridors or tunnels* aligned with the motion axis. In a long straight corridor, nearly all wall, floor, and ceiling surface normals point orthogonally to the forward axis. Point-to-plane ICP's normal equation Hessian ($J^T J$) develops a near-zero eigenvalue along the corridor axis, causing its condition number ($lambda_"max" / lambda_"min"$) to spike. Without complementary constraints or inertial priors, optimization can "slip" along the corridor wall, severely underestimating or overestimating forward travel.

= The Two Papers

== P1: GenZ-ICP @lee2024genzicp

#block(fill: rgb("#f6f8fa"), inset: 6pt, radius: 2pt, stroke: 0.4pt + rgb("#d0d7de"), width: 100%)[
  *Full title:* _GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting_ \
  *Authors:* Daehan Lee, Hyungtae Lim, and Soohee Han (IEEE RA-L preprint, accepted Nov. 2024; arXiv:2411.06766v1). \
  *Problem:* Single-metric LiDAR odometry degrades across diverse scenes: point-to-point lacks planar accuracy in structured spaces, while point-to-plane fails on noisy normals and becomes ill-conditioned in degenerate long corridors (p. 1–2). \
  *Method (5 steps, Sec. III, Fig. 2, p. 3–4):*
  1. Transform the current scan into the local map frame using constant-velocity prediction (optional deskewing).
  2. Perform adaptive voxelization (LOCUS 2.0 style) targeting `desired_num_voxelized_points` and find scan-to-map correspondences in a voxel hash map.
  3. Classify each correspondence as *planar* or *non-planar* using local neighborhood covariance and `planarity_threshold` ($tau_"planar"$) plus minimum neighbor count ($tau_"num"$).
  4. Assign point-to-plane residuals ($e_"pl"$) to planar pairs and point-to-point residuals ($e_"po"$) to non-planar pairs, minimizing $alpha sum e_"pl"^2 + (1 - alpha) sum e_"po"^2$ (Eq. 2, p. 3).
  5. Compute the adaptive weight $alpha = N_"pl" / (N_"pl" + N_"po")$ (Eq. 14, p. 4) to stabilize the Hessian condition number, solve the incremental SE(3) update iteratively, and update the local map. \
  *Sensors and datasets:* Pure 3D LiDAR (no IMU or camera). Evaluated on Newer College (`short`/`long`), MulRan (`KAIST`, `DCC`, `Riverside`, `Sejong`), KITTI Odometry (`Seq. 00–10`), HILTI-Oxford / Hilti'22 (`Exp07 Long Corridor`), Ground-Challenge (`Corridor1`, `Corridor2`), and SubT-MRS (`Long Corridor`) (Sec. IV-A, p. 5). \
  *Metrics:* Relative translational error (%) on Newer College, MulRan, and KITTI; official Hilti SLAM Challenge score (0–100) on `Exp07`; `evo` APE and RPE translation [m] on Ground-Challenge and SubT-MRS (Tables I–VI, p. 5–6). \
  *Main result:* On Hilti'22 `Exp07`, GenZ-ICP achieves the highest score of *33.33* (`<1cm: 1, <3cm: 1, <6cm: 1, <10cm: 1, >=10cm: 2`) versus KISS-ICP (0.00), CT-ICP (5.00), DLO (13.33), Zhang et al. (23.33), and X-ICP (0.00) (*Table IV, p. 6*). On SubT-MRS `Long Corridor`, APE RMSE is *1.99 m* vs. 8.72 m for KISS-ICP (*Table VI, p. 6*). \
  *Author-stated limitation:* Pure LiDAR odometry without inertial fusion; Section V (*p. 8*) notes future work will integrate GenZ-ICP into a LiDAR-inertial framework to improve robustness against aggressive motion.
]

== P2: FAST-LIVO2 @zheng2024fastlivo2

#block(fill: rgb("#f6f8fa"), inset: 6pt, radius: 2pt, stroke: 0.4pt + rgb("#d0d7de"), width: 100%)[
  *Full title:* _FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry_ \
  *Authors:* Chunran Zheng, Wei Xu, Zuhao Zou, et al., Fu Zhang (arXiv:2408.14035v2, 28 Aug. 2024; IEEE T-RO 2024). \
  *Problem:* Existing LIVO systems run separate heavy LIO and VIO feature-extraction subsystems and struggle to remain fast and accurate under concurrent LiDAR and/or visual degeneration (p. 1–2). \
  *Method (5 steps, Sec. III–VII, p. 3–11):*
  1. Fuse raw LiDAR points, IMU measurements, and grayscale/RGB images in a single unified Error-State Iterated Kalman Filter (ESIKF) using sequential LiDAR then visual updates.
  2. Maintain a single unified voxel map storing both LiDAR geometric planes and visual map points attached with previously observed $8 times 8$ reference image patches (no visual feature extraction or triangulation).
  3. Propagate state with IMU measurements and perform the LiDAR point-to-plane ESIKF update while updating the unified voxel map.
  4. Identify visible visual map points using the current LiDAR depth map (plus on-demand voxel raycasting when LiDAR points are absent) and reject occluded or oblique-angle ($>80 degree$) points.
  5. Perform sparse-direct image alignment via an inverse compositional formulation with plane priors, dynamic reference patch updates, and real-time inverse exposure time ($tau_k$) estimation. \
  *Sensors and datasets:* 3D LiDAR + monocular camera + IMU. Evaluated on NTU-VIRAL (`eee 01–03`, `nya 01–03`, `sbs 01–03`), Hilti'22 (8 sequences incl. `Long Corridor`), Hilti'23 (8 sequences), MARS-LVIG, and the FAST-LIVO2 private dataset (Sec. VIII, p. 11–12; Table II, p. 13). \
  *Metrics:* Absolute translational error (ATE RMSE, meters), evaluated via the Hilti official server for Hilti'22/'23 (Sec. VIII, p. 12), and average per-frame processing time [ms] (Table III, p. 17). \
  *Main result:* Average ATE RMSE across all 25 NTU-VIRAL and Hilti sequences is *0.045 m* default (*0.044 m* with normal refinement) vs. 0.137 m for FAST-LIVO and 0.151 m for FAST-LIO2 (*Table II, p. 13*). On Hilti'22 `Long Corridor`, default `Ours` achieves *0.067 m* (*0.059 m* w/ normal). Average runtime is *30.03 ms* (17.13 ms LiDAR / 12.90 ms image) on Intel i7-10700K, and *41.42 ms* (26.21 / 15.21 ms) on Hilti'22 `Long Corridor` (*Table III, p. 17*; Sec. IX-E, p. 15). \
  *Author-stated limitation:* Pure odometry without global loop closure or sliding-window optimization; Section XI (*p. 19*) notes it may accumulate drift over long distances.
]

= Experimental Setup

== Hardware, Software, and Code Version

All local experiments were executed on a single laptop (AC power plugged in for clean timing runs, `AC=1`; battery `Full`):
- *CPU:* AMD Ryzen 5 PRO 7530U with Radeon Graphics (6 cores, 12 threads, 411–4548 MHz).
- *GPU:* AMD/ATI Barcelo integrated Radeon Graphics (512 MiB VRAM; no NVIDIA GPU).
- *RAM / Disk:* 14 GiB RAM (9.8 GiB free at clean timing start; 4.0 GiB swap); 164 GiB free NVMe disk.
- *OS / ROS 2:* Ubuntu 24.04.5 LTS (kernel `7.0.0-44-generic` x86_64); ROS 2 *Jazzy* with `colcon`, `rviz2`, `rosbag2_storage_sqlite3`.
- *Display / Recording:* Wayland (`ubuntu:GNOME`, `XDG_SESSION_TYPE=wayland`); headless recording via `Xvfb` (`1920x1080x24`), `openbox`, `xterm`, and `ffmpeg` (`x11grab`, H.264 `yuv420p`).
- *Python tooling (`.venv` via `uv`):* `evo==1.38.3`, `rosbags==0.11.11`, `typst==0.15.2`, `psutil==7.2.2`, `numpy`, `scipy`, `matplotlib`, `pyyaml`.
- *P1 code version:* `cocel-postech/genz-icp` @genzicp_repo, commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d` (`2026-12-10T17:15:41+09:00`), built with `colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install` in `38.2 s`.

== Dataset, Sequence, and Bag Verification

The only sequence reported in both P1 and P2 is *Hilti'22 `exp07_long_corridor`* (handheld Phasma rig walking down a long indoor corridor and ascending stairs/ramp at the end). The original ROS 1 bag (`11,496,012,760` bytes, verified via `stat`), ground-truth file (`exp07_long_corridor.txt`, 388 bytes), and Phasma25 calibration (`lidar_calibration.yaml`) were downloaded from Hugging Face @hilti2022_hf and kept outside git.

Converting with `rosbags-convert` produced a `3.6 GiB` ROS 2 sqlite3 bag (`exp07_long_corridor_ros2`). Inspection confirmed:
- *LiDAR topic:* `/hesai/pandar`, `sensor_msgs/msg/PointCloud2`, *1,322 scans*, mean rate *10.001 Hz* (inter-frame `dt`: min `97.28 ms`, median `100.00 ms`, max `101.57 ms`, 0 non-monotonic timestamps).
- *Header & fields:* `frame_id = 'PandarXT-32'`, span `1646404202.038627` → `1646404334.122805 s` (`132.084 s`). First scan has `60,179` points (`point_step=48`, `is_dense=True`) with fields `x` (`FLOAT32`, 0), `y` (4), `z` (8), `intensity` (16), `timestamp` (`FLOAT64`, 24), and `ring` (`UINT16`, 32).
- *QoS:* Bag records `offered_qos_profiles=[]`; default `ros2 bag play` offers `RELIABLE`/`VOLATILE`, matching `OdometryServer`'s `KeepLast(1)` + `RELIABLE` subscriber (`ros/ros2/OdometryServer.cpp`). Only `--topics /hesai/pandar` is played.

== Calibration, Ground-Truth Frame, and Parameters

*Ground-truth format:* `exp07_long_corridor.txt` contains *only 6 sparse position-only control points* spanning `1646404203.897` → `1646404332.677 s` (18–37 s apart). Its header misleadingly reads `# timestamp_s id x y z`, whereas each data row has 8 columns (`t x y z 0 0 0 1`, no `id` column). Only `(t, x, y, z)` are used.

*Primary evaluation frame:* Per the Hilti-Oxford dataset paper @zhang2023hilti (Sec. V-B), sparse 3-DoF control points were recorded by physically placing the rig's metal `measurement_tip` onto surveyed floor crosshairs, and `exp07_long_corridor.txt` omits the `_imu` suffix carried by IMU-frame files (e.g., `exp14_basement_2_imu.txt`). Note that the Hilti'22 GitHub README and website state that ground truth is expressed in the IMU frame `I`; we treat the sparse `exp07` control points as `measurement_tip` following Sec. V-B and report `imu` and raw `PandarXT-32` frames only as a secondary sensitivity table (frame choice was fixed from documentation, not selected by best score).

*Extrinsic verification:* From `lidar_calibration.yaml` (quaternion order `x, y, z, w`), `T_imu_lidar` has `t = [-0.001, -0.00855, 0.055]` m, `q = [0.7071068, -0.7071068, 0, 0]`, and `T_imu_tip` has `t = [0.059, -0.00855, 0.1964]` m, `q = [0, 0, 0, 1]`. Computing `T_lidar_tip = inv(T_imu_lidar) @ T_imu_tip` yields:
$ bold(t)_"tip"^"lidar" = [0.0, -0.060, -0.1414]^top "m" quad (||bold(t)|| = 0.1536 "m"). $
With `base_frame` empty, `OdometryServer.cpp` outputs `PandarXT-32` poses directly. Every pose is therefore transformed *before* alignment via $bold(p)_"tip" = bold(R)_"world"^"lidar" bold(t)_"tip"^"lidar" + bold(t)_"world"^"lidar"$. For the secondary IMU-frame table, $bold(t)_"imu"^"lidar" = [-0.00855, -0.001, 0.055]^top$ m (`0.0557 m` lever arm).

#figure(
  text(size: 7.2pt)[#table(
    columns: (1.72fr, 0.72fr, 0.78fr, 0.90fr),
    align: (left, right, right, right),
    [*Parameter*], [*C++*], [*Launch*], [*Used (`exp07`)*],
    [`deskew`], [false], [false], [false],
    [`max_range` [m]], [100.0], [100.0], [*120.0*],
    [`min_range` [m]], [0.5], [0.3], [*0.5*],
    [`voxel_size` [m]], [0.25], [0.3], [*0.2*],
    [`map_cleanup_rad.` [m]], [400.0], [100.0], [100.0 (inh.)],
    [`desired_num_vox.`], [2000], [2000], [2000],
    [`planarity_thresh.`], [0.1], [0.2], [*0.2*],
    [`max_pts_per_voxel`], [1], [1], [1],
    [`max_num_iter.`], [150], [100], [*100*],
  )],
  caption: [Parameters in `config/exp07_baseline.yaml` (verbatim from `genz-icp/ros/config/exp07.yaml`) vs. `GenZConfig` C++ defaults (`GenZICP.hpp`) and `odometry.launch.py` defaults. Note `OdometryServer` alone defaults `voxel_size` to `max_range/100 = 1.0 m`. Abbreviated names map to `map_cleanup_radius`, `desired_num_voxelized_points`, `planarity_threshold`, `max_points_per_voxel`, and `max_num_iterations`.]
)

== Procedure and Problems Encountered

The end-to-end script `scripts/run_exp07.sh` launches the compiled C++ `odometry_node` directly, records `/genz/odometry` in TUM format alongside `psutil` CPU/RAM and pub-to-sub latency (`scripts/record_odom_and_stats.py`), plays `/hesai/pandar` at `1.0x`, and runs `scripts/evaluate_exp07.py` using `evo` @grupp2017evo (`evo_ape tum -a -r trans_part --t_max_diff 0.2`, sparse 5-pair consecutive RPE, and local Hilti-threshold scoring). Key issues logged in `docs/problems.md`:
1. *Google Drive link 404 (P-01):* Attached Drive link returned 404; located both exact PDFs locally in `~/Downloads/` and confirmed P2 with the user.
2. *Blocked/degraded alternative P1 links (P-02):* SharePoint links for SubT-MRS and KITTI `00` returned HTTP 403; Ground-Challenge OneDrive links had outages and disputed GT (Issue #9). Selected Hilti'22 `exp07_long_corridor`.
3. *Space in initial folder name (P-03):* Renamed `Robotics Assignment` → `robotics_assignment` to prevent ROS 2 / CMake path failures.
4. *GNOME Wayland recording (P-04):* `wf-recorder` lacks GNOME support and `x11grab` misses native Wayland windows; installed `xvfb`, `xterm`, and `openbox` (with user approval) for reproducible headless recording via `ffmpeg`.
5. *ROS 2 Jazzy CLI empty string error (P-05):* Passing `-p base_frame:=""` aborted `odometry_node` (`RCLInvalidROSArgsError`). Fixed by omitting it (keeping C++ default `""`) and launching the C++ binary directly instead of `ros2 run` so `psutil` tracks the real node process and `SIGINT` terminates cleanly.
6. *Python `PointCloud2` callback drop (monitoring):* Single-threaded `rclpy` dropped ~47% of incoming 2.9 MB lidar callbacks during latency matching (`690/1322` matched on `baseline_v2`); odometry poses (`1,322/1,322`) and `psutil` CPU/RAM were unaffected. True dropped scans are always computed as `1322 - odom_poses`.

= Results

== RViz Visualization

#figure(
  image("../results/rviz_screenshot.png", width: 98%),
  caption: [Headless Xvfb + `ffmpeg` capture (`1920x1080`) showing the live `xterm` launch terminal (left) and RViz2 (right) at the end of `exp07_long_corridor`: local map (gray), planar points (blue), non-planar points (pink), estimated path (cyan), and the 6 aligned ground-truth control points (orange spheres).]
)

== Accuracy: ATE, Sparse RPE, and Local Hilti Score

Table 2 summarizes the primary `measurement_tip` evaluation of our baseline run (`baseline_v2`, identical to `baseline` within `1.0e-9 m` across all 1,322 poses). Across all 1,321 registered transitions, the adaptive weight averaged $alpha = 0.889$ (min `0.544`, max `0.978`), with mean `1,763.4` planar and `220.6` non-planar correspondences per scan.

#figure(
  text(size: 7.4pt)[#table(
    columns: (1.55fr, 1.05fr, 1.45fr),
    align: (left, right, left),
    [*Metric (tip frame)*], [*Value*], [*Notes*],
    [Processed scans], [1,322 / 1,322], [0 dropped; path 127.48 m],
    [ATE RMSE (SE(3))], [*0.0464 m*], [Mean 0.0446, max 0.0609 m],
    [Per-point ATE (P0–P5)], [6.09, 4.09, 5.22, 5.07, 1.91, 4.36 cm], [6 sparse position-only pts],
    [Sparse RPE RMSE], [0.0597 m], [5 pairs; mean 0.0537, max 0.0970 m],
    [Local Hilti score], [*31.67*], [Bins: 0,1,4,1,0 (local, NOT official)],
    [P1 Table IV (p. 6)], [*33.33*], [Bins: 1,1,1,1,2 (Hilti server)],
    [P2 Table II (p. 13)], [0.067 m], [0.059 m w/ normal (server\*)]
  )],
  caption: [Baseline GenZ-ICP results on Hilti'22 `exp07_long_corridor`. Sparse RPE covers 5 consecutive prism intervals (`18–37 s`, `14–32 m`) and is *not* comparable to dense fixed-delta RPE. \*P2 Table II values were scored on the official Hilti server and are *not* directly comparable to local numbers.]
)

#figure(
  text(size: 7.2pt)[#table(
    columns: (1.65fr, 0.78fr, 0.85fr, 0.82fr, 0.62fr, 0.92fr),
    align: (left, right, right, right, right, center),
    [*Frame*], [*Lever*], [*RMSE*], [*Max*], [*Score*], [*Bins*],
    [`tip` (Primary)], [15.36 cm], [*0.0464 m*], [0.0609 m], [*31.67*], [0,1,4,1,0],
    [`imu` (secondary)], [5.57 cm], [0.0660 m], [0.0973 m], [20.00], [0,0,3,3,0],
    [Raw `PandarXT-32`], [0.00 cm], [0.0670 m], [0.1007 m], [18.33], [0,0,3,2,1],
  )],
  caption: [Secondary frame sensitivity table (Hilti scoring per arXiv:2208.09825 Sec. V-D: `100*sum/(10*N)`, bins `<1/<3/<6/<10/>=10 cm`). Frame choice was fixed from Sec. V-B, not selected by best score.]
)

#figure(
  image("../results/baseline/trajectory_xy_xz.png", width: 99%),
  caption: [SE(3)-aligned estimated trajectory vs. the 6 ground-truth control points (`P0–P5`). The side-view XZ plot clearly reveals all 6 vertical dips where the operator placed Phasma's metal tip onto floor crosshairs (`P0–P3` flat at `Z≈98.76 m`, then ascending to `P4≈99.20 m` and `P5≈99.81 m`).]
)

#figure(
  image("../results/baseline/error_plots.png", width: 99%),
  caption: [Per-point ATE translation errors against Hilti threshold lines (left) and sparse consecutive-pair translation RPE across the 5 intervals (right; NOT fixed-delta).]
)

== Runtime, CPU, and Memory Footprint

On the clean AC-powered rerun (`results/sensitivity_timing_clean/voxel_0p2`, loadavg `2.16 → 1.20`, no RViz), `odometry_node` maintained real-time 10 Hz operation with zero drops (`132.08 s` wall duration): mean pub-to-sub latency *`21.69 ms`* (median `14.62 ms` in `baseline_v2`, p95 *`53.76 ms`*, max `99.72 ms`), CPU mean *`196.7%`* of one core (`~16.4%` of 12 threads; peak `619.5%`), and RSS RAM mean *`79.8 MB`* (peak *`96.6 MB`*).

#figure(
  image("../results/baseline/runtime_cpu_ram.png", width: 98%),
  caption: [Per-scan latency, CPU utilization (single-core equivalent across 12 threads), and RSS memory over the `exp07_long_corridor` playback (`baseline`).]
)

= Discussion

== Comparison with P1 and Hypothesis Tests

Our local baseline score of *31.67* (`0, 1, 4, 1, 0`) closely matches P1's officially reported *33.33* (`1, 1, 1, 1, 2`) in Table IV (p. 6), differing by only 1.66 points out of 100—yet the *bin distributions* differ notably (our run has zero points `<1 cm` and zero `>=10 cm`, while P1 has one `<1 cm` and two `>=10 cm`). Three concrete hypotheses were tested experimentally:

1. *Timestamp association offset:* Nearest-neighbor matching had offsets up to `±45.86 ms`. Replacing it with linear position interpolation changed ATE RMSE only from `4.64 cm` to `4.74 cm` and left the score unchanged at `31.67`, because the operator held the rig nearly stationary (`0.011–0.064 m/s`) at `P0–P5`. *Ruled out.*
2. *Scan deskewing (`deskew: true`):* Enabling deskewing *worsened* ATE RMSE from `0.0464 m` to `0.0524 m` (`+12.9%`), *worsened* sparse RPE RMSE from `0.0597 m` to `0.0674 m`, and added `5.20 m` of path jitter (`132.68 m` vs. `127.48 m`). Paradoxically, the discrete Hilti score *rose* from `31.67` to *`36.67`* (`1, 1, 1, 3, 0`) because one point crossed just below 1 cm while three drifted into 6–10 cm. This confirms that discrete 6-point threshold binning is highly sensitive to tiny perturbations and cannot by itself rank continuous accuracy.
3. *Local map retention (`map_cleanup_radius: 400.0` vs. `100.0 m`):* Produced an identical trajectory (`max |diff| = 1.0e-9 m`, RMSE `0.0464 m`, score `31.67`), since the straight-line corridor span (`102.6 m`) never caused revisited voxels to be evicted. *Ruled out.*

Additional unmodeled factors explaining the remaining bin-shape difference against the official server include (a) exact GenZ-ICP commit version differences (we replicated `ba0e648`, dated Dec. 2026, post-publication), (b) Hilti's undisclosed server-side alignment/timestamp matching protocol, and (c) ROS 1 vs. ROS 2 bag playback behavior.

== Comparison Between GenZ-ICP (P1) and FAST-LIVO2 (P2)

#figure(
  table(
    columns: (auto, auto, auto),
    align: (left, left, left),
    [*Dimension*], [*P1: GenZ-ICP* @lee2024genzicp], [*P2: FAST-LIVO2* @zheng2024fastlivo2],
    [Sensors], [3D LiDAR only], [3D LiDAR + camera + IMU],
    [Core method], [Adaptive pt-to-plane / pt-to-pt ICP], [Sequential ESIKF, unified voxel map, sparse-direct visual patches],
    [Shared dataset], [Hilti'22 `exp07_long_corridor`], [Hilti'22 `Long Corridor`],
    [Reported error], [Score `33.33` (Table IV, p. 6; local: `31.67`, RMSE `0.0464 m`)], [ATE RMSE `0.067 m` default / `0.059 m` w/ normal (Table II, p. 13; server\*)],
    [Runtime], [Local: `21.69 ms` mean (p95 `53.76 ms`), no runtime table in P1], [`41.42 ms` (`26.21` LiDAR / `15.21` img); ARM `94.33 ms` (Table III, p. 17)],
    [Hardware], [Local: Ryzen 5 PRO 7530U, 14 GiB RAM (P1 HW not stated)], [Intel i7-10700K, 32 GB RAM (Sec. IX-E, p. 15); ARM tested],
    [Failure cases], [Aggressive motion without IMU; bad `voxel_size` / frame drops], [Dim/blurred images (slight drop vs. FAST-LIO2); long-term drift w/o loop closure]
  ),
  caption: [Comparison of P1 and P2 on Hilti'22 `exp07_long_corridor` / `Long Corridor`. \*Server-scored values cannot be directly compared to local `evo_ape` numbers.]
)

On Hilti'22 `exp07_long_corridor`—and more broadly on multi-sensor degenerate scenes—FAST-LIVO2 holds a clear structural advantage in robustness over pure-LiDAR GenZ-ICP because it fuses three complementary modalities. In long featureless corridors or stairwells (e.g., Hilti'22 `Construction Stairs`, where FAST-LIVO2 reports `0.016 m` RMSE in Table II, p. 13), the IMU propagates pose accurately through rapid handheld tilts and accelerations and removes intra-scan distortion, while sparse-direct visual patches constrain the corridor's forward axis whenever walls retain visual texture. Conversely, GenZ-ICP relies solely on LiDAR geometry and a constant-velocity prior: its adaptive blending prevents catastrophic Hessian ill-conditioning in `exp07_long_corridor` (achieving centimeter-level local error and beating KISS-ICP, CT-ICP, DLO, and X-ICP in Table IV, p. 6), and it operates with lower compute complexity and no camera-calibration burden, making it attractive for dark, textureless, or LiDAR-only platforms. Note that P2's `0.067 m` RMSE and P1's `33.33` score both originate from Hilti's official server using different output summaries, so their magnitudes must not be compared naively as a single leaderboard delta.

= Conclusion

This work successfully replicated GenZ-ICP (`ba0e648`) in ROS 2 Jazzy on Hilti'22 `exp07_long_corridor`, achieving an SE(3)-aligned `measurement_tip` ATE RMSE of `0.0464 m` (max `0.0609 m`), a sparse five-pair RPE RMSE of `0.0597 m`, and a local Hilti-threshold score of `31.67`—closely matching P1's official `33.33` (Table IV, p. 6). The system ran deterministically (`1.0e-9 m` max difference across repeated runs) at real-time 10 Hz (`21.69 ms` mean latency, `96.6 MB` peak RSS). Ablation tests ruled out timestamp interpolation and `map_cleanup_radius`, while exposing how 6-point threshold binning can reward noisier trajectories (`deskew: true`). Finally, the `voxel_size` sensitivity study (Appendix B) identified a narrow operational window (`0.20–0.30 m`), demonstrating why tuning voxel resolution matters critically for pure-LiDAR odometry in indoor corridors.

// References (excluded from 10-page body limit)
#set page(columns: 1)
#set heading(numbering: none)
= References
#set text(size: 8.6pt)
#bibliography("references.bib", style: "ieee", title: none)

// Appendix B: Sensitivity Study (excluded from 10-page body limit)
#pagebreak()
#set text(size: 9.0pt)
#heading(numbering: none)[Appendix B: Parameter Sensitivity Study (`voxel_size`)]

== Setup

To evaluate how sensitive GenZ-ICP is to local map and initial scan voxel resolution, we varied `voxel_size`—defined in `config/exp07_baseline.yaml` (default preset `0.2 m`; launch default `0.3 m`; `OdometryServer` C++ fallback `max_range / 100 = 1.0 m`)—across *seven values*: `{0.10, 0.15, 0.20, 0.30, 0.50, 0.75, 1.00}` m, holding all other parameters fixed. Because `GenZICP.cpp` uses `voxel_size` both as the fixed `VoxelHashMap` resolution and as the initial seed for adaptive voxelization, changing it directly affects map density, normal estimation quality, memory footprint, and CPU load.

An initial sweep (`results/sensitivity_voxel_size`) ran under normal desktop load; after confirming determinism (`1.0e-9 m` diff between `baseline` and `baseline_v2`, and `0.0000 m` delta on all zero-drop settings), we executed a *clean timing rerun* (`results/sensitivity_timing_clean`) on AC power (`AC=1`) with heavy background apps closed, no RViz, and no recording, logging `/proc/loadavg` before and after every run. Each setting was run once (`N = 1`) because deterministic repeatability was already verified whenever zero frames dropped.

== Results

#figure(
  table(
    columns: (auto, auto, auto, auto, auto, auto, auto, auto, auto, auto),
    align: (right, right, right, right, right, right, right, right, right, center),
    [`voxel_size` [m]], [Poses / 1322], [Drops], [ATE RMSE [m]], [Δ ATE vs. init [m]], [Sparse RPE [m]], [Score], [Lat. mean / p95 [ms]], [CPU mean [%]], [Peak RSS [MB] / Load],
    [`0.10`], [`1274`], [*`48`*], [`19.4082`], [`-0.1026`], [`19.1418`], [`0.00`], [`49.49 / 155.50`], [`379.6`], [`245.4` / `0.58→4.82`],
    [`0.15`], [`1322`], [`0`], [`0.7446`], [`+0.0000`], [`1.1938`], [`0.00`], [`18.89 / 49.24`], [`203.1`], [`127.5` / `4.44→2.16`],
    [*`0.20`*], [`1322`], [`0`], [*`0.0464`*], [`+0.0000`], [*`0.0597`*], [*`31.67`*], [`21.69 / 53.76`], [`196.7`], [`96.6` / `2.16→1.20`],
    [`0.30`], [`1322`], [`0`], [`0.0564`], [`+0.0000`], [`0.0696`], [`20.00`], [`20.73 / 50.19`], [`223.8`], [`81.3` / `1.20→4.24`],
    [`0.50`], [`1322`], [`0`], [`0.5052`], [`+0.0000`], [`0.4905`], [`0.00`], [`19.98 / 46.26`], [`232.3`], [`70.5` / `3.90→1.63`],
    [`0.75`], [`1322`], [`0`], [`27.5284`], [`+0.0000`], [`25.5449`], [`0.00`], [`20.80 / 45.52`], [`225.8`], [`68.1` / `1.63→0.85`],
    [`1.00`], [`1322`], [`0`], [`17.2126`], [`+0.0000`], [`25.8440`], [`0.00`], [`22.68 / 45.34`], [`255.0`], [`66.4` / `0.78→0.76`],
  ),
  caption: [Clean AC-powered `voxel_size` sensitivity rerun (`rate=1.0`, no RViz, no recording). Primary frame: `measurement_tip`. Sparse RPE uses 5 consecutive reference pairs (not fixed-delta). Initial sweep dropped 91 frames at `0.10 m` (ATE `19.5108 m`); all zero-drop settings reproduced identically (`+0.0000 m`).]
)

#figure(
  image("../results/sensitivity_timing_clean/sensitivity_timing_clean.png", width: 98%),
  caption: [Log-scale ATE and sparse RPE (left), per-scan latency mean and p95 vs. the 100 ms 10 Hz budget (center), and peak RSS memory footprint (right) across `voxel_size` in the clean unloaded rerun.]
)

== Interpretation

Three distinct operating regimes emerge across the tested range:
1. *Fine-voxel overload (`0.10 m`) and sparsity (`0.15 m`):* At `0.10 m`, local map density spikes (`245.4 MB` peak RSS, `379.6%` CPU), pushing p95 latency to `155.50 ms`—exceeding the `100 ms` 10 Hz scan interval. Because `OdometryServer` subscribes with `KeepLast(1)`, *48 scans* were dropped even on AC power (down from 91 under heavier initial load), breaking the constant-velocity motion prior and driving ATE to `19.41 m` (`-0.10 m` shift vs. the 91-drop run, confirming frame-drop sensitivity). At `0.15 m`, all 1,322 scans finished cleanly (`p95 = 49.24 ms`), yet with `max_points_per_voxel=1`, finer map quantization leaves sparse noisy neighborhoods that degrade local plane-normal estimation (`ATE = 0.7446 m`, score `0.00`).
2. *Optimal sweet spot (`0.20–0.30 m`):* Both the official `exp07.yaml` preset (`0.20 m`: ATE `0.0464 m`, score `31.67`, `96.6 MB`) and the launch-file default (`0.30 m`: ATE `0.0564 m`, score `20.00`, `81.3 MB`) maintain clean planarity separation (mean $alpha approx 0.89$) and comfortably satisfy the 10 Hz budget (`p95 ≈ 50–54 ms`).
3. *Coarse-voxel geometric collapse (`0.50–1.00 m`):* Above `0.30 m`, over-coarsened voxels merge narrow corridor walls, doorframes, and floor dips into coarse cells. Mean planar fraction drops sharply (`alpha = 0.685` at `0.75 m`, `0.646` at `1.00 m` from node logs), causing corridor slip and severe divergence (`0.51 m` at `0.50 m`, `27.53 m` at `0.75 m`, `17.21 m` at `1.00 m`). Notably, running `odometry_node` directly without `exp07.yaml` or `odometry.launch.py` falls back to `1.00 m`—triggering catastrophic failure. Meanwhile, peak RSS decreases monotonically (`245.4 MB` → `66.4 MB`) and latency plateaus near `20–23 ms` once zero scans drop.

