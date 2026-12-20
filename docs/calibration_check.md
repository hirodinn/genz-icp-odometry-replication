# Calibration & Ground-Truth Frame Check (Hilti'22 `exp07_long_corridor`)

## 1. Extrinsic Check from `calibration/lidar_calibration.yaml`

Using quaternion convention `(qx, qy, qz, qw)` (ROS/Eigen convention) from Hilti'22 Phasma25 calibration (`22/03/22`):

- `T_imu_lidar` (`PandarXT-32` relative to `imu`):
  - `translation`: `[-0.001, -0.00855, 0.055]` m
  - `quaternion (x, y, z, w)`: `[0.7071068, -0.7071068, 0.0, 0.0]`
  - Rotation matrix:
    ```text
    [[ 0, -1,  0],
     [-1,  0,  0],
     [ 0,  0, -1]]
    ```
- `T_imu_tip` (`measurement_tip` relative to `imu`):
  - `translation`: `[0.059, -0.00855, 0.1964]` m
  - `quaternion (x, y, z, w)`: `[0.0, 0.0, 0.0, 1.0]`
- Computed `T_lidar_tip = inv(T_imu_lidar) @ T_imu_tip`:
  ```text
  [[ 0, -1,  0,  0.0000],
   [-1,  0,  0, -0.0600],
   [ 0,  0, -1, -0.1414],
   [ 0,  0,  0,  1.0000]]
  ```
  - Verified `t_tip_in_lidar = [0.0, -0.060, -0.1414]` m (exact match, residual `[0, 0, 0]`, lever arm **`0.153603 m` = 15.36 cm**).
- Also computed `T_lidar_imu = inv(T_imu_lidar)`:
  - `t_imu_in_lidar = [-0.00855, -0.001, 0.055]` m (lever arm **`0.055670 m` = 5.57 cm**).

## 2. Output Frame of GenZ-ICP

Verified in `ws/src/genz-icp/ros/ros2/OdometryServer.cpp`:
- With `base_frame:=""` (default in `odometry.launch.py` and `scripts/run_exp07.sh`), `cloud_to_base` is identity and `map_to_odom_` is identity.
- Therefore, `odometry_node` outputs `T_L0_Lt` in the **`PandarXT-32`** LiDAR frame (`header.frame_id = 'PandarXT-32'`).

## 3. Which Frame Are Hilti'22 `exp07_long_corridor.txt` Ground-Truth Points In?

**Important nuance found in official Hilti'22 documentation:**
1. The official Hilti-Research GitHub FAQ (`Hilti-Research/hilti-slam-challenge-2022/README.md`) states:
   > "`I` is the IMU frame as installed on the alphasense. Note that this is also the same frame the ground truth is defined in. `T` is the tip frame. A calibration between IMU and tip is provided."
2. The official website (`https://hilti-challenge.com/dataset-2022.html`) likewise states:
   > "All ground-truth data is expressed in the IMU frame."
3. **However**, the Hilti-Oxford paper (arXiv:2208.09825, Zhang et al.) describes how sparse 3-DoF control points were surveyed by physically placing the **metal tip** on floor crosshairs — and unlike the IMU-frame files (`exp14_basement_2_imu.txt`, `exp14_basement_2_imu_3dof.txt`), `exp07_long_corridor.txt` does **not** carry the `_imu` suffix in its filename.

**Evaluation frame decision:**
- **PRIMARY evaluation frame: `measurement_tip`** (`p_tip = R_world_lidar @ [0, -0.060, -0.1414] + t_world_lidar`), per Hilti-Oxford paper (Zhang et al., arXiv:2208.09825, Sec. V-B): sparse control points were physically recorded by placing the device's metal tip on floor crosshairs, and `exp07_long_corridor.txt` omits the `_imu` suffix used by IMU-frame files.
- **Secondary sensitivity table only:** `imu` frame (`t_imu_in_lidar = [-0.00855, -0.001, 0.055]` m) and raw `PandarXT-32` frame (`t_world_lidar`). Frame choice was fixed from domain documentation, not selected by best score.
- **Scoring formula (arXiv:2208.09825, Sec. V-D):** `10` pts (`< 1 cm`), `6` pts (`1–3 cm`), `3` pts (`3–6 cm`), `1` pt (`6–10 cm`), `0` pts (`>= 10 cm`); `score = 100 * sum / (10 * N)` after SE(3) alignment with no scale. Labeled as a **local reimplementation**, not an official Hilti server result.
- Note that the Hilti'22 GitHub README and website state ground truth is defined in the IMU frame; this discrepancy is explicitly discussed in the report.

## 4. Ground-Truth File Format (`exp07_long_corridor.txt`)

- Header line reads `# timestamp_s id x y z` (misleadingly mentions an `id` column).
- Data rows actually contain **8 columns**: `timestamp x y z 0 0 0 1` (6 rows total, identity quaternions, no `id` column).
- Only the 3D positions `(x, y, z)` and timestamps are used.

## 5. Bag Verification

- Original ROS 1 bag: `/home/hirodinn/datasets/hilti22/exp07_long_corridor.bag`
  - Exact size: **`11496012760` bytes** (verified via `stat -c "%s"`). Kept untouched on disk.
- Converted ROS 2 bag: `/home/hirodinn/datasets/hilti22/exp07_long_corridor_ros2` (`3.6 GiB`, `sqlite3`)
  - LiDAR topic confirmed: `/hesai/pandar` (`1322` scans, `10.001 Hz`, `frame_id = 'PandarXT-32'`).
  - Note: `/alphasense/imu` (`52757` msgs) was also included during conversion, but `scripts/run_exp07.sh` plays `--topics /hesai/pandar` only.

