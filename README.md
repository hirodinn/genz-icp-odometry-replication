# Odometry from Papers to Real Data — Combination 9

Replicating **P1: GenZ-ICP** (*Lee et al., IEEE RA-L, accepted Nov 2024*) on the **Hilti SLAM Challenge 2022** sequence **`exp07_long_corridor`** using ROS 2 Jazzy, compared against **P2: FAST-LIVO2** (*Zheng et al., arXiv:2408.14035v2 / T-RO 2024*), plus a bonus parameter sensitivity study on `voxel_size`.

- **Student:** Hire Bikila (`UGR/8021/16`)
- **P1 code (built):** [`https://github.com/cocel-postech/genz-icp`](https://github.com/cocel-postech/genz-icp) (commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`, `2026-12-10`)
- **P2 code (reference only, not built):** `https://gitee.com/zhwl_1981/FASTLIVO2_ROS2`

> **Datasets and large videos are intentionally excluded from git.** Follow the steps below to reproduce every result from a clean clone.

---

## Repository Layout

```text
config/
  exp07_baseline.yaml         # Verbatim GenZ-ICP exp07.yaml preset
  exp07_deskew_true.yaml      # Ablation: deskew=true
  exp07_cleanup_400.yaml      # Ablation: map_cleanup_radius=400.0
  params_diff.md              # Parameter comparison vs C++ and launch defaults
scripts/
  convert_bag.sh              # Convert ROS 1 .bag -> ROS 2 .db3 and inspect fields/QoS
  record_odom_and_stats.py    # Save TUM trajectory + per-frame latency, CPU, RSS RAM
  evaluate_exp07.py           # Extrinsics, evo_ape, sparse 5-pair RPE, local Hilti score, plots
  run_exp07.sh                # End-to-end single-command run + evaluation
  run_sensitivity.py          # Phase 4 bonus voxel_size sensitivity study
  publish_gt_rviz.py          # Publishes 6 GT prisms on /gt/path & /gt/markers for RViz2
  launch_rviz_demo.sh         # Live RViz2 demo launcher for screen recording
rviz/
  exp07_record.rviz           # RViz2 display configuration
results/
  baseline/                   # Initial baseline run + plots + evo zip/txt
  ablation_deskew_true/       # Hypothesis test: deskew=true
  ablation_cleanup_400/       # Hypothesis test: map_cleanup_radius=400.0
  sensitivity_voxel_size/     # Bonus sensitivity study across 7 voxel_size values
docs/
  system_specs.md             # Hardware/OS/ROS 2/display specs
  genz_icp_version.md         # Cloned commit hash, date, build log summary
  bag_inspection.txt          # Topic, frame_id, PointCloud2 fields, timestamp & dt stats
  calibration_check.md        # Extrinsic verification & GT frame documentation
  problems.md                 # Running log of failures, diagnoses, and fixes
report/
  report.typ                  # Typst source for the final PDF report
  report.pdf                  # Compiled PDF report
```

---

## Prerequisites

- Ubuntu 24.04 with **ROS 2 Jazzy** (`/opt/ros/jazzy`), `colcon`, `rviz2`, `rosbag2_storage_sqlite3`
- `uv` (or Python 3.12 + `venv` + `pip`)
- Optional: `ffmpeg` (`sudo apt install -y ffmpeg`) for inspecting/converting recorded videos

---

## Reproduction from a Clean Clone

### 1. Clone this repository & install Python tools (local `.venv`, no `sudo`)

```bash
git clone <this-repo-url> robotics_assignment
cd robotics_assignment
uv venv .venv
uv pip install --python .venv/bin/python evo rosbags typst psutil numpy scipy matplotlib pyyaml
```

### 2. Clone and build P1 (`genz-icp`) at the exact pinned commit

```bash
mkdir -p ws/src
git clone https://github.com/cocel-postech/genz-icp.git ws/src/genz-icp
git -C ws/src/genz-icp checkout ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ws/src --build-base ws/build --install-base ws/install \
  --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install
```

*(Note: or run `cd ws && colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install`.)*

### 3. Download Hilti'22 `exp07_long_corridor` outside git

```bash
mkdir -p ~/datasets/hilti22/calibration
curl -fL "https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022/resolve/main/ground_truth/exp07_long_corridor.txt" \
  -o ~/datasets/hilti22/exp07_long_corridor.txt
curl -fL "https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022/resolve/main/calibration/calibration_files/lidar_calibration.yaml" \
  -o ~/datasets/hilti22/calibration/lidar_calibration.yaml
curl -C - -fL "https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2022/resolve/main/rosbags/exp07_long_corridor.bag" \
  -o ~/datasets/hilti22/exp07_long_corridor.bag
# Verify exact byte count: 11496012760 bytes
stat -c "%s %n" ~/datasets/hilti22/exp07_long_corridor.bag
```

### 4. Convert ROS 1 bag → ROS 2 `.db3` and inspect

```bash
./scripts/convert_bag.sh
```

### 5. Run baseline GenZ-ICP + evaluate (single command)

```bash
./scripts/run_exp07.sh config/exp07_baseline.yaml results/repro_baseline 1.0 false "repro baseline"
```

This starts `odometry_node` directly, records `/genz/odometry` in TUM format with CPU/RAM/latency stats, plays `/hesai/pandar` at `1.0x`, transforms poses to the **primary `measurement_tip` frame** (`[0, -0.060, -0.1414]` m in `PandarXT-32` frame), runs `evo_ape tum -a -r trans_part`, computes the **sparse 5-pair consecutive RPE** and **local Hilti-threshold score**, and saves plots under `results/repro_baseline/`.

### 6. Re-run ablations & bonus `voxel_size` sensitivity study

```bash
./scripts/run_exp07.sh config/exp07_deskew_true.yaml results/repro_deskew_true 1.0 false "ablation: deskew=true"
./scripts/run_exp07.sh config/exp07_cleanup_400.yaml results/repro_cleanup_400 1.0 false "ablation: map_cleanup_radius=400"
.venv/bin/python scripts/run_sensitivity.py --values 0.1 0.15 0.2 0.3 0.5 0.75 1.0 --runs 1 --play-rate 1.0
```

### 7. Record Demo Video + RViz Screenshot (Phase 3)

For headless Xvfb + `openbox` + visible `xterm` + RViz2 + `ffmpeg` recording (requires `xvfb`, `xterm`, `openbox`, `ffmpeg`):

```bash
./scripts/record_xvfb_demo.sh
```

Outputs `results/demo_exp07.mp4` (H.264 `1920x1080`, included in repo), `results/rviz_screenshot.png`, and verification frames under `results/video_frames/`. On an interactive GNOME Wayland desktop, press **`Ctrl+Alt+Shift+R`** and run `./scripts/launch_rviz_demo.sh`.

### 8. Recompile the PDF report

```bash
.venv/bin/python -c "import typst; typst.compile('report/report.typ', output='report/report.pdf', root='.')"
```

---

## Key Evaluation Caveats

- Ground truth (`exp07_long_corridor.txt`) contains **only 6 sparse position-only control points** (8 columns `t x y z 0 0 0 1`; the header misleadingly mentions `id`).
- **Primary frame:** `measurement_tip`, per Hilti-Oxford paper (Zhang et al., arXiv:2208.09825, Sec. V-B & V-D). Secondary `imu` and raw `PandarXT-32` results are reported only as a sensitivity table.
- **RPE** is computed across the **5 consecutive reference-point pairs** (18–37 s apart, 14–32 m segments) and is **not** comparable to a dense fixed-delta RPE.
- **Local Hilti score** is a local reimplementation of the Sec. V-D threshold formula (`100 * sum / (10 * N)`), not an official Hilti server submission.
- **P2 (FAST-LIVO2) Table II values** were scored on the official Hilti server and are **not directly comparable** with local numbers.

