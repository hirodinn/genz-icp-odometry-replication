# Problems, Diagnoses, and Fixes

This log tracks every technical issue encountered during the assignment as it happens, including symptoms, root-cause diagnosis, fixes or attempted fixes, and resolution status.

---

## P-01: Google Drive paper link returned 404 via `gdrive` CLI

- **Date:** 2026-12-24
- **Phase:** Phase 0 (Check and Plan)
- **Symptom:** Running `gdrive readonly info 16EmcrpYrRqpdw4_1_MowZWBDOf3ZjJ0S` failed with `googleapi: Error 404: File not found: 16EmcrpYrRqpdw4_1_MowZWBDOf3ZjJ0S., notFound`.
- **Diagnosis:** The attached Drive file ID is not accessible to the connected OAuth account (`hirodinn1@gmail.com`).
- **Resolution:** Located both exact paper PDFs locally in `/home/hirodinn/Downloads/`: `2411.06766v1.pdf` (GenZ-ICP, 8 pages) and `2408.14035v2.pdf` (FAST-LIVO2, 30 pages). Confirmed `2408.14035v2.pdf` with the user before proceeding.

## P-02: SharePoint and OneDrive links for alternative P1 sequences blocked / degraded

- **Date:** 2026-12-24
- **Phase:** Phase 0 (Check and Plan)
- **Symptom:** `curl -sIL` against the `SubT-MRS Long Corridor` and `KITTI Seq. 00` SharePoint links in `cocel-postech/genz-icp/ros/README.md` returned `HTTP/2 403`. The `Ground-Challenge` README notes broken OneDrive links as of 2026-10-22, and open Issue #9 reports missing frames and corrupted quaternions in `Corridor1`/`Corridor2` ground truth.
- **Diagnosis:** Institutional SharePoint requires interactive browser cookies/auth; OneDrive links are unstable and GT quality is disputed.
- **Resolution:** Selected Hilti'22 `exp07_long_corridor`, which is the only sequence reported by **both** P1 (Table IV, p. 6) and P2 (Table II, p. 13; Table III, p. 17) and is directly downloadable over HTTPS from Hugging Face (`Hilti-Research/hilti-slam-challenge-2022`). Documented the sparse 6-point position-only GT limitation and 11.5 GB bag size.

## P-03: Space in initial workspace folder name

- **Date:** 2026-12-24
- **Phase:** Phase 1 (Setup)
- **Symptom:** Initial repository folder was `/home/hirodinn/Documents/Personal/Robotics Assignment`.
- **Diagnosis:** Spaces in `colcon`/CMake/ROS 2 workspace paths frequently break generated setup scripts, CMake variable expansion, and Python launch files.
- **Resolution:** Renamed the directory to `/home/hirodinn/Documents/Personal/robotics_assignment` (explicitly permitted by user) before cloning or building `genz-icp`.

## P-04: Wayland + GNOME session restricts `x11grab` and `wf-recorder`

- **Date:** 2026-12-24
- **Phase:** Phase 0 / Phase 3 planning
- **Symptom:** `XDG_SESSION_TYPE=wayland` and `XDG_CURRENT_DESKTOP=ubuntu:GNOME` (`wf-recorder` does not support GNOME/Mutter's lack of `wlr-screencopy`, and `ffmpeg -f x11grab` only captures XWayland windows, not native Wayland surfaces).
- **Diagnosis:** GNOME on Wayland uses its own screencast portal / built-in recorder rather than `wlr-screencopy`.
- **Resolution:** Per user instruction, do not use `wf-recorder`. Prepare the RViz2 config and launch scripts, then notify the user to record the live run using GNOME's built-in screen recorder (`Ctrl+Alt+Shift+R`).

## P-05: `rcl` rejected `-p base_frame:=""` on ROS 2 Jazzy

- **Date:** 2026-12-24
- **Phase:** Phase 1 (Baseline Run)
- **Symptom:** `odometry_node` aborted immediately on startup with `Couldn't parse parameter override rule: '-p base_frame:='` (`RCLInvalidROSArgsError`), causing `scripts/record_odom_and_stats.py` to wait indefinitely with 0 odometry messages.
- **Diagnosis:** In ROS 2 Jazzy, `rcl` CLI parameter override parsing rejects empty-string values (`param:=`), even though the C++ parameter default is already `""`.
- **Resolution:** Removed `-p base_frame:=""` from `scripts/run_exp07.sh` (keeping C++ default `""`), added a fail-fast PID check right after starting `odometry_node`, and ensured `cleanup()` stops `record_odom_and_stats.py` cleanly when `ros2 bag play` finishes.

## P-06: First Xvfb recording exited silently inside `xterm` due to `set -u`

- **Date:** 2026-12-24
- **Phase:** Phase 3 (Screen Recording)
- **Symptom:** First `scripts/record_xvfb_demo.sh` run showed only an empty RViz2 grid and a blank left panel; extracted frames were identical (`385K`) and the script hit its 240 s safety timeout.
- **Diagnosis:** The inner `xterm` runner script enabled `set -u` before sourcing `/opt/ros/jazzy/setup.bash`, which references unset variables (`AMENT_TRACE_SETUP_FILES`) and aborted immediately before launching `odometry_node` or `ros2 bag play`. Additionally, the RViz2 camera focal point `(40, -20, 0)` missed the actual corridor bounds in `odom` (`x ∈ [-0.04, 4.36]`, `y ∈ [-102.57, -0.09]`).
- **Resolution:** Changed `set -u` to `set +u` before sourcing ROS 2 inside the `xterm` script, tiled windows cleanly via an explicit `openbox` config, redirected runner logs to `/tmp/demo_runner.log`, and centered the RViz2 camera on `(2.0, -52.0, -0.5)` (`Distance: 145`, `Pitch: 0.95`, `Yaw: 0.25`). Verified live frames visually (both `xterm` and RViz2 active at 29 fps).

## P-07: Single-threaded Python monitor missed lidar callbacks & `voxel_size=0.10` dropped scans

- **Date:** 2026-12-24
- **Phase:** Phase 1–4 (Monitoring & Sensitivity)
- **Symptom:** `scripts/record_odom_and_stats.py` logged fewer `/hesai/pandar` messages than `/genz/odometry` poses (e.g., `690` vs `1,322` on `baseline_v2`), causing `approx_dropped` to falsely read `0` even when `voxel_size=0.10 m` actually dropped scans (`1,231 / 1,322` initial, `1,274 / 1,322` clean AC rerun).
- **Diagnosis:** Single-threaded `rclpy` could not deserialize every 2.9 MB `PointCloud2` callback while also logging odometry; meanwhile, at `voxel_size=0.10 m`, `odometry_node` itself hit `p95` latency `155.50–178.15 ms` (`> 100 ms` 10 Hz period), causing its `KeepLast(1)` subscriber to drop real scans.
- **Resolution:** Left `odometry_node` unmodified and computed true dropped scans explicitly as `1322 - odom_poses` (exact bag scan count minus saved TUM poses) in `scripts/run_sensitivity_timing.py` and in the report. Latency stats are labeled as Python-observed pub-to-sub latency over `N` matched scans.



