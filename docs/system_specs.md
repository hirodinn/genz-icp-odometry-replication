# System Specifications (Phase 0)

Recorded on `2026-12-24T09:44:17+03:00` (local machine used for all experiments).

| Component | Observed Value |
|---|---|
| OS | Ubuntu 24.04.5 LTS (Noble Numbat) |
| Kernel | `Linux hirodinn 7.0.0-44-generic #44~24.04.1-Ubuntu SMP PREEMPT_DYNAMIC x86_64` |
| CPU | AMD Ryzen 5 PRO 7530U with Radeon Graphics (6 cores, 12 threads, 411–4548 MHz) |
| GPU | AMD/ATI Barcelo (rev d5) integrated Radeon Graphics (`536870912` bytes / 512 MiB VRAM; no NVIDIA GPU) |
| RAM | 14 GiB total (`8.0 GiB` available at check time, `4.0 GiB` swap) |
| Free Disk | `164G` available on `/dev/nvme0n1p2` (`468G` total, `64%` used) |
| ROS 2 Distro | `jazzy` (`/opt/ros/jazzy/bin/ros2`, `colcon`, `rviz2`) |
| Display Server | Wayland (`XDG_SESSION_TYPE=wayland`, `WAYLAND_DISPLAY=wayland-0`, XWayland `DISPLAY=:0`) |
| Desktop Environment | `ubuntu:GNOME` (`XDG_SESSION_DESKTOP=ubuntu`) |
| Python | `/usr/bin/python3` (CPython 3.12.3), `uv` (`/home/hirodinn/.local/bin/uv`) |

## Workspace Notes

- Working directory was renamed from `/home/hirodinn/Documents/Personal/Robotics Assignment` to `/home/hirodinn/Documents/Personal/robotics_assignment` to avoid spaces in ROS 2 / `colcon` / CMake paths.
- Datasets, ROS bags, and calibration files are stored outside git under `/home/hirodinn/datasets/hilti22/`.
- Paper PDFs used for citations, table numbers, and page numbers:
  - **P1 (GenZ-ICP):** `/home/hirodinn/Downloads/2411.06766v1.pdf` (8 pages, IEEE RA-L preprint accepted November 2024, arXiv:2411.06766v1)
  - **P2 (FAST-LIVO2):** `/home/hirodinn/Downloads/2408.14035v2.pdf` (30 pages, arXiv:2408.14035v2, 28 Aug 2024)

