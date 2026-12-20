# P1 Repository & Build Details

- **Repository:** `https://github.com/cocel-postech/genz-icp.git`
- **Commit hash:** `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`
- **Commit date:** `2026-12-10T17:15:41+09:00`
- **Commit message:** `Merge pull request #44 from Frank-ZY-Dou/fix/member-adaptive-voxel-size`
- **Build command:**
  ```bash
  source /opt/ros/jazzy/setup.bash
  colcon build --packages-select genz_icp --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install
  ```
- **Build result:** Succeeded in `38.2s` on Ubuntu 24.04.5 LTS / ROS 2 Jazzy (`colcon` exit code `0`).
- **Warnings observed:** Two non-fatal CMake deprecation warnings (`cmake_minimum_required < 3.5`) from fetched dependencies `_deps/sophus-src/CMakeLists.txt` and `_deps/tessil-src/CMakeLists.txt`.

## Note on P2 Reference Code
- P2 repository (`https://gitee.com/zhwl_1981/FASTLIVO2_ROS2`) is for reference only and was **not** built, per assignment instructions.

