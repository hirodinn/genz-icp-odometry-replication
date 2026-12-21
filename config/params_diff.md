# Parameter Comparison vs Defaults (`genz-icp` commit `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`)

Sources verified directly in the cloned repository:
- C++ struct defaults: `cpp/genz_icp/pipeline/GenZICP.hpp` (`GenZConfig`)
- Launch defaults: `ros/launch/odometry.launch.py`
- Node YAML override: `config/exp07_baseline.yaml` (copied from `ros/config/exp07.yaml`)

| Parameter | C++ Default (`GenZConfig`) | Launch Default (`odometry.launch.py`) | Used (`exp07_baseline.yaml`) | Reason for Value / Change |
|---|---:|---:|---:|---|
| `deskew` | `false` | `false` | `false` | Unchanged. Tuning guide recommends `false` for handheld slow/aggressive motion (`exp07` is handheld Phasma). |
| `max_range` | `100.0` | `100.0` | **`120.0`** | Increased from `100.0` to `120.0` m (official `exp07.yaml` preset) to match Hesai PandarXT-32 usable range along the long corridor. |
| `min_range` | `0.5` | `0.3` | **`0.5`** | Matches C++ default (`0.5` m); overrides launch default (`0.3` m) to filter returns from the operator/handle. |
| `voxel_size` | `0.25` | `0.3` | **`0.2`** | Decreased to `0.2` m (official `exp07.yaml` preset) for finer local map resolution in a narrow indoor corridor (`OdometryServer.cpp` alone would default to `max_range/100 = 1.0`). |
| `map_cleanup_radius` | `400.0` | `100.0` | `100.0` (inherited) | Not listed in `exp07.yaml`; inherits `odometry.launch.py` default (`100.0` m). |
| `desired_num_voxelized_points` | `2000` | `2000` | `2000` | Unchanged default target count for LOCUS 2.0-style adaptive voxelization. |
| `planarity_threshold` | `0.1` | `0.2` | **`0.2`** | Matches launch default (`0.2`, vs C++ `0.1`); higher threshold avoids rejecting valid planar pairs in narrow indoor scenes with `max_points_per_voxel=1` (per `parameter_tuning_guide.md`). |
| `max_points_per_voxel` | `1` | `1` | `1` | Unchanged default; standard for narrow indoor scenes. |
| `initial_threshold` | `2.0` | `2.0` | `2.0` | Unchanged default initial adaptive correspondence threshold (m). |
| `min_motion_th` | `0.1` | `0.1` | `0.1` | Unchanged default minimum motion threshold (m). |
| `max_num_iterations` | `150` | `100` | **`100`** | Matches launch default (`100`, vs C++ `150`) to limit per-frame ICP CPU time. |
| `convergence_criterion` | `0.0001` | `0.0001` | `0.0001` | Unchanged default ICP convergence criterion. |

