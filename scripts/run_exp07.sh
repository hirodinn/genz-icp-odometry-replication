#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATASET_DIR="${DATASET_DIR:-$HOME/datasets/hilti22}"
BAG_DIR="${DATASET_DIR}/exp07_long_corridor_ros2"
GT_FILE="${DATASET_DIR}/exp07_long_corridor.txt"
CALIB_FILE="${DATASET_DIR}/calibration/lidar_calibration.yaml"

CONFIG_YAML="${1:-${REPO_ROOT}/config/exp07_baseline.yaml}"
OUT_DIR="${2:-${REPO_ROOT}/results/baseline}"
PLAY_RATE="${3:-1.0}"
VISUALIZE="${4:-false}"
LABEL="${5:-$(basename "${OUT_DIR}")}"

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "ERROR: ROS 2 bag not found at ${BAG_DIR}. Run scripts/convert_bag.sh first." >&2
  exit 1
fi
if [[ ! -f "${CONFIG_YAML}" ]]; then
  echo "ERROR: Config not found at ${CONFIG_YAML}" >&2
  exit 1
fi

CONFIG_YAML="$(realpath "${CONFIG_YAML}")"
mkdir -p "${OUT_DIR}"
OUT_DIR="$(realpath "${OUT_DIR}")"
cp "${CONFIG_YAML}" "${OUT_DIR}/used_config.yaml"

set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/ws/install/setup.bash"
set -u

echo "=== Running GenZ-ICP ==="
echo "Config: ${CONFIG_YAML}"
echo "Bag:    ${BAG_DIR} (rate=${PLAY_RATE})"
echo "Output: ${OUT_DIR}"

ODOM_BIN="${REPO_ROOT}/ws/install/genz_icp/lib/genz_icp/odometry_node"
"${ODOM_BIN}" --ros-args \
  -p odom_frame:=odom \
  -p publish_odom_tf:=true \
  -p visualize:="${VISUALIZE}" \
  -p config_file:="${CONFIG_YAML}" \
  -r pointcloud_topic:=/hesai/pandar \
  > "${OUT_DIR}/genz_node.log" 2>&1 &
NODE_PID=$!

REC_PID=""
cleanup() {
  if [[ -n "${REC_PID}" ]] && kill -0 "${REC_PID}" 2>/dev/null; then
    kill -SIGTERM "${REC_PID}" 2>/dev/null || true
    wait "${REC_PID}" 2>/dev/null || true
  fi
  if kill -0 "${NODE_PID}" 2>/dev/null; then
    kill -SIGINT "${NODE_PID}" 2>/dev/null || true
    wait "${NODE_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

sleep 2
if ! kill -0 "${NODE_PID}" 2>/dev/null; then
  echo "ERROR: odometry_node exited prematurely. Log:" >&2
  cat "${OUT_DIR}/genz_node.log" >&2
  exit 1
fi

"${REPO_ROOT}/.venv/bin/python" "${REPO_ROOT}/scripts/record_odom_and_stats.py" \
  --out-dir "${OUT_DIR}" \
  --lidar-topic /hesai/pandar \
  --odom-topic /genz/odometry \
  --pid "${NODE_PID}" \
  --idle-timeout 8.0 \
  > "${OUT_DIR}/recorder.log" 2>&1 &
REC_PID=$!

sleep 1

ros2 bag play "${BAG_DIR}" --topics /hesai/pandar --rate "${PLAY_RATE}" \
  > "${OUT_DIR}/bag_play.log" 2>&1

for _ in $(seq 1 20); do
  if ! kill -0 "${REC_PID}" 2>/dev/null; then
    break
  fi
  sleep 1
done
cleanup
trap - EXIT

echo "=== Evaluating trajectory ==="
"${REPO_ROOT}/.venv/bin/python" "${REPO_ROOT}/scripts/evaluate_exp07.py" \
  --est-tum "${OUT_DIR}/traj_est_lidar.tum" \
  --gt-file "${GT_FILE}" \
  --calib-file "${CALIB_FILE}" \
  --out-dir "${OUT_DIR}" \
  --evo-bin "${REPO_ROOT}/.venv/bin/evo_ape" \
  --label "${LABEL}" | tee "${OUT_DIR}/eval_summary.txt"

echo "Done. All outputs written to ${OUT_DIR}"

