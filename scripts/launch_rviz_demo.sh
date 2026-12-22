#!/usr/bin/env bash
set -euo pipefail


REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATASET_DIR="${DATASET_DIR:-$HOME/datasets/hilti22}"
BAG_DIR="${DATASET_DIR}/exp07_long_corridor_ros2"
GT_ODOM_TUM="${REPO_ROOT}/results/baseline/gt_in_odom.tum"
CONFIG_YAML="${1:-${REPO_ROOT}/config/exp07_baseline.yaml}"
PLAY_RATE="${2:-1.0}"

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "ERROR: ROS 2 bag not found at ${BAG_DIR}" >&2
  exit 1
fi
if [[ ! -f "${GT_ODOM_TUM}" ]]; then
  echo "ERROR: ${GT_ODOM_TUM} not found. Run scripts/run_exp07.sh first." >&2
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/ws/install/setup.bash"
set -u

PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do
    kill -SIGINT "$p" 2>/dev/null || true
  done
  sleep 1
  for p in "${PIDS[@]}"; do
    kill -TERM "$p" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

echo "Starting GenZ-ICP odometry_node (with debug clouds)..."
"${REPO_ROOT}/ws/install/genz_icp/lib/genz_icp/odometry_node" --ros-args \
  -p odom_frame:=odom \
  -p publish_odom_tf:=true \
  -p visualize:=true \
  -p config_file:="$(realpath "${CONFIG_YAML}")" \
  -r pointcloud_topic:=/hesai/pandar &
PIDS+=($!)

echo "Starting GT sparse marker publisher..."
"${REPO_ROOT}/.venv/bin/python" "${REPO_ROOT}/scripts/publish_gt_rviz.py" \
  --gt-tum "${GT_ODOM_TUM}" --frame-id odom &
PIDS+=($!)

echo "Starting RViz2 with rviz/exp07_record.rviz..."
rviz2 -d "${REPO_ROOT}/rviz/exp07_record.rviz" &
PIDS+=($!)

echo "Waiting 4 seconds for RViz2 to initialize..."
sleep 4
echo "Starting playback of ${BAG_DIR} at ${PLAY_RATE}x..."
ros2 bag play "${BAG_DIR}" --topics /hesai/pandar --rate "${PLAY_RATE}"
echo "Bag playback finished. Press Ctrl+C to close RViz2."
wait

