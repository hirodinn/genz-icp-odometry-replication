#!/usr/bin/env bash
set -euo pipefail


REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATASET_DIR="${DATASET_DIR:-$HOME/datasets/hilti22}"
BAG_DIR="${DATASET_DIR}/exp07_long_corridor_ros2"
GT_ODOM_TUM="${REPO_ROOT}/results/baseline/gt_in_odom.tum"
CONFIG_YAML="${1:-${REPO_ROOT}/config/exp07_baseline.yaml}"
PLAY_RATE="${2:-1.0}"
OUT_VIDEO="${3:-${REPO_ROOT}/results/demo_exp07.mp4}"
SCREENSHOT="${REPO_ROOT}/results/rviz_screenshot.png"
FRAMES_DIR="${REPO_ROOT}/results/video_frames"

XVFB_DISP=":99"
SCREEN_W=1920
SCREEN_H=1080
FPS=15

mkdir -p "$(dirname "${OUT_VIDEO}")" "${FRAMES_DIR}"

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "ERROR: ROS 2 bag not found at ${BAG_DIR}" >&2
  exit 1
fi
if [[ ! -f "${GT_ODOM_TUM}" ]]; then
  echo "ERROR: ${GT_ODOM_TUM} not found." >&2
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
  sleep 2
  for p in "${PIDS[@]}"; do
    kill -TERM "$p" 2>/dev/null || true
  done
  sleep 1
  for p in "${PIDS[@]}"; do
    kill -9 "$p" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

echo "Starting Xvfb on ${XVFB_DISP} (${SCREEN_W}x${SCREEN_H}x24)..."
Xvfb "${XVFB_DISP}" -screen 0 "${SCREEN_W}x${SCREEN_H}x24" -nolisten tcp >/tmp/xvfb_99.log 2>&1 &
XVFB_PID=$!
PIDS+=("${XVFB_PID}")
export DISPLAY="${XVFB_DISP}"
export LIBGL_ALWAYS_SOFTWARE=1
export QT_X11_NO_MITSHM=1
sleep 1.5

OPENBOX_RC="/tmp/openbox_demo_rc.xml"
cat > "${OPENBOX_RC}" <<'XML'
<?xml version="1.0" encoding="UTF-8"?>
<openbox_config xmlns="http://openbox.org/3.4/rc">
  <applications>
    <application title="GenZ-ICP Live Terminal">
      <decor>yes</decor>
      <position force="yes"><x>12</x><y>20</y></position>
      <size><width>710</width><height>1015</height></size>
    </application>
    <application class="rviz2">
      <decor>yes</decor>
      <position force="yes"><x>735</x><y>20</y></position>
      <size><width>1170</width><height>1015</height></size>
    </application>
  </applications>
</openbox_config>
XML

echo "Starting openbox window manager..."
openbox --config-file "${OPENBOX_RC}" >/tmp/openbox_99.log 2>&1 &
PIDS+=($!)
sleep 1

TERM_SCRIPT="/tmp/genz_demo_runner.sh"
DONE_FLAG="/tmp/genz_demo_done"
rm -f "${DONE_FLAG}"
cat > "${TERM_SCRIPT}" <<EOF
set +u
source /opt/ros/jazzy/setup.bash
source "${REPO_ROOT}/ws/install/setup.bash"
export DISPLAY="${XVFB_DISP}"
export LIBGL_ALWAYS_SOFTWARE=1

echo "================================================================"
echo " GenZ-ICP Replication — Hilti'22 exp07_long_corridor (ROS 2)"
echo " Student: Hire Bikila (UGR/8021/16) | Combination 9"
echo " Config:  config/exp07_baseline.yaml (voxel_size=0.2 m)"
echo " Topic:   /hesai/pandar | Rate: ${PLAY_RATE}x"
echo "================================================================"
echo ""

echo "[1/3] Launching GenZ-ICP odometry_node (visualize:=true)..."
"${REPO_ROOT}/ws/install/genz_icp/lib/genz_icp/odometry_node" --ros-args \
  -p odom_frame:=odom \
  -p publish_odom_tf:=true \
  -p visualize:=true \
  -p config_file:="$(realpath "${CONFIG_YAML}")" \
  -r pointcloud_topic:=/hesai/pandar &
NODE_PID=\$!
sleep 2

echo "[2/3] Publishing 6 GT Total Station prisms on /gt/path & /gt/markers..."
"${REPO_ROOT}/.venv/bin/python" "${REPO_ROOT}/scripts/publish_gt_rviz.py" \
  --gt-tum "${GT_ODOM_TUM}" --frame-id odom >/tmp/gt_pub_demo.log 2>&1 &
GT_PID=\$!
sleep 2

echo "[3/3] Playing exp07_long_corridor_ros2 (/hesai/pandar) at ${PLAY_RATE}x..."
ros2 bag play "${BAG_DIR}" --topics /hesai/pandar --rate "${PLAY_RATE}"
echo ""
echo "=== Playback complete! Holding final view for 5 seconds ==="
sleep 5
kill -SIGINT "\${NODE_PID}" "\${GT_PID}" 2>/dev/null || true
sleep 1
touch "${DONE_FLAG}"
EOF
chmod +x "${TERM_SCRIPT}"

echo "Starting RViz2..."
rviz2 -d "${REPO_ROOT}/rviz/exp07_record.rviz" >/tmp/rviz_demo.log 2>&1 &
RVIZ_PID=$!
PIDS+=("${RVIZ_PID}")

echo "Starting ffmpeg x11grab -> ${OUT_VIDEO}..."
ffmpeg -y -f x11grab -video_size "${SCREEN_W}x${SCREEN_H}" -framerate "${FPS}" \
  -i "${XVFB_DISP}.0" \
  -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p \
  "${OUT_VIDEO}" >/tmp/ffmpeg_demo.log 2>&1 &
FFMPEG_PID=$!
sleep 1

echo "Starting visible xterm running live GenZ-ICP launch + bag playback..."
xterm -title "GenZ-ICP Live Terminal" -geometry 86x52+12+20 \
  -fa monospace -fs 10 -bg "#0d1117" -fg "#e6edf3" \
  -e bash -c "'${TERM_SCRIPT}' 2>&1 | tee /tmp/demo_runner.log" >/tmp/xterm_demo.log 2>&1 &
XTERM_PID=$!
PIDS+=("${XTERM_PID}")

for _ in $(seq 1 240); do
  if [[ -f "${DONE_FLAG}" ]]; then
    break
  fi
  sleep 1
done
sleep 2

echo "Stopping ffmpeg cleanly..."
kill -SIGINT "${FFMPEG_PID}" 2>/dev/null || true
wait "${FFMPEG_PID}" 2>/dev/null || true

cleanup
trap - EXIT

echo "=== Verifying video with ffprobe ==="
ffprobe -v error -show_entries format=duration,size,bit_rate -show_entries stream=codec_name,width,height,r_frame_rate,pix_fmt -of default=noprint_wrappers=1 "${OUT_VIDEO}"

echo "=== Extracting frames & final screenshot ==="
rm -f "${FRAMES_DIR}"/frame_*.png
ffmpeg -y -v error -i "${OUT_VIDEO}" -vf "fps=1/25" "${FRAMES_DIR}/frame_%02d.png"
DUR="$(ffprobe -v error -show_entries format=duration -of default=noprint_wrappers=1:nokey=1 "${OUT_VIDEO}")"
SS_TIME="$(python3 -c "print(max(0.0, float('${DUR}') - 6.0))")"
ffmpeg -y -v error -ss "${SS_TIME}" -i "${OUT_VIDEO}" -frames:v 1 "${SCREENSHOT}"
ls -lh "${OUT_VIDEO}" "${SCREENSHOT}" "${FRAMES_DIR}"/
echo "Done!"
