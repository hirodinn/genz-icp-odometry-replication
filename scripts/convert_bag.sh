#!/usr/bin/env bash
set -euo pipefail

# Convert Hilti'22 ROS 1 exp07_long_corridor.bag to ROS 2 sqlite3 bag (.db3)
# and inspect topic names, message types, QoS, frame_id, PointCloud2 fields, and timestamps.

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DATASET_DIR="${DATASET_DIR:-$HOME/datasets/hilti22}"
SRC_BAG="${DATASET_DIR}/exp07_long_corridor.bag"
DST_DIR="${DATASET_DIR}/exp07_long_corridor_ros2"
REPORT_FILE="${REPO_ROOT}/docs/bag_inspection.txt"

if [[ ! -f "${SRC_BAG}" ]]; then
  echo "ERROR: ROS 1 bag not found at ${SRC_BAG}" >&2
  exit 1
fi

if [[ -d "${DST_DIR}" ]]; then
  echo "ROS 2 bag already exists at ${DST_DIR}; skipping conversion."
else
  "${REPO_ROOT}/.venv/bin/rosbags-convert" \
    --src "${SRC_BAG}" \
    --dst "${DST_DIR}" \
    --include-topic /hesai/pandar \
    --include-topic /alphasense/imu
fi

echo "=== ROS 2 BAG INFO ===" | tee "${REPORT_FILE}"
set +u
source /opt/ros/jazzy/setup.bash
set -u
ros2 bag info "${DST_DIR}" | tee -a "${REPORT_FILE}"

echo "" | tee -a "${REPORT_FILE}"
echo "=== FIRST /hesai/pandar MESSAGE INSPECTION ===" | tee -a "${REPORT_FILE}"
"${REPO_ROOT}/.venv/bin/python" - "${DST_DIR}" <<'PY' | tee -a "${REPORT_FILE}"
import sys
from pathlib import Path
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

bag_dir = Path(sys.argv[1])
ts = get_typestore(Stores.ROS2_JAZZY)
with Reader(bag_dir) as reader:
    print("Topics:")
    for c in reader.connections:
        print(f"  {c.topic} | type={c.msgtype} | count={c.msgcount} | ext={c.ext}")
    lidar_conns = [c for c in reader.connections if c.topic == "/hesai/pandar"]
    if not lidar_conns:
        print("ERROR: /hesai/pandar not found!")
        sys.exit(1)
    first_stamp = None
    last_stamp = None
    count = 0
    dts = []
    for conn, t_ns, raw in reader.messages(connections=lidar_conns):
        msg = ts.deserialize_cdr(raw, conn.msgtype)
        h_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if count == 0:
            print(f"First frame header.frame_id: {msg.header.frame_id!r}")
            print(f"First frame header.stamp:    {msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d} ({h_ns/1e9:.9f} s)")
            print(f"First frame bag t_ns:        {t_ns/1e9:.9f} s (bag - header = {(t_ns-h_ns)/1e6:.3f} ms)")
            print(f"Dimensions: width={msg.width}, height={msg.height}, point_step={msg.point_step}, row_step={msg.row_step}, is_dense={msg.is_dense}, is_bigendian={msg.is_bigendian}")
            print("Fields:")
            for f in msg.fields:
                print(f"  name={f.name!r}, offset={f.offset}, datatype={f.datatype}, count={f.count}")
            first_stamp = h_ns
        else:
            dts.append((h_ns - last_stamp) / 1e6)
        last_stamp = h_ns
        count += 1
    dur = (last_stamp - first_stamp) / 1e9
    dts_sorted = sorted(dts)
    print(f"Total /hesai/pandar scans: {count}")
    print(f"Header stamp range: {first_stamp/1e9:.6f} -> {last_stamp/1e9:.6f} s (duration: {dur:.3f} s)")
    print(f"Inter-frame dt (ms): min={dts_sorted[0]:.2f}, median={dts_sorted[len(dts_sorted)//2]:.2f}, max={dts_sorted[-1]:.2f}")
    print(f"Mean scan rate: {(count-1)/dur:.3f} Hz")
    print(f"Negative/zero dt count: {sum(1 for d in dts if d <= 0)}")
PY

echo "Saved inspection to ${REPORT_FILE}"

