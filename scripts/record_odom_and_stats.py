#!/usr/bin/env python3
"""Record GenZ-ICP odometry in TUM format plus per-frame latency, CPU, and RAM."""

import argparse
import csv
import os
import signal
import sys
import threading
import time
from pathlib import Path

import psutil
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


class OdomStatsRecorder(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("odom_stats_recorder")
        self.args = args
        self.out_dir = Path(args.out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)

        self.tum_path = self.out_dir / "traj_est_lidar.tum"
        self.metrics_path = self.out_dir / "frame_metrics.csv"
        self.summary_path = self.out_dir / "run_stats.txt"

        self.lock = threading.Lock()
        self.lidar_recv_wall = {}  # stamp_ns -> wall_time
        self.lidar_count = 0
        self.odom_count = 0
        self.latencies_ms = []
        self.cpu_samples = []
        self.rss_samples_mb = []
        self.last_odom_wall = None
        self.first_odom_wall = None
        self.start_wall = time.monotonic()

        self.target_proc = None
        if args.pid > 0:
            try:
                self.target_proc = psutil.Process(args.pid)
                self.target_proc.cpu_percent(interval=None)  # prime
            except psutil.NoSuchProcess:
                self.get_logger().warn(f"PID {args.pid} not found; will monitor by name 'odometry_node'")

        self.tum_file = open(self.tum_path, "w", encoding="utf-8")
        self.metrics_file = open(self.metrics_path, "w", newline="", encoding="utf-8")
        self.metrics_writer = csv.writer(self.metrics_file)
        self.metrics_writer.writerow(
            ["frame_idx", "stamp_s", "wall_elapsed_s", "latency_ms", "cpu_pct_single_core_eq", "rss_mb"]
        )

        # Match OdometryServer QoS: Reliable for lidar input (check bag), BestEffort/Volatile compatible for odom
        lidar_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        odom_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.lidar_sub = self.create_subscription(PointCloud2, args.lidar_topic, self._lidar_cb, lidar_qos)
        self.odom_sub = self.create_subscription(Odometry, args.odom_topic, self._odom_cb, odom_qos)
        self.timer = self.create_timer(0.25, self._sample_proc)

        self.get_logger().info(
            f"Recording {args.odom_topic} -> {self.tum_path} (monitoring {args.lidar_topic})"
        )

    def _find_proc(self):
        if self.target_proc is not None and self.target_proc.is_running():
            return self.target_proc
        for p in psutil.process_iter(["pid", "name", "cmdline"]):
            try:
                cmd = " ".join(p.info.get("cmdline") or [])
                if "odometry_node" in cmd and "record_odom_and_stats" not in cmd:
                    p.cpu_percent(interval=None)
                    self.target_proc = p
                    return p
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        return None

    def _stamp_ns(self, msg) -> int:
        return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)

    def _lidar_cb(self, msg: PointCloud2) -> None:
        now = time.monotonic()
        st = self._stamp_ns(msg)
        with self.lock:
            self.lidar_recv_wall[st] = now
            self.lidar_count += 1

    def _sample_proc(self) -> None:
        p = self._find_proc()
        if p is None:
            return
        try:
            cpu = p.cpu_percent(interval=None)
            rss_mb = p.memory_info().rss / (1024.0 * 1024.0)
            with self.lock:
                self.cpu_samples.append(cpu)
                self.rss_samples_mb.append(rss_mb)
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            pass

    def _odom_cb(self, msg: Odometry) -> None:
        now = time.monotonic()
        st_ns = self._stamp_ns(msg)
        st_s = st_ns / 1e9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        with self.lock:
            t_in = self.lidar_recv_wall.pop(st_ns, None)
            latency_ms = (now - t_in) * 1000.0 if t_in is not None else float("nan")
            if t_in is not None:
                self.latencies_ms.append(latency_ms)
            cpu = self.cpu_samples[-1] if self.cpu_samples else float("nan")
            rss = self.rss_samples_mb[-1] if self.rss_samples_mb else float("nan")

            if self.first_odom_wall is None:
                self.first_odom_wall = now
            self.last_odom_wall = now

            self.tum_file.write(
                f"{st_s:.9f} {p.x:.9f} {p.y:.9f} {p.z:.9f} "
                f"{q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n"
            )
            self.metrics_writer.writerow(
                [
                    self.odom_count,
                    f"{st_s:.9f}",
                    f"{now - self.start_wall:.4f}",
                    f"{latency_ms:.3f}" if t_in is not None else "",
                    f"{cpu:.2f}" if cpu == cpu else "",
                    f"{rss:.2f}" if rss == rss else "",
                ]
            )
            self.odom_count += 1
            if self.odom_count % 200 == 0:
                self.tum_file.flush()
                self.metrics_file.flush()
                self.get_logger().info(
                    f"odom={self.odom_count} lidar={self.lidar_count} "
                    f"last_lat={latency_ms:.1f}ms cpu={cpu:.1f}% rss={rss:.1f}MB"
                )

    def write_summary(self) -> None:
        import statistics

        self.tum_file.flush()
        self.metrics_file.flush()
        self.tum_file.close()
        self.metrics_file.close()

        dropped = max(0, self.lidar_count - self.odom_count)
        wall_dur = (
            (self.last_odom_wall - self.first_odom_wall)
            if (self.first_odom_wall is not None and self.last_odom_wall is not None)
            else 0.0
        )

        lines = [
            f"lidar_msgs_seen: {self.lidar_count}",
            f"odom_msgs_saved: {self.odom_count}",
            f"approx_dropped: {dropped}",
            f"wall_duration_s: {wall_dur:.3f}",
        ]
        if self.latencies_ms:
            s = sorted(self.latencies_ms)
            p95 = s[min(len(s) - 1, int(0.95 * len(s)))]
            lines += [
                f"latency_samples: {len(s)}",
                f"latency_mean_ms: {statistics.mean(s):.3f}",
                f"latency_median_ms: {statistics.median(s):.3f}",
                f"latency_p95_ms: {p95:.3f}",
                f"latency_max_ms: {s[-1]:.3f}",
                f"latency_min_ms: {s[0]:.3f}",
            ]
        if self.cpu_samples:
            # Drop first sample if zero from priming
            cs = self.cpu_samples[1:] if len(self.cpu_samples) > 2 else self.cpu_samples
            lines += [
                f"cpu_mean_pct: {statistics.mean(cs):.2f}",
                f"cpu_max_pct: {max(cs):.2f}",
                f"cpu_samples: {len(cs)}",
            ]
        if self.rss_samples_mb:
            lines += [
                f"rss_mean_mb: {statistics.mean(self.rss_samples_mb):.2f}",
                f"rss_max_mb: {max(self.rss_samples_mb):.2f}",
                f"rss_samples: {len(self.rss_samples_mb)}",
            ]
        text = "\n".join(lines) + "\n"
        self.summary_path.write_text(text, encoding="utf-8")
        print("\n=== RUN STATS ===")
        print(text, end="")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--lidar-topic", default="/hesai/pandar")
    parser.add_argument("--odom-topic", default="/genz/odometry")
    parser.add_argument("--pid", type=int, default=-1)
    parser.add_argument("--idle-timeout", type=float, default=6.0)
    args = parser.parse_args()

    rclpy.init()
    node = OdomStatsRecorder(args)

    stop_flag = {"stop": False}

    def _handle(sig, frame):
        stop_flag["stop"] = True

    signal.signal(signal.SIGINT, _handle)
    signal.signal(signal.SIGTERM, _handle)

    try:
        while rclpy.ok() and not stop_flag["stop"]:
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.odom_count > 0 and node.last_odom_wall is not None:
                if (time.monotonic() - node.last_odom_wall) > args.idle_timeout:
                    node.get_logger().info("Idle timeout reached after odometry stopped; finishing.")
                    break
    finally:
        node.write_summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

