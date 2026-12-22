#!/usr/bin/env python3
"""Publish ground truth Total Station prism positions as RViz Path + Markers in odom frame."""

import argparse
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


def load_tum(path: Path):
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        rows.append([float(v) for v in s.split()[:8]])
    return rows


class GTPublisher(Node):
    def __init__(self, gt_tum_path: Path, frame_id: str) -> None:
        super().__init__("gt_publisher")
        rows = load_tum(gt_tum_path)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.path_pub = self.create_publisher(NavPath, "/gt/path", qos)
        self.marker_pub = self.create_publisher(MarkerArray, "/gt/markers", qos)
        self.rows = rows
        self.frame_id = frame_id
        self.timer = self.create_timer(1.0, self.publish)
        self.publish()

    def publish(self) -> None:
        now = self.get_clock().now().to_msg()
        path = NavPath()
        path.header.frame_id = self.frame_id
        path.header.stamp = now

        ma = MarkerArray()
        for i, r in enumerate(self.rows):
            ps = PoseStamped()
            ps.header.frame_id = self.frame_id
            ps.header.stamp = now
            ps.pose.position.x = r[1]
            ps.pose.position.y = r[2]
            ps.pose.position.z = r[3]
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)

            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = now
            m.ns = "gt_prisms"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position = ps.pose.position
            m.pose.orientation.w = 1.0
            m.scale.x = 0.8
            m.scale.y = 0.8
            m.scale.z = 0.8
            m.color.r = 1.0
            m.color.g = 0.35
            m.color.b = 0.0
            m.color.a = 1.0
            ma.markers.append(m)

            txt = Marker()
            txt.header.frame_id = self.frame_id
            txt.header.stamp = now
            txt.ns = "gt_labels"
            txt.id = 100 + i
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position = Point(x=r[1], y=r[2], z=r[3] + 1.2)
            txt.pose.orientation.w = 1.0
            txt.scale.z = 1.0
            txt.color.r = 1.0
            txt.color.g = 0.85
            txt.color.b = 0.2
            txt.color.a = 1.0
            txt.text = f"GT P{i}"
            ma.markers.append(txt)

        self.path_pub.publish(path)
        self.marker_pub.publish(ma)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--gt-tum", required=True)
    parser.add_argument("--frame-id", default="odom")
    args = parser.parse_args()
    rclpy.init()
    node = GTPublisher(Path(args.gt_tum), args.frame_id)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

