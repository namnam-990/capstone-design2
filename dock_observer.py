#!/usr/bin/env python3
"""Publish simultaneous placard bearings from camera; use lidar to confirm the dock face."""
import argparse
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2

from gate_observer import GateObserver


class DockObserver(GateObserver):
    marks = (("파랑", "네모"), ("초록", "원형"), ("빨강", "삼각형"))

    def __init__(self, perception):
        super().__init__(perception)
        self.dock_pub = self.create_publisher(Vector3, "/tp/dock_placards", 5)
        self.create_subscription(PointCloud2, perception.LIDAR_POINTS,
                                 self.cloud, perception.SENSOR_QOS)
        self.dock_seen_at = -math.inf
        self.last_cloud = -math.inf
        self.last_image = -math.inf
        self.previous_marks = None

    def cloud(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_cloud < 0.13:
            return
        self.last_cloud = now
        points = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        # Look for multiple returns ahead, spread sideways like a dock wall.
        keep = (points["x"] > 5) & (points["x"] < 22) & (abs(points["y"]) < 11)
        y = points["y"][keep]
        if len(y) >= 12 and np.ptp(y) >= 3.0:
            self.dock_seen_at = now

    def image(self, msg):
        super().image(msg)
        if self.intrinsics is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_image < 0.10:
            return
        self.last_image = now
        bearings = [-10.0] * 3
        if now - self.dock_seen_at < 0.7:
            bearings = self.read_placards(msg)
        self.dock_pub.publish(Vector3(x=bearings[0], y=bearings[1], z=bearings[2]))
        present = tuple(value > -2 for value in bearings)
        if present != self.previous_marks:
            if any(present):
                text = ", ".join(f"{key[0]} {key[1]} {math.degrees(angle):+.1f} deg"
                                 for key, angle in zip(self.marks, bearings) if angle > -2)
                self.get_logger().info(text)
            self.previous_marks = present

    def read_placards(self, msg):
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = bgr.shape[:2]
        # The Haeyang placards sit above the 2 m wall. Restrict the band so that
        # the coloured buoys and reflected water below the boards are excluded.
        band = bgr[int(h * 0.12):int(h * 0.53)]
        fx, cx = self.intrinsics
        bearings = []
        for color, shape in self.marks:
            filtered = []
            for blob in self.perception.find_blobs(band, color, 64, top=8):
                width, height = blob["w"], blob["h"]
                if not 0.55 <= width / max(1, height) <= 1.5:
                    continue
                if width > w * 0.16 or blob["면적"] > band.shape[0] * w * 0.03:
                    continue
                if self.perception.shape_of(blob) == shape:
                    filtered.append(blob)
            if not filtered:
                bearings.append(-10.0)
                continue
            best = max(filtered, key=lambda blob: blob["면적"])
            bearings.append(math.atan2(best["u"] - cx, fx))
        return bearings


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("examples", type=Path, help="TP_vrx_lite folder")
    args = parser.parse_args()
    sys.path.insert(0, str(args.examples.resolve()))
    import tp_percep

    rclpy.init()
    node = DockObserver(tp_percep)
    node.get_logger().info("Gate and dock perception ready")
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
