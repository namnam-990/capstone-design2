#!/usr/bin/env python3
"""Publish camera bearings and directional LiDAR clearances for Simulink."""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float64

from dock_observer import DockObserver


class MissionObserver(DockObserver):
    def __init__(self, perception, timing=None):
        super().__init__(perception)
        self.search_pub = self.create_publisher(Vector3, "/tp/search_bearings", 5)
        self.clear_pub = self.create_publisher(Vector3, "/tp/clearance", 5)
        self.search_time = -math.inf
        self.search_previous = None
        self.timing = timing
        self.odom_time = None
        self.start_time = None
        self.goal_time = None
        self.stop_time = None
        if timing:
            self.save_course_clock()
            self.create_subscription(Odometry, "/wamv/sensors/position/ground_truth_odometry",
                                     self.course_clock, perception.SENSOR_QOS)
            self.create_subscription(Float64, "/wamv/thrusters/left/thrust",
                                     self.course_start, 5)

    def course_start(self, msg):
        if self.start_time is None and self.odom_time is not None and abs(msg.data) > 10:
            self.start_time = self.odom_time

    def course_clock(self, msg):
        stamp = msg.header.stamp
        self.odom_time = stamp.sec + stamp.nanosec * 1e-9
        if self.start_time is None or self.stop_time is not None:
            return
        pose = msg.pose.pose.position
        speed = msg.twist.twist.linear
        if self.goal_time is None and pose.x <= -70 and abs(pose.y + 39) < 3.5:
            self.goal_time = self.odom_time - self.start_time
            self.save_course_clock()
        if self.goal_time is not None and math.hypot(pose.x + 74, pose.y + 39) < 0.55:
            if math.hypot(speed.x, speed.y) < 0.24:
                self.stop_time = self.odom_time - self.start_time
                self.save_course_clock()

    def save_course_clock(self):
        result = {"world_goal_seconds": self.goal_time, "world_stop_seconds": self.stop_time}
        pending = self.timing.with_suffix(".tmp")
        pending.write_text(json.dumps(result, indent=2), encoding="utf-8")
        pending.replace(self.timing)

    def image(self, msg):
        super().image(msg)
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.intrinsics is None or now - self.search_time < 0.15:
            return
        self.search_time = now
        fx, cx = self.intrinsics
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = bgr.shape[:2]
        band = bgr[int(h * 0.28):int(h * 0.88)]
        bearings = []
        for color in ("빨강", "초록", "노랑"):
            blobs = self.perception.find_blobs(band, color, 150, top=8)
            near_center = [b for b in blobs if abs(b["u"] - cx) < 0.20 * w
                           and 0.22 < b["w"] / max(1, b["h"]) < 2.0]
            blob = max(near_center, key=lambda b: b["면적"], default=None)
            bearings.append(math.atan2(blob["u"] - cx, fx) if blob else -10.0)
        self.search_pub.publish(Vector3(x=bearings[0], y=bearings[1], z=bearings[2]))
        present = tuple(abs(b) < 0.25 for b in bearings)
        if present != self.search_previous:
            if any(present):
                self.get_logger().info(f"Search bearings [red, green, yellow] {bearings}")
            self.search_previous = present

    def cloud(self, msg):
        last = self.last_cloud
        super().cloud(msg)
        if last == self.last_cloud:
            return
        points = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        x, y, z = (points[key] for key in ("x", "y", "z"))
        solid = (z > -0.70) & (abs(z) < 2.0)

        def nearest(distance, strip):
            hits = distance[strip & solid & (distance > 1.1)]
            return float(np.percentile(hits, 10)) if len(hits) >= 5 else 20.0

        ahead = nearest(x, abs(y) < 1.4)
        right = nearest(-y, (x > -2.0) & (x < 2.7))
        left = nearest(y, (x > -2.0) & (x < 2.7))
        self.clear_pub.publish(Vector3(x=ahead, y=right, z=left))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("examples", type=Path, help="TP_vrx_lite folder")
    parser.add_argument("--timing", type=Path, help="record course time from Gazebo odometry")
    args = parser.parse_args()
    sys.path.insert(0, str(args.examples.resolve()))
    import tp_percep

    rclpy.init()
    observer = MissionObserver(tp_percep, args.timing)
    try:
        rclpy.spin(observer)
    except KeyboardInterrupt:
        pass
    finally:
        observer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
