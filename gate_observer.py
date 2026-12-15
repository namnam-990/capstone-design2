#!/usr/bin/env python3
"""Publish a camera gate observation: x=bearing [rad], y=valid, z=pixel span."""
import argparse
import math
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class GateObserver(Node):
    def __init__(self, perception):
        super().__init__("tp_gate_observer")
        self.perception = perception
        self.bridge = perception.CvBridge()
        self.intrinsics = None
        self.previous = None
        self.last_frame = -math.inf
        self.pub = self.create_publisher(Vector3, "/tp/gate_observation", 5)
        self.create_subscription(CameraInfo, perception.CAM_INFO, self.info, perception.SENSOR_QOS)
        self.create_subscription(Image, perception.CAM_IMAGE, self.image, perception.SENSOR_QOS)

    def info(self, msg):
        if msg.k[0] > 0:
            self.intrinsics = (float(msg.k[0]), float(msg.k[2]))

    def image(self, msg):
        if self.intrinsics is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_frame < 0.09:
            return
        self.last_frame = now
        fx, cx = self.intrinsics
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        reds = self.perception.find_blobs(bgr, "빨강", 30, top=5)
        greens = self.perception.find_blobs(bgr, "초록", 30, top=5)
        candidates = []
        for red in reds:
            for green in greens:
                span = red["u"] - green["u"]
                if span < 18 or abs(red["v"] - green["v"]) > max(30, span * 0.22):
                    continue
                red_area, green_area = red["면적"], green["면적"]
                ratio = min(red_area, green_area) / max(red_area, green_area)
                if ratio < 0.28:
                    continue
                angles = [math.atan2(blob["u"] - cx, fx) for blob in (red, green)]
                bearing = sum(angles) / 2
                # Prefer similarly sized paired marks, then nearby and forward pairs.
                score = math.sqrt(red_area * green_area) * ratio / (1 + 2 * abs(bearing))
                candidates.append((score, bearing, span))
        out = Vector3()
        if candidates:
            _, bearing, span = max(candidates)
            if self.previous is not None and abs(bearing - self.previous) < 0.22:
                bearing = 0.5 * self.previous + 0.5 * bearing
            self.previous = bearing
            out.x, out.y, out.z = bearing, 1.0, float(span)
        else:
            self.previous = None
        self.pub.publish(out)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("examples", type=Path, help="TP_vrx_lite folder")
    args = parser.parse_args()
    sys.path.insert(0, str(args.examples.resolve()))
    import tp_percep

    rclpy.init()
    node = GateObserver(tp_percep)
    node.get_logger().info("Gate camera observer ready")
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
