#!/usr/bin/env python3

#
#  Copyright (C) 2026 Intrinsic Innovation LLC
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.
#

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray, String


def image_msg_to_gray(msg: Image) -> np.ndarray:
    channels_by_encoding = {
        "bgr8": 3,
        "rgb8": 3,
        "bgra8": 4,
        "rgba8": 4,
        "mono8": 1,
    }
    if msg.encoding not in channels_by_encoding:
        raise ValueError(f"Unsupported image encoding: {msg.encoding}")

    channels = channels_by_encoding[msg.encoding]
    if channels == 1:
        return np.ndarray((msg.height, msg.width), dtype=np.uint8, buffer=msg.data)

    image = np.ndarray((msg.height, msg.width, channels), dtype=np.uint8, buffer=msg.data)
    rgb = image[:, :, :3].astype(np.float32)
    if msg.encoding in ("bgr8", "bgra8"):
        blue = rgb[:, :, 0]
        green = rgb[:, :, 1]
        red = rgb[:, :, 2]
    else:
        red = rgb[:, :, 0]
        green = rgb[:, :, 1]
        blue = rgb[:, :, 2]
    return (0.299 * red + 0.587 * green + 0.114 * blue).astype(np.uint8)


class CenterCameraQuadrantDirectionNode(Node):
    """Publish search direction from dark-pixel density in four image quadrants."""

    def __init__(self):
        super().__init__("center_camera_quadrant_direction")

        self.image_topic = self.declare_parameter(
            "image_topic", "/center_camera/black_white/image"
        ).value
        self.direction_topic = self.declare_parameter(
            "direction_topic", "/center_camera/quadrant_direction"
        ).value
        self.ratios_topic = self.declare_parameter(
            "ratios_topic", "/center_camera/quadrant_dark_ratios"
        ).value
        self.frame_ratios_topic = self.declare_parameter(
            "frame_ratios_topic", "/center_camera/frame_dark_white_ratios"
        ).value
        self.status_topic = self.declare_parameter(
            "status_topic", "/center_camera/quadrant_direction_status"
        ).value

        # Tune this if you want a larger/smaller origin dead zone.
        # 100 means a 100x100 pixel box around the image center is ignored.
        self.center_ignore_size = int(
            self.declare_parameter("center_ignore_size", 100).value
        )
        self.dark_threshold = int(self.declare_parameter("dark_threshold", 80).value)
        self.deadband = float(self.declare_parameter("deadband", 0.15).value)
        self.minimum_dark_ratio = float(
            self.declare_parameter("minimum_dark_ratio", 0.05).value
        )

        self.direction_pub = self.create_publisher(Vector3, self.direction_topic, 10)
        self.ratios_pub = self.create_publisher(Float64MultiArray, self.ratios_topic, 10)
        self.frame_ratios_pub = self.create_publisher(
            Float64MultiArray, self.frame_ratios_topic, 10
        )
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.create_subscription(
            Image, self.image_topic, self.image_callback, qos_profile_sensor_data
        )

        self.get_logger().info(
            f"Computing quadrant direction from {self.image_topic}; "
            f"publishing {self.direction_topic} and {self.ratios_topic}"
        )

    def image_callback(self, msg: Image):
        try:
            gray = image_msg_to_gray(msg)
        except ValueError as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=2.0)
            return

        q1, q2, q3, q4 = self.compute_quadrant_dark_ratios(gray)
        frame_dark_ratio = self.dark_ratio(gray)
        frame_white_ratio = 1.0 - frame_dark_ratio
        direction = self.compute_direction(q1, q2, q3, q4)

        ratios_msg = Float64MultiArray()
        ratios_msg.data = [q1, q2, q3, q4]
        self.ratios_pub.publish(ratios_msg)

        frame_ratios_msg = Float64MultiArray()
        frame_ratios_msg.data = [frame_dark_ratio, frame_white_ratio]
        self.frame_ratios_pub.publish(frame_ratios_msg)

        self.direction_pub.publish(direction)

        status_msg = String()
        status_msg.data = (
            f"Q1(+x,+y)={q1:.3f}, Q2(-x,+y)={q2:.3f}, "
            f"Q3(-x,-y)={q3:.3f}, Q4(+x,-y)={q4:.3f}; "
            f"frame_dark={frame_dark_ratio:.3f}, frame_white={frame_white_ratio:.3f}; "
            f"direction=({direction.x:.3f}, {direction.y:.3f}, {direction.z:.3f})"
        )
        self.status_pub.publish(status_msg)
        self.get_logger().info(status_msg.data, throttle_duration_sec=1.0)

    def compute_quadrant_dark_ratios(self, gray: np.ndarray):
        height, width = gray.shape[:2]
        center_x = width // 2
        center_y = height // 2
        half_ignore = max(0, self.center_ignore_size // 2)

        left_end = max(0, center_x - half_ignore)
        right_start = min(width, center_x + half_ignore)
        top_end = max(0, center_y - half_ignore)
        bottom_start = min(height, center_y + half_ignore)

        q1 = gray[:top_end, right_start:]
        q2 = gray[:top_end, :left_end]
        q3 = gray[bottom_start:, :left_end]
        q4 = gray[bottom_start:, right_start:]

        return tuple(self.dark_ratio(quadrant) for quadrant in (q1, q2, q3, q4))

    def dark_ratio(self, image_region: np.ndarray) -> float:
        if image_region.size == 0:
            return 0.0
        dark_pixels = np.count_nonzero(image_region <= self.dark_threshold)
        return float(dark_pixels) / float(image_region.size)

    def compute_direction(self, q1: float, q2: float, q3: float, q4: float) -> Vector3:
        if max(q1, q2, q3, q4) < self.minimum_dark_ratio:
            return Vector3(x=0.0, y=0.0, z=0.0)

        direction = Vector3()
        direction.x = (q1 + q4) - (q2 + q3)
        direction.y = (q1 + q2) - (q3 + q4)
        direction.z = 0.0

        if abs(direction.x) < self.deadband:
            direction.x = 0.0
        if abs(direction.y) < self.deadband:
            direction.y = 0.0

        norm = float(np.hypot(direction.x, direction.y))
        if norm > 1.0:
            direction.x /= norm
            direction.y /= norm
        return direction


def main(args=None):
    rclpy.init(args=args)
    node = CenterCameraQuadrantDirectionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
