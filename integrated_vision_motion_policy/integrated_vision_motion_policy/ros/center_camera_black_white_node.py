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
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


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


def mono_to_image_msg(image: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = image.shape[:2]
    msg.encoding = "mono8"
    msg.is_bigendian = False
    msg.step = msg.width
    msg.data = np.ascontiguousarray(image).tobytes()
    return msg


class CenterCameraBlackWhiteNode(Node):
    """Publish a black-and-white version of the center camera image."""

    def __init__(self):
        super().__init__("center_camera_black_white_node")

        self.image_topic = self.declare_parameter(
            "image_topic", "/center_camera/image"
        ).value
        self.camera_info_topic = self.declare_parameter(
            "camera_info_topic", "/center_camera/camera_info"
        ).value
        self.output_image_topic = self.declare_parameter(
            "output_image_topic", "/center_camera/black_white/image"
        ).value
        self.output_camera_info_topic = self.declare_parameter(
            "output_camera_info_topic", "/center_camera/black_white/camera_info"
        ).value
        # Tune this value to change the filter strength.
        # 0.60 means >=60% white becomes pure white, and >=60% dark becomes pure black.
        # For 40%, change this default to 0.40 or launch with:
        #   -p percent_threshold:=0.40
        self.percent_threshold = float(
            self.declare_parameter("percent_threshold", 0.60).value
        )
        self.invert = bool(self.declare_parameter("invert", False).value)

        if not 0.0 <= self.percent_threshold <= 1.0:
            raise ValueError("percent_threshold must be between 0.0 and 1.0")

        self.image_pub = self.create_publisher(Image, self.output_image_topic, 10)
        self.camera_info_pub = self.create_publisher(
            CameraInfo, self.output_camera_info_topic, 10
        )
        self.create_subscription(
            Image, self.image_topic, self.image_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"Converting {self.image_topic} to black/white on {self.output_image_topic}"
        )

    def image_callback(self, msg: Image):
        try:
            gray = image_msg_to_gray(msg)
        except ValueError as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=2.0)
            return

        white_cutoff = int(round(255.0 * self.percent_threshold))
        dark_cutoff = int(round(255.0 * (1.0 - self.percent_threshold)))
        black_white = np.where(gray >= 128, 255, 0).astype(np.uint8)
        black_white[gray >= white_cutoff] = 255
        black_white[gray <= dark_cutoff] = 0

        if self.invert:
            black_white = 255 - black_white
        self.image_pub.publish(mono_to_image_msg(black_white, msg.header))

    def camera_info_callback(self, msg: CameraInfo):
        self.camera_info_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CenterCameraBlackWhiteNode()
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
