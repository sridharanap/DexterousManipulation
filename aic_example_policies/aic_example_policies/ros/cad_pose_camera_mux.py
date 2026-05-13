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

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String


class CadPoseCameraMuxNode(Node):
    """Cycle camera feeds into one CAD-pose input stream and lock when found."""

    def __init__(self):
        super().__init__("cad_pose_camera_mux")

        self.camera_names = list(
            self.declare_parameter("camera_names", ["center", "left", "right"]).value
        )
        self.image_topics = list(
            self.declare_parameter(
                "image_topics",
                [
                    "/center_camera/image",
                    "/left_camera/image",
                    "/right_camera/image",
                ],
            ).value
        )
        self.camera_info_topics = list(
            self.declare_parameter(
                "camera_info_topics",
                [
                    "/center_camera/camera_info",
                    "/left_camera/camera_info",
                    "/right_camera/camera_info",
                ],
            ).value
        )
        self.output_image_topic = self.declare_parameter(
            "output_image_topic", "/cad_pose_mux/image"
        ).value
        self.output_camera_info_topic = self.declare_parameter(
            "output_camera_info_topic", "/cad_pose_mux/camera_info"
        ).value
        self.target_visible_topic = self.declare_parameter(
            "target_visible_topic", "/cad_pose/target_visible"
        ).value
        self.selected_camera_topic = self.declare_parameter(
            "selected_camera_topic", "/cad_pose_mux/selected_camera"
        ).value
        self.switch_rate_hz = float(
            self.declare_parameter("switch_rate_hz", 60.0).value
        )

        if not (
            len(self.camera_names)
            == len(self.image_topics)
            == len(self.camera_info_topics)
        ):
            raise ValueError(
                "camera_names, image_topics, and camera_info_topics must have the same length"
            )
        if not self.camera_names:
            raise ValueError("At least one camera must be configured")
        if self.switch_rate_hz <= 0.0:
            raise ValueError("switch_rate_hz must be greater than zero")

        self.latest_images = [None] * len(self.camera_names)
        self.latest_camera_infos = [None] * len(self.camera_names)
        self.active_index = 0
        self.locked = False
        self.last_published_index = None

        self.image_pub = self.create_publisher(Image, self.output_image_topic, 10)
        self.camera_info_pub = self.create_publisher(
            CameraInfo, self.output_camera_info_topic, 10
        )
        self.selected_camera_pub = self.create_publisher(
            String, self.selected_camera_topic, 10
        )

        for index, (image_topic, camera_info_topic) in enumerate(
            zip(self.image_topics, self.camera_info_topics)
        ):
            self.create_subscription(
                Image,
                image_topic,
                lambda msg, i=index: self.image_callback(i, msg),
                10,
            )
            self.create_subscription(
                CameraInfo,
                camera_info_topic,
                lambda msg, i=index: self.camera_info_callback(i, msg),
                10,
            )

        self.create_subscription(
            Bool, self.target_visible_topic, self.target_visible_callback, 10
        )
        self.timer = self.create_timer(1.0 / self.switch_rate_hz, self.publish_next)

        self.get_logger().info(
            f"Cycling {self.camera_names} at {self.switch_rate_hz:.1f} Hz into "
            f"{self.output_image_topic} and {self.output_camera_info_topic}"
        )

    def image_callback(self, index: int, msg: Image):
        self.latest_images[index] = msg

    def camera_info_callback(self, index: int, msg: CameraInfo):
        self.latest_camera_infos[index] = msg

    def target_visible_callback(self, msg: Bool):
        if msg.data and not self.locked:
            if self.last_published_index is not None:
                self.active_index = self.last_published_index
            self.locked = True
            self.get_logger().info(
                f"Locking CAD pose input to {self.camera_names[self.active_index]} camera"
            )
        elif not msg.data and self.locked:
            self.locked = False
            self.get_logger().info("Unlocking CAD pose input; resuming camera search")

    def publish_next(self):
        for _ in range(len(self.camera_names)):
            image = self.latest_images[self.active_index]
            camera_info = self.latest_camera_infos[self.active_index]
            if image is not None and camera_info is not None:
                self.image_pub.publish(image)
                self.camera_info_pub.publish(camera_info)

                selected_camera = String()
                selected_camera.data = self.camera_names[self.active_index]
                self.selected_camera_pub.publish(selected_camera)
                self.last_published_index = self.active_index

                if not self.locked:
                    self.active_index = (self.active_index + 1) % len(self.camera_names)
                return

            if self.locked:
                return
            self.active_index = (self.active_index + 1) % len(self.camera_names)

        self.get_logger().warn(
            "Waiting for image and camera_info from at least one configured camera",
            throttle_duration_sec=2.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = CadPoseCameraMuxNode()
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
