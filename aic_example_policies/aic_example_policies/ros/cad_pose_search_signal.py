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

import re

import rclpy
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import Log
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String


MAGENTA_PIXELS_PATTERN = re.compile(r"magenta pixels=(\d+)")


class CadPoseSearchSignalNode(Node):
    """Convert cad_pose_node warnings into a controller-friendly search signal."""

    def __init__(self):
        super().__init__("cad_pose_search_signal")

        self.cad_pose_node_name = self.declare_parameter(
            "cad_pose_node_name", "cad_pose_node"
        ).value
        self.rosout_topic = self.declare_parameter("rosout_topic", "/rosout").value
        self.search_required_topic = self.declare_parameter(
            "search_required_topic", "/cad_pose/search_required"
        ).value
        self.pose_topic = self.declare_parameter("pose_topic", "/cad_pose/pose").value
        self.target_visible_topic = self.declare_parameter(
            "target_visible_topic", "/cad_pose/target_visible"
        ).value
        self.status_topic = self.declare_parameter(
            "status_topic", "/cad_pose/search_status"
        ).value
        self.magenta_pixel_threshold = self.declare_parameter(
            "magenta_pixel_threshold", 13000
        ).value
        self.publish_period_sec = self.declare_parameter(
            "publish_period_sec", 0.5
        ).value
        self.stale_timeout_sec = self.declare_parameter("stale_timeout_sec", 2.0).value

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.search_required_pub = self.create_publisher(
            Bool, self.search_required_topic, latched_qos
        )
        self.target_visible_pub = self.create_publisher(
            Bool, self.target_visible_topic, latched_qos
        )
        self.status_pub = self.create_publisher(String, self.status_topic, latched_qos)

        self.create_subscription(Log, self.rosout_topic, self.rosout_callback, 50)
        self.create_subscription(PoseStamped, self.pose_topic, self.pose_callback, 10)
        self.timer = self.create_timer(self.publish_period_sec, self.publish_state)

        self.search_required = True
        self.target_visible = False
        self.status = "SEARCHING: waiting for cad_pose_node warning"
        self.last_cad_pose_log_time = self.get_clock().now()

        self.get_logger().info(
            f"Watching {self.rosout_topic} for {self.cad_pose_node_name}; "
            f"also watching {self.pose_topic}; publishing {self.search_required_topic}, "
            f"{self.target_visible_topic}, and {self.status_topic}"
        )

    def rosout_callback(self, msg: Log):
        if msg.name != self.cad_pose_node_name:
            return
        if "CAD pose failed:" not in msg.msg:
            return

        match = MAGENTA_PIXELS_PATTERN.search(msg.msg)
        if match is None:
            return

        self.last_cad_pose_log_time = self.get_clock().now()
        magenta_pixels = int(match.group(1))
        target_visible = magenta_pixels >= self.magenta_pixel_threshold

        if target_visible:
            self.set_state(
                search_required=False,
                target_visible=True,
                status=(
                    "STOP_SEARCH: magenta region visible; "
                    f"magenta pixels={magenta_pixels}"
                ),
            )
        else:
            self.set_state(
                search_required=True,
                target_visible=False,
                status=(
                    "SEARCHING: task board outside camera view; "
                    f"magenta pixels={magenta_pixels}"
                ),
            )

    def pose_callback(self, _msg: PoseStamped):
        self.last_cad_pose_log_time = self.get_clock().now()
        self.set_state(
            search_required=False,
            target_visible=True,
            status="STOP_SEARCH: CAD pose matched",
        )

    def set_state(self, search_required: bool, target_visible: bool, status: str):
        changed = (
            search_required != self.search_required
            or target_visible != self.target_visible
            or status != self.status
        )
        self.search_required = search_required
        self.target_visible = target_visible
        self.status = status
        if changed:
            self.get_logger().info(status)
            self.publish_state()

    def publish_state(self):
        if self.stale_timeout_sec > 0.0:
            stale_timeout = Duration(seconds=float(self.stale_timeout_sec))
            if self.get_clock().now() - self.last_cad_pose_log_time > stale_timeout:
                self.search_required = True
                self.target_visible = False
                self.status = "SEARCHING: cad_pose_node warning signal is stale"

        search_msg = Bool()
        search_msg.data = self.search_required
        self.search_required_pub.publish(search_msg)

        visible_msg = Bool()
        visible_msg.data = self.target_visible
        self.target_visible_pub.publish(visible_msg)

        status_msg = String()
        status_msg.data = self.status
        self.status_pub.publish(status_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CadPoseSearchSignalNode()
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
