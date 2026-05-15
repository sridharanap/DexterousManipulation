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
from aic_control_interfaces.msg import MotionUpdate, TargetMode, TrajectoryGenerationMode
from aic_control_interfaces.srv import ChangeTargetMode
from geometry_msgs.msg import PoseStamped, Twist, Vector3, Wrench
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32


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
    image = np.ndarray((msg.height, msg.width, channels), dtype=np.uint8, buffer=msg.data)
    if channels == 1:
        return image.reshape(msg.height, msg.width)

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


class CenterCameraDarkSearchNode(Node):
    """Publish velocity commands that move toward the dark region in the image."""

    def __init__(self):
        super().__init__("center_camera_dark_search")

        self.image_topic = self.declare_parameter(
            "image_topic", "/center_camera/black_white/image"
        ).value
        self.camera_info_topic = self.declare_parameter(
            "camera_info_topic", "/center_camera/camera_info"
        ).value
        self.pose_topic = self.declare_parameter("pose_topic", "/cad_pose/pose").value
        self.dark_fraction_topic = self.declare_parameter(
            "dark_fraction_topic", "/center_camera/dark_fraction"
        ).value
        self.command_topic = self.declare_parameter(
            "command_topic", "/aic_controller/pose_commands"
        ).value
        self.change_target_mode_service = self.declare_parameter(
            "change_target_mode_service", "/aic_controller/change_target_mode"
        ).value
        self.command_frame_id = self.declare_parameter(
            "command_frame_id", "gripper/tcp"
        ).value
        self.dark_threshold = int(self.declare_parameter("dark_threshold", 80).value)
        self.full_dark_fraction = float(
            self.declare_parameter("full_dark_fraction", 0.95).value
        )
        self.xy_velocity_gain = float(
            self.declare_parameter("xy_velocity_gain", 0.4).value
        )
        self.min_xy_velocity = float(
            self.declare_parameter("min_xy_velocity", 0.1).value
        )
        self.max_xy_velocity = float(
            self.declare_parameter("max_xy_velocity", 0.4).value
        )
        self.full_dark_z_velocity = float(
            self.declare_parameter("full_dark_z_velocity", 0.02).value
        )
        self.enable_stuck_z_lift = bool(
            self.declare_parameter("enable_stuck_z_lift", True).value
        )
        self.stuck_dark_fraction_min = float(
            self.declare_parameter("stuck_dark_fraction_min", 0.35).value
        )
        self.stuck_dark_fraction_max = float(
            self.declare_parameter("stuck_dark_fraction_max", 0.85).value
        )
        self.stuck_xy_velocity_threshold = float(
            self.declare_parameter("stuck_xy_velocity_threshold", 0.12).value
        )
        self.stuck_duration_sec = float(
            self.declare_parameter("stuck_duration_sec", 2.0).value
        )
        self.stuck_z_velocity = float(
            self.declare_parameter("stuck_z_velocity", -0.08).value
        )
        self.stuck_z_lift_duration_sec = float(
            self.declare_parameter("stuck_z_lift_duration_sec", 1.5).value
        )
        self.stuck_yaw_velocity = float(
            self.declare_parameter("stuck_yaw_velocity", 0.2).value
        )
        self.stuck_yaw_duration_sec = float(
            self.declare_parameter("stuck_yaw_duration_sec", 1.5).value
        )
        self.cad_matched_z_velocity = float(
            self.declare_parameter("cad_matched_z_velocity", -0.2).value
        )
        self.cad_matched_z_duration_sec = float(
            self.declare_parameter("cad_matched_z_duration_sec", 1.0).value
        )
        self.cad_match_verify_duration_sec = float(
            self.declare_parameter("cad_match_verify_duration_sec", 3.0).value
        )
        self.publish_rate_hz = float(
            self.declare_parameter("publish_rate_hz", 20.0).value
        )

        self.latest_image = None
        self.latest_camera_info = None
        self.state = "SEARCH"
        self.retreat_start_time = None
        self.state_start_time = None
        self.stuck_start_time = None
        self.cad_match_feedback_count = 0
        self.sent_stop = False

        self.command_pub = self.create_publisher(MotionUpdate, self.command_topic, 10)
        self.change_target_mode_client = self.create_client(
            ChangeTargetMode, self.change_target_mode_service
        )
        self.dark_fraction_pub = self.create_publisher(
            Float32, self.dark_fraction_topic, 10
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
        self.create_subscription(PoseStamped, self.pose_topic, self.pose_callback, 10)
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self.publish_command)

        self.get_logger().info(
            f"Searching with {self.image_topic}; publishing velocity commands to {self.command_topic}"
        )
        self.request_cartesian_mode()

    def image_callback(self, msg: Image):
        self.latest_image = msg

    def camera_info_callback(self, msg: CameraInfo):
        self.latest_camera_info = msg

    def pose_callback(self, _msg: PoseStamped):
        if self.state == "VERIFY_CAD_MATCH":
            self.cad_match_feedback_count += 1
            return
        if self.state in ("RETREAT_Z", "DONE"):
            return
        self.state = "RETREAT_Z"
        self.retreat_start_time = self.get_clock().now()
        self.state_start_time = None
        self.stuck_start_time = None
        self.cad_match_feedback_count = 1
        self.sent_stop = False
        self.get_logger().info(
            "CAD pose matched; stopping XY search and applying matched-Z retreat"
        )

    def request_cartesian_mode(self):
        if not self.change_target_mode_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(
                f"Service {self.change_target_mode_service} is not available yet; "
                "velocity commands may be ignored until controller is in Cartesian mode"
            )
            return

        req = ChangeTargetMode.Request()
        req.target_mode.mode = TargetMode.MODE_CARTESIAN
        future = self.change_target_mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)

        if future.done() and future.result() and future.result().success:
            self.get_logger().info("Controller target mode set to Cartesian")
        else:
            self.get_logger().warn("Failed to set controller target mode to Cartesian")

    def publish_command(self):
        if self.command_pub.get_subscription_count() == 0:
            self.get_logger().warn(
                f"No subscribers on {self.command_topic}",
                throttle_duration_sec=2.0,
            )

        if self.state == "RETREAT_Z":
            self.publish_retreat_command()
            return

        if self.state == "VERIFY_CAD_MATCH":
            self.publish_verify_cad_match_command()
            return

        if self.state == "STUCK_Z_LIFT":
            self.publish_stuck_z_lift_command()
            return

        if self.state == "STUCK_YAW_ROTATE":
            self.publish_stuck_yaw_command()
            return

        if self.state == "DONE":
            if not self.sent_stop:
                self.publish_motion_update(Twist())
                self.sent_stop = True
            return

        if self.latest_image is None or self.latest_camera_info is None:
            missing = []
            if self.latest_image is None:
                missing.append(self.image_topic)
            if self.latest_camera_info is None:
                missing.append(self.camera_info_topic)
            self.get_logger().warn(
                f"Waiting for camera input: {', '.join(missing)}",
                throttle_duration_sec=2.0,
            )
            return

        try:
            gray = image_msg_to_gray(self.latest_image)
        except ValueError as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=2.0)
            return

        dark_mask = gray <= self.dark_threshold
        dark_fraction = float(np.count_nonzero(dark_mask)) / float(dark_mask.size)
        dark_fraction_msg = Float32()
        dark_fraction_msg.data = dark_fraction
        self.dark_fraction_pub.publish(dark_fraction_msg)

        twist = Twist()
        if dark_fraction >= self.full_dark_fraction:
            twist.linear.z = self.full_dark_z_velocity
        elif np.any(dark_mask):
            y_indices, x_indices = np.nonzero(dark_mask)
            center_x = (gray.shape[1] - 1) * 0.5
            center_y = (gray.shape[0] - 1) * 0.5

            # Image left/top are treated as negative x/y in this search plane.
            offset_x = (float(np.mean(x_indices)) - center_x) / max(center_x, 1.0)
            offset_y = (float(np.mean(y_indices)) - center_y) / max(center_y, 1.0)
            twist.linear.x = self.scale_velocity(offset_x)
            twist.linear.y = self.scale_velocity(offset_y)

        if self.should_start_stuck_z_lift(dark_fraction, twist):
            self.state = "STUCK_Z_LIFT"
            self.state_start_time = self.get_clock().now()
            self.stuck_start_time = None
            self.get_logger().info(
                "Approximately centered without CAD match; dropping XY centering "
                "and lifting in -Z"
            )
            self.publish_stuck_z_lift_command()
            return

        self.get_logger().info(
            "dark_fraction="
            f"{dark_fraction:.3f}, cmd=({twist.linear.x:.3f}, "
            f"{twist.linear.y:.3f}, {twist.linear.z:.3f}, "
            f"yaw={twist.angular.z:.3f})",
            throttle_duration_sec=1.0,
        )
        self.publish_motion_update(twist)

    def should_start_stuck_z_lift(self, dark_fraction: float, twist: Twist) -> bool:
        if not self.enable_stuck_z_lift:
            self.stuck_start_time = None
            return False
        if twist.linear.z != 0.0:
            self.stuck_start_time = None
            return False

        dark_fraction_in_range = (
            self.stuck_dark_fraction_min
            <= dark_fraction
            <= self.stuck_dark_fraction_max
        )
        xy_command_is_small = (
            abs(twist.linear.x) <= self.stuck_xy_velocity_threshold
            and abs(twist.linear.y) <= self.stuck_xy_velocity_threshold
        )
        if not (dark_fraction_in_range and xy_command_is_small):
            self.stuck_start_time = None
            return False

        now = self.get_clock().now()
        if self.stuck_start_time is None:
            self.stuck_start_time = now
            return False

        elapsed = now - self.stuck_start_time
        if elapsed < Duration(seconds=self.stuck_duration_sec):
            return False

        return True

    def publish_stuck_z_lift_command(self):
        elapsed = self.get_clock().now() - self.state_start_time
        lift_duration = Duration(seconds=self.stuck_z_lift_duration_sec)
        if elapsed >= lift_duration:
            self.state = "STUCK_YAW_ROTATE"
            self.state_start_time = self.get_clock().now()
            self.get_logger().info(
                "Stuck-view -Z lift complete without CAD match; rotating around Z"
            )
            self.publish_stuck_yaw_command()
            return

        twist = Twist()
        twist.linear.z = self.stuck_z_velocity
        self.get_logger().info(
            f"Stuck-view lift cmd=(0.000, 0.000, {twist.linear.z:.3f}, yaw=0.000)",
            throttle_duration_sec=0.5,
        )
        self.publish_motion_update(twist)

    def publish_stuck_yaw_command(self):
        elapsed = self.get_clock().now() - self.state_start_time
        yaw_duration = Duration(seconds=self.stuck_yaw_duration_sec)
        if elapsed >= yaw_duration:
            self.state = "SEARCH"
            self.state_start_time = None
            self.stuck_start_time = None
            self.get_logger().info(
                "Stuck-view yaw complete without CAD match; returning to XY centering"
            )
            self.publish_motion_update(Twist())
            return

        twist = Twist()
        twist.angular.z = self.stuck_yaw_velocity
        self.get_logger().info(
            f"Stuck-view yaw cmd=(0.000, 0.000, 0.000, yaw={twist.angular.z:.3f})",
            throttle_duration_sec=0.5,
        )
        self.publish_motion_update(twist)

    def publish_retreat_command(self):
        elapsed = self.get_clock().now() - self.retreat_start_time
        retreat_duration = Duration(seconds=self.cad_matched_z_duration_sec)
        if elapsed >= retreat_duration:
            self.state = "VERIFY_CAD_MATCH"
            self.state_start_time = self.get_clock().now()
            self.publish_motion_update(Twist())
            self.sent_stop = False
            self.get_logger().info(
                "CAD matched Z retreat complete; holding still for CAD feedback check"
            )
            return

        twist = Twist()
        twist.linear.z = self.cad_matched_z_velocity
        self.get_logger().info(
            f"CAD matched retreat cmd=(0.000, 0.000, {twist.linear.z:.3f})",
            throttle_duration_sec=0.5,
        )
        self.publish_motion_update(twist)

    def publish_verify_cad_match_command(self):
        elapsed = self.get_clock().now() - self.state_start_time
        verify_duration = Duration(seconds=self.cad_match_verify_duration_sec)
        self.publish_motion_update(Twist())

        if elapsed < verify_duration:
            self.get_logger().info(
                "Verifying CAD match feedback while holding still: "
                f"pose_messages={self.cad_match_feedback_count}",
                throttle_duration_sec=0.5,
            )
            return

        self.state = "DONE"
        self.sent_stop = True
        if self.cad_match_feedback_count > 1:
            self.get_logger().info(
                "CAD match feedback continued during verification; stopping motion"
            )
        else:
            self.get_logger().warn(
                "No additional CAD match feedback during verification; stopping motion"
            )

    def scale_velocity(self, offset: float) -> float:
        velocity = float(
            np.clip(
                self.xy_velocity_gain * offset,
                -self.max_xy_velocity,
                self.max_xy_velocity,
            )
        )
        if velocity == 0.0:
            return 0.0
        if abs(velocity) < self.min_xy_velocity:
            return float(np.sign(velocity) * self.min_xy_velocity)
        return velocity

    def publish_motion_update(self, twist: Twist):
        msg = MotionUpdate()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.command_frame_id
        msg.velocity = twist
        msg.target_stiffness = np.diag([85.0, 85.0, 85.0, 85.0, 85.0, 85.0]).flatten()
        msg.target_damping = np.diag([75.0, 75.0, 75.0, 75.0, 75.0, 75.0]).flatten()
        msg.feedforward_wrench_at_tip = Wrench(
            force=Vector3(x=0.0, y=0.0, z=0.0),
            torque=Vector3(x=0.0, y=0.0, z=0.0),
        )
        msg.wrench_feedback_gains_at_tip = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        msg.trajectory_generation_mode.mode = TrajectoryGenerationMode.MODE_VELOCITY
        self.command_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CenterCameraDarkSearchNode()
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
