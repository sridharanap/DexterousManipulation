#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Iterable

import numpy as np
import rclpy
from aic_control_interfaces.msg import MotionUpdate, TargetMode, TrajectoryGenerationMode
from aic_control_interfaces.srv import ChangeTargetMode
from geometry_msgs.msg import Point, Pose, Quaternion, Twist, Vector3, Wrench
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def diag6(values: Iterable[float]) -> list[float]:
    return np.diag(list(values)).flatten().astype(float).tolist()


def normalize(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v)
    if n < 1e-12:
        raise ValueError("Vector norm is too small")
    return v / n


def normalize_quat(q: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("Quaternion norm is too small")
    return q / n


def quat_xyzw_to_matrix(q: Iterable[float]) -> np.ndarray:
    x, y, z, w = normalize_quat(np.array(list(q), dtype=float))
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z

    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=float,
    )


def matrix_to_quat_xyzw(r: np.ndarray) -> np.ndarray:
    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        q = np.array(
            [
                (r[2, 1] - r[1, 2]) / s,
                (r[0, 2] - r[2, 0]) / s,
                (r[1, 0] - r[0, 1]) / s,
                0.25 * s,
            ],
            dtype=float,
        )
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        q = np.array(
            [
                0.25 * s,
                (r[0, 1] + r[1, 0]) / s,
                (r[0, 2] + r[2, 0]) / s,
                (r[2, 1] - r[1, 2]) / s,
            ],
            dtype=float,
        )
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        q = np.array(
            [
                (r[0, 1] + r[1, 0]) / s,
                0.25 * s,
                (r[1, 2] + r[2, 1]) / s,
                (r[0, 2] - r[2, 0]) / s,
            ],
            dtype=float,
        )
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        q = np.array(
            [
                (r[0, 2] + r[2, 0]) / s,
                (r[1, 2] + r[2, 1]) / s,
                0.25 * s,
                (r[1, 0] - r[0, 1]) / s,
            ],
            dtype=float,
        )

    return normalize_quat(q)


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def transform_to_parts(transform_stamped) -> tuple[np.ndarray, np.ndarray]:
    t = transform_stamped.transform.translation
    q = transform_stamped.transform.rotation
    xyz = np.array([t.x, t.y, t.z], dtype=float)
    rot = quat_xyzw_to_matrix([q.x, q.y, q.z, q.w])
    return xyz, rot


class IkCartesianControl(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("ik_cartesian_control")
        self.args = args
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        ns = args.controller_namespace.strip("/")
        self.pose_pub = self.create_publisher(MotionUpdate, f"/{ns}/pose_commands", 10)
        self.mode_client = self.create_client(ChangeTargetMode, f"/{ns}/change_target_mode")

    def wait_for_controller(self) -> None:
        while rclpy.ok() and not self.mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("Waiting for change_target_mode service...")

        deadline = time.monotonic() + self.args.timeout
        while rclpy.ok() and self.pose_pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError("Timed out waiting for /pose_commands subscriber")
            self.get_logger().info("Waiting for pose_commands subscriber...")
            rclpy.spin_once(self, timeout_sec=0.1)

    def set_cartesian_mode(self) -> None:
        req = ChangeTargetMode.Request()
        req.target_mode.mode = TargetMode.MODE_CARTESIAN
        future = self.mode_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError("Controller rejected MODE_CARTESIAN")

    def lookup(self, target: str, source: str):
        deadline = self.get_clock().now() + Duration(seconds=self.args.timeout)
        last_error = None
        while rclpy.ok() and self.get_clock().now() < deadline:
            try:
                return self.buffer.lookup_transform(
                    target,
                    source,
                    Time(),
                    timeout=Duration(seconds=0.2),
                )
            except Exception as exc:
                last_error = exc
                rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f"Could not look up {target} -> {source}: {last_error}")

    def make_motion_update(
        self,
        xyz: Iterable[float],
        quat_xyzw: Iterable[float],
        frame_id: str,
    ) -> MotionUpdate:
        x, y, z = [float(v) for v in xyz]
        qx, qy, qz, qw = normalize_quat(np.array(list(quat_xyzw), dtype=float))

        msg = MotionUpdate()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.pose = Pose(
            position=Point(x=x, y=y, z=z),
            orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
        )
        msg.velocity = Twist(linear=Vector3(), angular=Vector3())
        msg.target_stiffness = diag6(self.args.stiffness)
        msg.target_damping = diag6(self.args.damping)
        msg.feedforward_wrench_at_tip = Wrench(force=Vector3(), torque=Vector3())
        msg.wrench_feedback_gains_at_tip = [0.0] * 6
        msg.trajectory_generation_mode.mode = TrajectoryGenerationMode.MODE_POSITION
        return msg

    def publish_pose(self, xyz: Iterable[float], quat_xyzw: Iterable[float], frame_id: str) -> None:
        msg = self.make_motion_update(xyz, quat_xyzw, frame_id)
        for _ in range(max(1, self.args.repeat)):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pose_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(self.args.repeat_period)

        q = msg.pose.orientation
        p = msg.pose.position
        self.get_logger().info(
            "Published IK Cartesian target in %s: xyz=[%.4f %.4f %.4f], "
            "quat=[%.4f %.4f %.4f %.4f]"
            % (frame_id, p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        )

    def align_optical_topdown(self) -> None:
        tcp_xyz_base, _ = transform_to_parts(
            self.lookup(self.args.base_frame, self.args.tcp_frame)
        )
        tcp_xyz_base[2] += self.args.height_offset

        _, r_tcp_controlled = transform_to_parts(
            self.lookup(self.args.tcp_frame, self.args.controlled_frame)
        )
        _, r_base_reference = transform_to_parts(
            self.lookup(self.args.base_frame, self.args.reference_frame)
        )

        x_ref = normalize(r_base_reference[:, 0])
        z_ref = normalize(r_base_reference[:, 2])

        # Desired top-down optical frame in base:
        # optical z points downward, optical x follows base x
        z_des = -z_ref
        x_temp = x_ref - np.dot(x_ref, z_des) * z_des
        if np.linalg.norm(x_temp) < 1e-8:
            x_temp = np.array([1.0, 0.0, 0.0], dtype=float)
            x_temp = x_temp - np.dot(x_temp, z_des) * z_des
        x_des = normalize(x_temp)
        y_des = normalize(np.cross(z_des, x_des))

        r_base_controlled_desired = np.column_stack((x_des, y_des, z_des))

        # Solve: R_base_tcp_desired * R_tcp_controlled = R_base_controlled_desired
        r_base_tcp_desired = r_base_controlled_desired @ r_tcp_controlled.T
        quat = matrix_to_quat_xyzw(r_base_tcp_desired)
        self.publish_pose(tcp_xyz_base, quat, self.args.base_frame)

    def send_relative(self) -> None:
        dx, dy, dz, roll, pitch, yaw = self.args.relative
        quat = matrix_to_quat_xyzw(rpy_to_matrix(roll, pitch, yaw))
        self.publish_pose([dx, dy, dz], quat, self.args.tcp_frame)

    def run(self) -> int:
        self.wait_for_controller()
        self.set_cartesian_mode()

        if self.args.pose is not None:
            self.publish_pose(self.args.pose[:3], self.args.pose[3:], self.args.base_frame)
        elif self.args.relative is not None:
            self.send_relative()
        else:
            self.align_optical_topdown()

        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Send Cartesian IK targets to the AIC controller.")
    parser.add_argument("--controller-namespace", default="aic_controller")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--tcp-frame", default="gripper/tcp")
    parser.add_argument(
        "--controlled-frame",
        default="center_camera/optical",
        help="Frame to orient top-down. Default uses the optical frame.",
    )
    parser.add_argument(
        "--reference-frame",
        default="base_link",
        help="Reference frame used for downward direction and in-plane x direction.",
    )
    parser.add_argument("--align-camera", action="store_true")
    parser.add_argument(
        "--pose",
        nargs=7,
        type=float,
        metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"),
    )
    parser.add_argument(
        "--relative",
        nargs=6,
        type=float,
        metavar=("DX", "DY", "DZ", "ROLL", "PITCH", "YAW"),
        help="Relative TCP offset in --tcp-frame. RPY in radians.",
    )
    parser.add_argument(
        "--stiffness",
        nargs=6,
        type=float,
        default=[75.0, 75.0, 75.0, 45.0, 45.0, 45.0],
        metavar=("KX", "KY", "KZ", "KR", "KP", "KYAW"),
    )
    parser.add_argument(
        "--damping",
        nargs=6,
        type=float,
        default=[35.0, 35.0, 35.0, 18.0, 18.0, 18.0],
        metavar=("DX", "DY", "DZ", "DR", "DP", "DYAW"),
    )
    parser.add_argument("--timeout", type=float, default=8.0)
    parser.add_argument("--repeat", type=int, default=20)
    parser.add_argument("--repeat-period", type=float, default=0.1)
    parser.add_argument(
        "--height-offset",
        type=float,
        default=0.05,
        help="Extra height added in base frame during top-down alignment, in meters.",
    )

    args = parser.parse_args()
    modes = sum(value is not None for value in [args.pose, args.relative])
    if modes > 1:
        parser.error("Use only one of --pose or --relative")
    return args


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = IkCartesianControl(args)
    try:
        return node.run()
    except (RuntimeError, ValueError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())