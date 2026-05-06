#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time

from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformListener

DETECTION_MSG = None
try:
    from yolo_msgs.msg import DetectionArray  # type: ignore
    DETECTION_MSG = DetectionArray
except Exception:
    try:
        from vision_msgs.msg import Detection2DArray as DetectionArray  # type: ignore
        DETECTION_MSG = DetectionArray
    except Exception:
        DETECTION_MSG = None


@dataclass
class DetectionCenter:
    u: float
    v: float
    class_name: str
    score: float


class ComputeNicPoint(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("compute_nic_point")

        if DETECTION_MSG is None:
            raise RuntimeError(
                "Could not import detection message type. "
                "Need yolo_msgs/DetectionArray or vision_msgs/Detection2DArray."
            )

        self.args = args
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.last_camera_info: Optional[CameraInfo] = None
        self.last_detection: Optional[DetectionCenter] = None

        self.create_subscription(
            CameraInfo,
            self.args.camera_info_topic,
            self.camera_info_cb,
            10,
        )

        self.create_subscription(
            DETECTION_MSG,
            self.args.detections_topic,
            self.detections_cb,
            10,
        )

    def camera_info_cb(self, msg: CameraInfo) -> None:
        self.last_camera_info = msg

    def detections_cb(self, msg) -> None:
        det = self.extract_detection_center(msg)
        if det is not None:
            self.last_detection = det

    def extract_detection_center(self, msg) -> Optional[DetectionCenter]:
        if not hasattr(msg, "detections") or len(msg.detections) == 0:
            return None

        best = None
        best_score = -math.inf

        for det in msg.detections:
            class_name = str(getattr(det, "class_name", ""))
            score = float(getattr(det, "score", 0.0))

            if self.args.class_name and class_name != self.args.class_name:
                continue

            if score > best_score:
                best = det
                best_score = score

        if best is None:
            return None

        if hasattr(best, "bbox") and hasattr(best.bbox, "center"):
            center = best.bbox.center.position
            return DetectionCenter(
                u=float(center.x),
                v=float(center.y),
                class_name=str(getattr(best, "class_name", "")),
                score=float(getattr(best, "score", 0.0)),
            )

        return None

    def wait_for_inputs(self) -> None:
        deadline = self.get_clock().now() + Duration(seconds=self.args.timeout)

        while rclpy.ok() and self.get_clock().now() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_camera_info is not None and self.last_detection is not None:
                return

        raise RuntimeError("Timed out waiting for camera_info and detection")

    def lookup_transform(self, target_frame: str, source_frame: str):
        self.get_logger().info(
            f"Waiting for TF {target_frame} <- {source_frame}"
        )

        future = self.buffer.wait_for_transform_async(
            target_frame,
            source_frame,
            Time(),
        )

        deadline = self.get_clock().now() + Duration(seconds=self.args.timeout)
        while rclpy.ok() and self.get_clock().now() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if future.done():
                break

        if not future.done():
            raise RuntimeError(
                f"Timed out waiting for transform {target_frame} <- {source_frame}"
            )

        return self.buffer.lookup_transform(
            target_frame,
            source_frame,
            Time(),
            timeout=Duration(seconds=1.0),
        )

    def compute(self) -> int:
        self.wait_for_inputs()

        cam = self.last_camera_info
        det = self.last_detection
        assert cam is not None
        assert det is not None

        fx = float(cam.k[0])
        fy = float(cam.k[4])
        cx = float(cam.k[2])
        cy = float(cam.k[5])

        tf = self.lookup_transform(self.args.camera_frame, self.args.target_frame)
        tx = float(tf.transform.translation.x)
        ty = float(tf.transform.translation.y)
        tz = float(tf.transform.translation.z)

        # This is the correct Option A depth in the camera optical frame
        z = tz

        x = (det.u - cx) * z / fx
        y = (det.v - cy) * z / fy

        self.get_logger().info("=== Detection ===")
        self.get_logger().info(
            f"class={det.class_name}, score={det.score:.4f}, u={det.u:.6f}, v={det.v:.6f}"
        )

        self.get_logger().info("=== Camera intrinsics ===")
        self.get_logger().info(
            f"fx={fx:.6f}, fy={fy:.6f}, cx={cx:.6f}, cy={cy:.6f}"
        )

        self.get_logger().info("=== TF target in camera optical frame ===")
        self.get_logger().info(
            f"[tx={tx:.6f}, ty={ty:.6f}, tz={tz:.6f}]"
        )

        self.get_logger().info("=== Option A result ===")
        self.get_logger().info(f"Z (camera-to-port depth) = {z:.6f}")
        self.get_logger().info(
            f"Point in {self.args.camera_frame}: X={x:.6f}, Y={y:.6f}, Z={z:.6f}"
        )

        print("\nRESULT")
        print(f"u = {det.u}")
        print(f"v = {det.v}")
        print(f"fx = {fx}")
        print(f"fy = {fy}")
        print(f"cx = {cx}")
        print(f"cy = {cy}")
        print(f"Z = {z}")
        print(f"Point in {self.args.camera_frame}: [{x}, {y}, {z}]")

        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Compute NIC port 3D point using Option A from YOLO + camera_info + TF depth."
    )
    parser.add_argument("--detections-topic", default="/yolo/detections")
    parser.add_argument("--camera-info-topic", default="/center_camera/camera_info")
    parser.add_argument("--camera-frame", default="center_camera/optical")
    parser.add_argument(
        "--target-frame",
        default="task_board/nic_card_mount_0/sfp_port_1_link_entrance",
    )
    parser.add_argument("--class-name", default="nic_port")
    parser.add_argument("--timeout", type=float, default=20.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = ComputeNicPoint(args)
    try:
        return node.compute()
    except Exception as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())