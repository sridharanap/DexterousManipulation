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
    width: float
    height: float


class ComputeAllNicPointsPlane(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("compute_all_nic_points_plane")

        if DETECTION_MSG is None:
            raise RuntimeError(
                "Could not import detection message type. "
                "Need yolo_msgs/DetectionArray or vision_msgs/Detection2DArray."
            )

        self.args = args
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

        self.last_camera_info: Optional[CameraInfo] = None
        self.last_detections: list[DetectionCenter] = []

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
        self.last_detections = self.extract_all_detection_centers(msg)

    def extract_all_detection_centers(self, msg) -> list[DetectionCenter]:
        out: list[DetectionCenter] = []
        if not hasattr(msg, "detections"):
            return out

        for det in msg.detections:
            class_name = str(getattr(det, "class_name", ""))
            score = float(getattr(det, "score", 0.0))

            if self.args.class_name and class_name != self.args.class_name:
                continue
            if score < self.args.min_score:
                continue

            if hasattr(det, "bbox") and hasattr(det.bbox, "center") and hasattr(det.bbox, "size"):
                center = det.bbox.center.position
                size = det.bbox.size
                out.append(
                    DetectionCenter(
                        u=float(center.x),
                        v=float(center.y),
                        class_name=class_name,
                        score=score,
                        width=float(size.x),
                        height=float(size.y),
                    )
                )

        return out

    def wait_for_inputs(self) -> None:
        deadline = self.get_clock().now() + Duration(seconds=self.args.timeout)
        while rclpy.ok() and self.get_clock().now() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_camera_info is not None and len(self.last_detections) > 0:
                return
        raise RuntimeError("Timed out waiting for camera_info and detections")

    def lookup_transform(self, target_frame: str, source_frame: str):
        future = self.buffer.wait_for_transform_async(target_frame, source_frame, Time())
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

    def compute_common_depth(self) -> tuple[float, float]:
        tf = self.lookup_transform(self.args.base_frame, self.args.camera_frame)
        cam_z_base = float(tf.transform.translation.z)

        # For a top-down camera aligned with base, Option A depth is the vertical
        # difference between camera height and port plane height.
        z = cam_z_base - self.args.port_height_base
        if z <= 0.0:
            raise RuntimeError(
                f"Computed non-positive depth Z={z:.6f}. "
                f"camera_z_base={cam_z_base:.6f}, port_height_base={self.args.port_height_base:.6f}"
            )
        return cam_z_base, z

    def compute(self) -> int:
        self.wait_for_inputs()

        cam = self.last_camera_info
        assert cam is not None

        fx = float(cam.k[0])
        fy = float(cam.k[4])
        cx = float(cam.k[2])
        cy = float(cam.k[5])

        cam_z_base, z = self.compute_common_depth()
        detections = sorted(self.last_detections, key=lambda d: d.score, reverse=True)

        self.get_logger().info(f"Found {len(detections)} nic_port detections")
        self.get_logger().info(
            f"camera_z_base={cam_z_base:.6f}, port_height_base={self.args.port_height_base:.6f}, Z={z:.6f}"
        )

        print("\nRESULTS")
        print(f"camera_frame = {self.args.camera_frame}")
        print(f"base_frame = {self.args.base_frame}")
        print(f"fx = {fx}")
        print(f"fy = {fy}")
        print(f"cx = {cx}")
        print(f"cy = {cy}")
        print(f"camera_z_base = {cam_z_base}")
        print(f"port_height_base = {self.args.port_height_base}")
        print(f"common_Z = {z}")

        for i, det in enumerate(detections, start=1):
            x = (det.u - cx) * z / fx
            y = (det.v - cy) * z / fy

            xmin = det.u - det.width / 2.0
            xmax = det.u + det.width / 2.0
            ymin = det.v - det.height / 2.0
            ymax = det.v + det.height / 2.0

            print(f"\nPort #{i}")
            print(f"class = {det.class_name}")
            print(f"score = {det.score}")
            print(f"u = {det.u}")
            print(f"v = {det.v}")
            print(f"bbox_xyxy = [{xmin}, {ymin}, {xmax}, {ymax}]")
            print(f"computed_point_in_{self.args.camera_frame} = [{x}, {y}, {z}]")

        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Compute 3D points for all nic_port detections using Option A with a common port plane height."
    )
    parser.add_argument("--detections-topic", default="/yolo/detections")
    parser.add_argument("--camera-info-topic", default="/center_camera/camera_info")
    parser.add_argument("--camera-frame", default="center_camera/optical")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--class-name", default="nic_port")
    parser.add_argument("--min-score", type=float, default=0.1)
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument(
        "--port-height-base",
        type=float,
        default=0.179,
        help="Port plane height in base_link, in meters",
    )
    return parser.parse_args()


def main() -> int:
        args = parse_args()
        rclpy.init()
        node = ComputeAllNicPointsPlane(args)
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