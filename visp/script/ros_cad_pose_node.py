#!/usr/bin/env python3

import argparse
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger

from match_cad_image_pose import magenta_mask_for_image, set_magenta_hsv_bounds
from match_cad_video_pose import (
    build_overlay,
    pose_is_acceptable,
    prepare_reference_geometry,
    solve_pose_for_frame,
)


def image_msg_to_bgr(msg: Image) -> np.ndarray:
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
    dtype = np.uint8
    if channels == 1:
        image = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data)
        bgr = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    else:
        image = np.ndarray((msg.height, msg.width, channels), dtype=dtype, buffer=msg.data)
        if msg.encoding == "rgb8":
            bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif msg.encoding == "rgba8":
            bgr = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
        elif msg.encoding == "bgra8":
            bgr = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        else:
            bgr = image

    return np.ascontiguousarray(bgr)


def bgr_to_image_msg(image_bgr: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = image_bgr.shape[:2]
    msg.encoding = "bgr8"
    msg.is_bigendian = False
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(image_bgr).tobytes()
    return msg


def mono_to_image_msg(image: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = image.shape[:2]
    msg.encoding = "mono8"
    msg.is_bigendian = False
    msg.step = msg.width
    msg.data = np.ascontiguousarray(image).tobytes()
    return msg


def rotation_matrix_to_quaternion(rotation: np.ndarray):
    trace = float(np.trace(rotation))
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (rotation[2, 1] - rotation[1, 2]) / s
        qy = (rotation[0, 2] - rotation[2, 0]) / s
        qz = (rotation[1, 0] - rotation[0, 1]) / s
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            s = np.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            qw = (rotation[2, 1] - rotation[1, 2]) / s
            qx = 0.25 * s
            qy = (rotation[0, 1] + rotation[1, 0]) / s
            qz = (rotation[0, 2] + rotation[2, 0]) / s
        elif index == 1:
            s = np.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            qw = (rotation[0, 2] - rotation[2, 0]) / s
            qx = (rotation[0, 1] + rotation[1, 0]) / s
            qy = 0.25 * s
            qz = (rotation[1, 2] + rotation[2, 1]) / s
        else:
            s = np.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            qw = (rotation[1, 0] - rotation[0, 1]) / s
            qx = (rotation[0, 2] + rotation[2, 0]) / s
            qy = (rotation[1, 2] + rotation[2, 1]) / s
            qz = 0.25 * s

    norm = np.linalg.norm([qx, qy, qz, qw])
    return qx / norm, qy / norm, qz / norm, qw / norm


def pose_result_to_msg(result, header) -> PoseStamped:
    rotation, _ = cv2.Rodrigues(result["rvec"])
    qx, qy, qz, qw = rotation_matrix_to_quaternion(rotation)
    tvec = np.asarray(result["tvec"], dtype=float).reshape(-1)

    msg = PoseStamped()
    msg.header = header
    msg.pose.position.x = float(tvec[0])
    msg.pose.position.y = float(tvec[1])
    msg.pose.position.z = float(tvec[2])
    msg.pose.orientation.x = float(qx)
    msg.pose.orientation.y = float(qy)
    msg.pose.orientation.z = float(qz)
    msg.pose.orientation.w = float(qw)
    return msg


class CadPoseNode(Node):
    def __init__(self, args):
        super().__init__(getattr(args, "node_name", "cad_pose_node"))
        self.max_homography_error = args.max_homography_error
        self.max_magenta_error = args.max_magenta_error
        self.max_edge_score = args.max_edge_score
        self.publish_raw_on_failure = args.publish_raw_on_failure
        self.last_camera_matrix = None
        self.last_good_pose = None

        (
            self.vertices,
            _faces,
            _object_polygon_3d,
            self.object_polygon_xy,
            self.polygon_lookup,
            self.selected_edges,
        ) = prepare_reference_geometry(args.obj, args.magenta_material)

        self.pose_pub = self.create_publisher(PoseStamped, args.output_pose_topic, 10)
        self.image_pub = self.create_publisher(Image, args.output_image_topic, 10)
        self.mask_pub = self.create_publisher(Image, args.debug_mask_topic, 10)
        self.source_image_pub = self.create_publisher(
            Image,
            args.output_source_image_topic,
            10,
        )
        self.camera_info_pub = self.create_publisher(
            CameraInfo,
            args.output_camera_info_topic,
            10,
        )
        self.reset_service = self.create_service(
            Trigger,
            args.reset_service,
            self.reset_callback,
        )
        self.create_subscription(CameraInfo, args.camera_info_topic, self.camera_info_callback, 10)
        self.create_subscription(Image, args.image_topic, self.image_callback, 10)

        self.get_logger().info(
            f"Subscribing to {args.image_topic} and {args.camera_info_topic}; "
            f"publishing {args.output_image_topic}, {args.output_pose_topic}, and {args.debug_mask_topic}"
        )

    def reset_callback(self, _request, response):
        self.last_camera_matrix = None
        self.last_good_pose = None
        response.success = True
        response.message = "CAD pose matcher state reset"
        self.get_logger().info(response.message)
        return response

    def camera_info_callback(self, msg: CameraInfo):
        self.last_camera_matrix = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        self.camera_info_pub.publish(msg)

    def image_callback(self, msg: Image):
        self.source_image_pub.publish(msg)
        if self.last_camera_matrix is None:
            self.get_logger().warn("Waiting for CameraInfo before processing images", throttle_duration_sec=2.0)
            return

        try:
            frame_bgr = image_msg_to_bgr(msg)
            magenta_mask = magenta_mask_for_image(frame_bgr)
            self.mask_pub.publish(mono_to_image_msg(magenta_mask, msg.header))
            magenta_pixels = int(np.count_nonzero(magenta_mask))

            pose_result = solve_pose_for_frame(
                frame_bgr,
                self.last_camera_matrix,
                self.vertices,
                self.object_polygon_xy,
                self.polygon_lookup,
                self.selected_edges,
                previous_pose=self.last_good_pose,
            )
            if not pose_is_acceptable(
                pose_result,
                self.max_homography_error,
                self.max_magenta_error,
                self.max_edge_score,
            ):
                raise RuntimeError(
                    "pose rejected by thresholds: "
                    f"homography={pose_result['homography_error']:.3f}, "
                    f"magenta={pose_result['magenta_error']:.3f}, "
                    f"edge={pose_result['edge_score']:.3f}"
                )

            self.last_good_pose = {
                "rvec": pose_result["rvec"],
                "tvec": pose_result["tvec"],
            }
            self.pose_pub.publish(pose_result_to_msg(pose_result, msg.header))
            self.get_logger().info(
                "CAD pose matched: "
                f"homography={pose_result['homography_error']:.3f}, "
                f"magenta={pose_result['magenta_error']:.3f}, "
                f"edge={pose_result['edge_score']:.3f}; "
                f"magenta pixels={magenta_pixels}",
                throttle_duration_sec=1.0,
            )
            overlay = build_overlay(
                frame_bgr,
                self.vertices,
                self.selected_edges,
                pose_result,
                self.last_camera_matrix,
            )
            self.image_pub.publish(bgr_to_image_msg(overlay, msg.header))
        except Exception as exc:
            self.get_logger().warning(
                f"CAD pose failed: {exc}; magenta pixels={locals().get('magenta_pixels', 'unknown')}",
                throttle_duration_sec=1.0,
            )
            if self.last_good_pose is not None:
                overlay = build_overlay(
                    image_msg_to_bgr(msg),
                    self.vertices,
                    self.selected_edges,
                    self.last_good_pose,
                    self.last_camera_matrix,
                )
                self.image_pub.publish(bgr_to_image_msg(overlay, msg.header))
            elif self.publish_raw_on_failure:
                self.image_pub.publish(bgr_to_image_msg(image_msg_to_bgr(msg), msg.header))


def parse_hsv_triplet(value: str):
    parts = [int(part) for part in value.split(",")]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("HSV value must have the form H,S,V")
    if not (0 <= parts[0] <= 179 and all(0 <= part <= 255 for part in parts[1:])):
        raise argparse.ArgumentTypeError("HSV bounds must be H in [0,179], S/V in [0,255]")
    return parts


def main():
    parser = argparse.ArgumentParser(description="Publish CAD pose and overlay from a ROS2 camera image topic.")
    parser.add_argument("--node-name", default="cad_pose_node")
    parser.add_argument("--obj", type=Path, required=True, help="Path to the OBJ mesh")
    parser.add_argument("--image-topic", default="/center_camera/image")
    parser.add_argument("--camera-info-topic", default="/center_camera/camera_info")
    parser.add_argument("--output-image-topic", default="/cad_pose/overlay_image")
    parser.add_argument("--output-pose-topic", default="/cad_pose/pose")
    parser.add_argument("--output-source-image-topic", default="/cad_pose/source_image")
    parser.add_argument("--output-camera-info-topic", default="/cad_pose/camera_info")
    parser.add_argument("--debug-mask-topic", default="/cad_pose/magenta_mask")
    parser.add_argument("--reset-service", default="/cad_pose/reset")
    parser.add_argument("--magenta-material", default="MAGENTA4")
    parser.add_argument("--magenta-hsv-lower", type=parse_hsv_triplet, default=[120, 60, 60])
    parser.add_argument("--magenta-hsv-upper", type=parse_hsv_triplet, default=[170, 255, 255])
    parser.add_argument("--publish-raw-on-failure", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--max-homography-error", type=float, default=8.0)
    parser.add_argument("--max-magenta-error", type=float, default=8.0)
    parser.add_argument("--max-edge-score", type=float, default=35.0)
    args = parser.parse_args()

    set_magenta_hsv_bounds(args.magenta_hsv_lower, args.magenta_hsv_upper)

    rclpy.init()
    node = CadPoseNode(args)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
