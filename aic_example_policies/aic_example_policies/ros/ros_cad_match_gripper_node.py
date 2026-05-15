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

import argparse
import sys
from importlib.resources import files
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger


def add_visp_script_path():
    candidates = [
        Path.cwd() / "visp" / "script",
        Path(__file__).resolve().parents[3] / "visp" / "script",
    ]
    for candidate in candidates:
        if (candidate / "auto_match_plug_video.py").exists():
            sys.path.insert(0, str(candidate))
            return
    raise RuntimeError(
        "Could not find visp/script. Run from the DexterousManipulation workspace "
        "or add the ViSP script directory to PYTHONPATH."
    )


add_visp_script_path()

from auto_match_plug_video import (  # noqa: E402
    detect_inner_quad,
    draw_overlay,
    filter_edges,
    load_config,
    make_score_roi,
    score_pose,
    solve_pose_from_quad,
)
from match_cad_image_pose import parse_obj, select_model_edges  # noqa: E402


def default_obj_path() -> Path:
    return Path(files("aic_example_policies") / "obj" / "task.obj")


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
    if channels == 1:
        image = np.ndarray((msg.height, msg.width), dtype=np.uint8, buffer=msg.data)
        bgr = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    else:
        image = np.ndarray(
            (msg.height, msg.width, channels), dtype=np.uint8, buffer=msg.data
        )
        if msg.encoding == "rgb8":
            bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif msg.encoding == "rgba8":
            bgr = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
        elif msg.encoding == "bgra8":
            bgr = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        else:
            bgr = image[:, :, :3]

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
        scale = np.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * scale
        qx = (rotation[2, 1] - rotation[1, 2]) / scale
        qy = (rotation[0, 2] - rotation[2, 0]) / scale
        qz = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = np.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            qw = (rotation[2, 1] - rotation[1, 2]) / scale
            qx = 0.25 * scale
            qy = (rotation[0, 1] + rotation[1, 0]) / scale
            qz = (rotation[0, 2] + rotation[2, 0]) / scale
        elif index == 1:
            scale = np.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            qw = (rotation[0, 2] - rotation[2, 0]) / scale
            qx = (rotation[0, 1] + rotation[1, 0]) / scale
            qy = 0.25 * scale
            qz = (rotation[1, 2] + rotation[2, 1]) / scale
        else:
            scale = np.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            qw = (rotation[1, 0] - rotation[0, 1]) / scale
            qx = (rotation[0, 2] + rotation[2, 0]) / scale
            qy = (rotation[1, 2] + rotation[2, 1]) / scale
            qz = 0.25 * scale

    quat = np.asarray([qx, qy, qz, qw], dtype=np.float64)
    quat /= max(float(np.linalg.norm(quat)), 1e-12)
    return quat


def pose_to_msg(rvec, tvec, header) -> PoseStamped:
    rotation_matrix, _ = cv2.Rodrigues(rvec)
    qx, qy, qz, qw = rotation_matrix_to_quaternion(rotation_matrix)
    tvec = np.asarray(tvec, dtype=np.float64).reshape(-1)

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


class CadMatchGripperNode(Node):
    """Publish plug/gripper CAD pose from a live camera stream."""

    def __init__(self, args):
        super().__init__(args.node_name)

        self.reuse_last_pose = not args.no_reuse_last_pose
        self.edge_color_bgr = tuple(int(value) for value in args.edge_color_bgr.split(","))
        if len(self.edge_color_bgr) != 3:
            raise ValueError("--edge-color-bgr must have exactly 3 comma-separated values")

        self.config, self.object_points = load_config(args.config)
        self.vertices, faces = parse_obj(args.obj)
        raw_edges = select_model_edges(
            self.vertices,
            faces,
            min_length=float(self.config.get("edge_min_length", 0.001)),
            front_z_threshold=float(self.config.get("edge_front_z_threshold", -1.0)),
            angle_threshold_deg=float(self.config.get("edge_angle_threshold_deg", 5.0)),
        )
        self.edges = filter_edges(self.vertices, raw_edges, self.config.get("edge_clip"))
        if not self.edges:
            raise RuntimeError("No model edges remain after applying the configured clip")

        self.last_camera_matrix = None
        self.last_pose = None

        self.pose_pub = self.create_publisher(PoseStamped, args.output_pose_topic, 10)
        self.image_pub = self.create_publisher(Image, args.output_image_topic, 10)
        self.edge_mask_pub = self.create_publisher(Image, args.debug_edge_mask_topic, 10)
        self.reset_service = self.create_service(
            Trigger,
            args.reset_service,
            self.reset_callback,
        )
        self.create_subscription(CameraInfo, args.camera_info_topic, self.camera_info_callback, 10)
        self.create_subscription(Image, args.image_topic, self.image_callback, 10)

        self.get_logger().info(
            f"Subscribing to {args.image_topic} and {args.camera_info_topic}; "
            f"publishing {args.output_pose_topic}, {args.output_image_topic}, "
            f"and {args.debug_edge_mask_topic}"
        )

    def reset_callback(self, _request, response):
        self.last_camera_matrix = None
        self.last_pose = None
        response.success = True
        response.message = "CAD match gripper state reset"
        self.get_logger().info(response.message)
        return response

    def camera_info_callback(self, msg: CameraInfo):
        self.last_camera_matrix = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)

    def image_callback(self, msg: Image):
        if self.last_camera_matrix is None:
            self.get_logger().warn(
                "Waiting for CameraInfo before processing gripper CAD images",
                throttle_duration_sec=2.0,
            )
            return

        try:
            frame_bgr = image_msg_to_bgr(msg)
            detection = detect_inner_quad(frame_bgr, self.config)
            pose = None
            pose_score = None
            roi_mask = None

            if detection is not None:
                roi_mask, _score_roi = make_score_roi(
                    frame_bgr.shape,
                    detection["quad"],
                    self.config,
                )
                candidate_poses = []
                previous_pose = self.last_pose if self.last_pose is not None else None
                for seed_pose in [None, previous_pose]:
                    if seed_pose is None and candidate_poses:
                        continue
                    result = solve_pose_from_quad(
                        self.object_points,
                        detection["quad"],
                        self.last_camera_matrix,
                        previous_pose=seed_pose,
                    )
                    if result is None:
                        continue
                    score = score_pose(
                        self.vertices,
                        self.edges,
                        self.object_points,
                        detection["quad"],
                        frame_bgr,
                        self.last_camera_matrix,
                        result[0],
                        result[1],
                        roi_mask,
                    )
                    if score is None:
                        continue
                    candidate_poses.append((score["total_score"], result, score))

                if candidate_poses:
                    candidate_poses.sort(key=lambda item: item[0])
                    _score, pose, pose_score = candidate_poses[0]
                    self.last_pose = pose

            if pose is None and self.reuse_last_pose and self.last_pose is not None:
                pose = self.last_pose

            if pose is None:
                self.image_pub.publish(bgr_to_image_msg(frame_bgr, msg.header))
                self.get_logger().warning(
                    "Gripper CAD pose failed: plug quad not detected or pose rejected",
                    throttle_duration_sec=1.0,
                )
                return

            self.pose_pub.publish(pose_to_msg(pose[0], pose[1], msg.header))
            overlay = draw_overlay(
                frame_bgr,
                self.vertices,
                self.edges,
                self.last_camera_matrix,
                pose[0],
                pose[1],
                self.edge_color_bgr,
            )
            self.image_pub.publish(bgr_to_image_msg(overlay, msg.header))
            if pose_score is not None:
                self.edge_mask_pub.publish(mono_to_image_msg(pose_score["edge_mask"], msg.header))
                self.get_logger().info(
                    "Gripper CAD pose matched: "
                    f"edge={pose_score['edge_score']:.3f}, "
                    f"reprojection={pose_score['reprojection_error']:.3f}, "
                    f"total={pose_score['total_score']:.3f}",
                    throttle_duration_sec=1.0,
                )
        except Exception as exc:
            self.get_logger().warning(
                f"Gripper CAD pose failed: {exc}",
                throttle_duration_sec=1.0,
            )


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Run CAD matching for the visible plug/gripper from a ROS camera stream."
    )
    parser.add_argument("--node-name", default="ros_cad_match_gripper_node")
    parser.add_argument("--obj", type=Path, default=default_obj_path())
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--image-topic", default="/center_camera/image")
    parser.add_argument("--camera-info-topic", default="/center_camera/camera_info")
    parser.add_argument("--output-image-topic", default="/cad_gripper/overlay_image")
    parser.add_argument("--output-pose-topic", default="/cad_gripper/pose")
    parser.add_argument("--debug-edge-mask-topic", default="/cad_gripper/edge_mask")
    parser.add_argument("--reset-service", default="/cad_gripper/reset")
    parser.add_argument("--edge-color-bgr", default="0,255,0")
    parser.add_argument("--no-reuse-last-pose", action="store_true")
    parsed_args = parser.parse_args(args=args)

    rclpy.init()
    node = CadMatchGripperNode(parsed_args)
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
