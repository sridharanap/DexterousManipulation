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

import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Quaternion
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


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
        return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

    image = np.ndarray((msg.height, msg.width, channels), dtype=np.uint8, buffer=msg.data)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if msg.encoding == "rgba8":
        return cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
    if msg.encoding == "bgra8":
        return cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
    return np.ascontiguousarray(image[:, :, :3])


def bgr_to_image_msg(image_bgr: np.ndarray, header) -> Image:
    msg = Image()
    msg.header = header
    msg.height, msg.width = image_bgr.shape[:2]
    msg.encoding = "bgr8"
    msg.is_bigendian = False
    msg.step = msg.width * 3
    msg.data = np.ascontiguousarray(image_bgr).tobytes()
    return msg


def quat_to_matrix(quat_msg: Quaternion) -> np.ndarray:
    x = float(quat_msg.x)
    y = float(quat_msg.y)
    z = float(quat_msg.z)
    w = float(quat_msg.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12:
        return np.eye(3, dtype=float)
    x /= norm
    y /= norm
    z /= norm
    w /= norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def matrix_to_quat(rotation: np.ndarray) -> Quaternion:
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (rotation[2, 1] - rotation[1, 2]) / scale
        y = (rotation[0, 2] - rotation[2, 0]) / scale
        z = (rotation[1, 0] - rotation[0, 1]) / scale
    else:
        index = int(np.argmax(np.diag(rotation)))
        if index == 0:
            scale = math.sqrt(1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2]) * 2.0
            w = (rotation[2, 1] - rotation[1, 2]) / scale
            x = 0.25 * scale
            y = (rotation[0, 1] + rotation[1, 0]) / scale
            z = (rotation[0, 2] + rotation[2, 0]) / scale
        elif index == 1:
            scale = math.sqrt(1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2]) * 2.0
            w = (rotation[0, 2] - rotation[2, 0]) / scale
            x = (rotation[0, 1] + rotation[1, 0]) / scale
            y = 0.25 * scale
            z = (rotation[1, 2] + rotation[2, 1]) / scale
        else:
            scale = math.sqrt(1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1]) * 2.0
            w = (rotation[1, 0] - rotation[0, 1]) / scale
            x = (rotation[0, 2] + rotation[2, 0]) / scale
            y = (rotation[1, 2] + rotation[2, 1]) / scale
            z = 0.25 * scale

    norm = max(math.sqrt(x * x + y * y + z * z + w * w), 1e-12)
    return Quaternion(x=float(x / norm), y=float(y / norm), z=float(z / norm), w=float(w / norm))


def rotation_x(angle: float) -> np.ndarray:
    c = math.cos(angle)
    s = math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=float)


def load_obj_edges(path: str):
    obj_path = Path(path).expanduser()
    vertices = []
    edges = set()
    for line in obj_path.read_text(errors="ignore").splitlines():
        if line.startswith("v "):
            parts = line.split()
            vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])
        elif line.startswith("f "):
            indices = []
            for token in line.split()[1:]:
                vertex_index = int(token.split("/")[0])
                if vertex_index < 0:
                    vertex_index = len(vertices) + vertex_index
                else:
                    vertex_index -= 1
                indices.append(vertex_index)
            for start, end in zip(indices, indices[1:] + indices[:1]):
                edges.add(tuple(sorted((start, end))))

    if not vertices:
        raise ValueError(f"OBJ has no vertices: {obj_path}")
    return np.asarray(vertices, dtype=float), sorted(edges)


class NicPortProjectionNode(Node):
    """Project expected NIC port references from task CAD pose into the camera image."""

    def __init__(self):
        super().__init__("nic_port_projection_node")

        self.image_topic = self.declare_parameter("image_topic", "/cad_pose/source_image").value
        self.camera_info_topic = self.declare_parameter(
            "camera_info_topic", "/cad_pose/camera_info"
        ).value
        self.cad_pose_topic = self.declare_parameter("cad_pose_topic", "/cad_pose/pose").value
        self.overlay_topic = self.declare_parameter(
            "overlay_topic", "/cad_pose/nic_port_projection_image"
        ).value
        self.pose_array_topic = self.declare_parameter(
            "pose_array_topic", "/cad_pose/nic_port_reference_poses"
        ).value
        self.nic_obj_path = str(
            self.declare_parameter(
                "nic_obj_path",
                "aic_example_policies/aic_example_policies/obj/nic_card.obj",
            ).value
        )
        self.draw_nic_edges = bool(
            self.declare_parameter("draw_nic_edges", True).value
        )
        self.max_nic_edges = int(
            self.declare_parameter("max_nic_edges", 800).value
        )
        self.cad_pose_freshness_sec = float(
            self.declare_parameter("cad_pose_freshness_sec", 1.0).value
        )
        self.draw_entrance_points = bool(
            self.declare_parameter("draw_entrance_points", True).value
        )
        self.mount_translations = list(
            self.declare_parameter("nic_mount_translations", [0.0, 0.0, 0.0, 0.0, 0.0]).value
        )
        if len(self.mount_translations) != 5:
            raise ValueError("nic_mount_translations must contain 5 values")

        self.latest_camera_info: CameraInfo | None = None
        self.latest_cad_pose: PoseStamped | None = None
        self.latest_cad_pose_time = None
        self.nic_vertices = None
        self.nic_edges = []
        if self.draw_nic_edges:
            self.nic_vertices, self.nic_edges = load_obj_edges(self.nic_obj_path)
            if self.max_nic_edges > 0 and len(self.nic_edges) > self.max_nic_edges:
                step = max(1, len(self.nic_edges) // self.max_nic_edges)
                self.nic_edges = self.nic_edges[::step][: self.max_nic_edges]

        self.overlay_pub = self.create_publisher(Image, self.overlay_topic, 10)
        self.pose_array_pub = self.create_publisher(PoseArray, self.pose_array_topic, 10)
        self.create_subscription(Image, self.image_topic, self.image_callback, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(PoseStamped, self.cad_pose_topic, self.cad_pose_callback, 10)

        self.port_rotation_task = rotation_x(4.69895)
        self.get_logger().info(
            f"Projecting NIC port references from {self.cad_pose_topic} onto {self.overlay_topic}"
        )
        if self.draw_nic_edges:
            self.get_logger().info(
                f"Drawing {len(self.nic_edges)} NIC OBJ edges from {self.nic_obj_path}"
            )

    def camera_info_callback(self, msg: CameraInfo):
        self.latest_camera_info = msg

    def cad_pose_callback(self, msg: PoseStamped):
        self.latest_cad_pose = msg
        self.latest_cad_pose_time = self.get_clock().now()

    def _task_port_references(self):
        mount_base_x = -0.081418
        mount_ys = [-0.1745, -0.1345, -0.0945, -0.0545, -0.0145]
        mount_z = 0.012
        port_offsets = [
            ("p0", np.array([0.01295, -0.031572, 0.00501], dtype=float)),
            ("p1", np.array([-0.01025, -0.031572, 0.00501], dtype=float)),
        ]
        entrance_offset = self.port_rotation_task @ np.array([0.0, 0.0, -0.0458], dtype=float)

        refs = []
        for mount_index, mount_y in enumerate(mount_ys):
            mount = np.array(
                [
                    mount_base_x + float(self.mount_translations[mount_index]),
                    mount_y,
                    mount_z,
                ],
                dtype=float,
            )
            for port_name, port_offset in port_offsets:
                port_point = mount + port_offset
                refs.append((f"m{mount_index}{port_name}", port_point, False))
                if self.draw_entrance_points:
                    refs.append((f"m{mount_index}{port_name}e", port_point + entrance_offset, True))
        return refs

    def _task_mount_transforms(self):
        mount_base_x = -0.081418
        mount_ys = [-0.1745, -0.1345, -0.0945, -0.0545, -0.0145]
        mount_z = 0.012
        rotation = np.eye(3, dtype=float)
        transforms = []
        for mount_index, mount_y in enumerate(mount_ys):
            translation = np.array(
                [
                    mount_base_x + float(self.mount_translations[mount_index]),
                    mount_y,
                    mount_z,
                ],
                dtype=float,
            )
            transforms.append((mount_index, rotation, translation))
        return transforms

    def _camera_from_task_transform(self):
        pose = self.latest_cad_pose.pose
        rotation = quat_to_matrix(pose.orientation)
        translation = np.array(
            [pose.position.x, pose.position.y, pose.position.z],
            dtype=float,
        )
        return rotation, translation

    def _publish_pose_array(self, header, rotation_camera_task: np.ndarray, translation_camera_task: np.ndarray):
        msg = PoseArray()
        msg.header = header
        orientation = matrix_to_quat(rotation_camera_task @ self.port_rotation_task)
        for label, point_task, is_entrance in self._task_port_references():
            if is_entrance:
                continue
            point_camera = rotation_camera_task @ point_task + translation_camera_task
            pose = Pose()
            pose.position.x = float(point_camera[0])
            pose.position.y = float(point_camera[1])
            pose.position.z = float(point_camera[2])
            pose.orientation = orientation
            msg.poses.append(pose)
        self.pose_array_pub.publish(msg)

    def _project_point(self, point_camera: np.ndarray, camera_info: CameraInfo):
        if point_camera[2] <= 1e-6:
            return None
        fx = float(camera_info.k[0])
        fy = float(camera_info.k[4])
        cx = float(camera_info.k[2])
        cy = float(camera_info.k[5])
        u = fx * point_camera[0] / point_camera[2] + cx
        v = fy * point_camera[1] / point_camera[2] + cy
        return int(round(u)), int(round(v))

    def _draw_nic_edges(
        self,
        overlay: np.ndarray,
        rotation_camera_task: np.ndarray,
        translation_camera_task: np.ndarray,
    ) -> int:
        if not self.draw_nic_edges or self.nic_vertices is None:
            return 0

        drawn = 0
        for mount_index, rotation_task_nic, translation_task_nic in self._task_mount_transforms():
            vertices_task = (rotation_task_nic @ self.nic_vertices.T).T + translation_task_nic
            vertices_camera = (rotation_camera_task @ vertices_task.T).T + translation_camera_task

            for start, end in self.nic_edges:
                p0 = self._project_point(vertices_camera[start], self.latest_camera_info)
                p1 = self._project_point(vertices_camera[end], self.latest_camera_info)
                if p0 is None or p1 is None:
                    continue
                if (
                    not (-overlay.shape[1] <= p0[0] <= 2 * overlay.shape[1])
                    or not (-overlay.shape[0] <= p0[1] <= 2 * overlay.shape[0])
                    or not (-overlay.shape[1] <= p1[0] <= 2 * overlay.shape[1])
                    or not (-overlay.shape[0] <= p1[1] <= 2 * overlay.shape[0])
                ):
                    continue
                cv2.line(overlay, p0, p1, (255, 80, 0), 1, cv2.LINE_AA)
                drawn += 1

            mount_center = rotation_camera_task @ translation_task_nic + translation_camera_task
            pixel = self._project_point(mount_center, self.latest_camera_info)
            if pixel is not None:
                cv2.putText(
                    overlay,
                    f"NIC{mount_index}",
                    (pixel[0] + 8, pixel[1] + 14),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.45,
                    (255, 80, 0),
                    1,
                    cv2.LINE_AA,
                )
        return drawn

    def image_callback(self, msg: Image):
        if self.latest_camera_info is None or self.latest_cad_pose is None:
            self.get_logger().warn(
                "Waiting for camera_info and CAD task pose before projecting NIC ports",
                throttle_duration_sec=2.0,
            )
            return
        if self.latest_cad_pose_time is None or (
            self.get_clock().now() - self.latest_cad_pose_time
            > Duration(seconds=self.cad_pose_freshness_sec)
        ):
            self.get_logger().warn(
                "CAD task pose is stale; not projecting NIC ports",
                throttle_duration_sec=1.0,
            )
            return

        try:
            overlay = image_msg_to_bgr(msg)
        except ValueError as exc:
            self.get_logger().warn(str(exc), throttle_duration_sec=2.0)
            return

        rotation_camera_task, translation_camera_task = self._camera_from_task_transform()
        edge_count = self._draw_nic_edges(
            overlay,
            rotation_camera_task,
            translation_camera_task,
        )
        visible = 0
        for label, point_task, is_entrance in self._task_port_references():
            point_camera = rotation_camera_task @ point_task + translation_camera_task
            pixel = self._project_point(point_camera, self.latest_camera_info)
            if pixel is None:
                continue
            u, v = pixel
            if not (0 <= u < overlay.shape[1] and 0 <= v < overlay.shape[0]):
                continue
            visible += 1
            color = (0, 255, 0) if not is_entrance else (0, 180, 255)
            radius = 5 if not is_entrance else 3
            cv2.circle(overlay, (u, v), radius, color, -1, cv2.LINE_AA)
            cv2.putText(
                overlay,
                label,
                (u + 6, v - 6),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.35,
                color,
                1,
                cv2.LINE_AA,
            )

        self._publish_pose_array(
            self.latest_cad_pose.header,
            rotation_camera_task,
            translation_camera_task,
        )
        self.overlay_pub.publish(bgr_to_image_msg(overlay, msg.header))
        self.get_logger().info(
            f"Projected {visible} NIC reference points and {edge_count} NIC OBJ edges into the image",
            throttle_duration_sec=1.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = NicPortProjectionNode()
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
