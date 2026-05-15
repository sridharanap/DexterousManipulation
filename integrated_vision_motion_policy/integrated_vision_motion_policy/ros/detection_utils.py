from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from transforms3d.quaternions import quat2mat


@dataclass
class DetectionCenter:
    u: float
    v: float
    class_name: str
    score: float
    width: float
    height: float


@dataclass
class PortDetectionCandidate:
    class_name: str
    score: float
    width: float
    height: float
    u: float
    v: float
    point_camera: tuple[float, float, float]
    point_base: tuple[float, float, float]


def extract_detection_centers(msg) -> List[DetectionCenter]:
    out: List[DetectionCenter] = []
    for det in getattr(msg, "detections", []):
        class_name = str(getattr(det, "class_name", ""))
        score = float(getattr(det, "score", 0.0))

        if (not class_name or score <= 0.0) and hasattr(det, "results"):
            results = getattr(det, "results", [])
            if results:
                hypothesis = getattr(results[0], "hypothesis", results[0])
                class_name = str(getattr(hypothesis, "class_id", class_name))
                score = float(getattr(hypothesis, "score", score))

        bbox = getattr(det, "bbox", None)
        if bbox is None:
            continue

        center = getattr(bbox, "center", None)
        size = getattr(bbox, "size", None)
        if center is None or size is None:
            continue

        if hasattr(center, "position"):
            u = float(center.position.x)
            v = float(center.position.y)
        else:
            u = float(getattr(center, "x", 0.0))
            v = float(getattr(center, "y", 0.0))

        width = float(getattr(size, "x", getattr(bbox, "size_x", 0.0)))
        height = float(getattr(size, "y", getattr(bbox, "size_y", 0.0)))
        out.append(DetectionCenter(u=u, v=v, class_name=class_name, score=score, width=width, height=height))

    return out


def compute_common_detection_depth(tf_buffer, base_frame: str, camera_frame: str, port_height_base: float) -> Tuple[np.ndarray, np.ndarray, float]:
    camera_in_base = tf_buffer.lookup_transform(base_frame, camera_frame, Time())
    translation = camera_in_base.transform.translation
    rotation = camera_in_base.transform.rotation
    base_to_camera_translation = np.array([translation.x, translation.y, translation.z], dtype=float)
    base_to_camera_rotation = quat2mat((rotation.w, rotation.x, rotation.y, rotation.z))
    common_depth = float(base_to_camera_translation[2] - port_height_base)
    if common_depth <= 0.0:
        raise ValueError(f"Computed non-positive common depth {common_depth:.6f} for camera frame {camera_frame} and port height {port_height_base:.6f}")
    return base_to_camera_translation, base_to_camera_rotation, common_depth


def build_candidates(detections: List[DetectionCenter], cam: CameraInfo, camera_frame: str, tf_buffer, base_frame: str, port_height_base: float, min_score: float) -> List[PortDetectionCandidate]:
    if cam is None:
        raise ValueError("Camera info not available")

    fx = float(cam.k[0])
    fy = float(cam.k[4])
    cx = float(cam.k[2])
    cy = float(cam.k[5])
    if min(abs(fx), abs(fy)) <= 1e-12:
        raise ValueError("Camera intrinsics are invalid for backprojection")

    camera_frame_actual = cam.header.frame_id or camera_frame
    base_to_camera_translation, base_to_camera_rotation, common_depth = compute_common_detection_depth(tf_buffer, base_frame, camera_frame_actual, port_height_base)

    out: List[PortDetectionCandidate] = []
    for det in detections:
        if det.score < min_score:
            continue
        x = (det.u - cx) * common_depth / fx
        y = (det.v - cy) * common_depth / fy
        point_camera = np.array([x, y, common_depth], dtype=float)
        point_base = (base_to_camera_rotation @ point_camera) + base_to_camera_translation
        out.append(PortDetectionCandidate(
            class_name=det.class_name,
            score=det.score,
            width=det.width,
            height=det.height,
            u=det.u,
            v=det.v,
            point_camera=(float(point_camera[0]), float(point_camera[1]), float(point_camera[2])),
            point_base=(float(point_base[0]), float(point_base[1]), float(point_base[2])),
        ))

    return out
