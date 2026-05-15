#!/usr/bin/env python3
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from aic_task_interfaces.srv import IdentifyPort
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Quaternion
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from transforms3d.quaternions import qmult, quat2mat
from aic_example_policies.ros.detection_utils import (
    extract_detection_centers,
    build_candidates,
    DetectionCenter,
    PortDetectionCandidate,
)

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


# use DetectionCenter and PortDetectionCandidate from detection_utils


class PortIdentifierNode(Node):
    def __init__(self) -> None:
        super().__init__("port_identifier_node")

        if DETECTION_MSG is None:
            raise RuntimeError(
                "Could not import detection message type. "
                "Need yolo_msgs/DetectionArray or vision_msgs/Detection2DArray."
            )

        self._base_frame = str(
            self.declare_parameter("base_frame", "base_link").value
        )
        self._camera_frame = str(
            self.declare_parameter("camera_frame", "center_camera/optical").value
        )
        self._cad_pose_topic = str(
            self.declare_parameter("cad_pose_topic", "/cad_pose/pose").value
        )
        self._detections_topic = str(
            self.declare_parameter("detections_topic", "/yolo/detections").value
        )
        self._camera_info_topic = str(
            self.declare_parameter("camera_info_topic", "/center_camera/camera_info").value
        )
        self._nic_detection_class_name = str(
            self.declare_parameter("nic_detection_class_name", "nic_port").value
        )
        self._sc_detection_class_name = str(
            self.declare_parameter("sc_detection_class_name", "sc_port").value
        )
        self._detection_min_score = float(
            self.declare_parameter("detection_min_score", 0.10).value
        )
        self._detection_freshness_sec = float(
            self.declare_parameter("detection_freshness_sec", 1.0).value
        )
        self._cad_pose_freshness_sec = float(
            self.declare_parameter("cad_pose_freshness_sec", 1.0).value
        )
        self._nic_port_height_base = float(
            self.declare_parameter("nic_port_height_base", 0.017).value
        )
        self._sc_port_height_base = float(
            self.declare_parameter("sc_port_height_base", 0.0165).value
        )
        self._fixed_x_offsets = self._declare_float_list(
            "fixed_x_offsets",
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        self._max_match_error_m = float(
            self.declare_parameter("max_match_error_m", 0.03).value
        )
        self._min_sfp_y_separation_m = float(
            self.declare_parameter("min_sfp_y_separation_m", 0.002).value
        )
        self._capture_duration_sec = float(
            self.declare_parameter("capture_duration_sec", 0.6).value
        )
        self._capture_sample_period_sec = float(
            self.declare_parameter("capture_sample_period_sec", 0.05).value
        )
        self._candidate_history_sec = float(
            self.declare_parameter("candidate_history_sec", 12.0).value
        )
        self._candidate_dedup_bin_m = float(
            self.declare_parameter("candidate_dedup_bin_m", 0.005).value
        )
        self._use_history_candidates = bool(
            self.declare_parameter("use_history_candidates", True).value
        )
        self._history_requires_recent_cad_pose = bool(
            self.declare_parameter("history_requires_recent_cad_pose", True).value
        )
        self._use_cad_pose_reference = bool(
            self.declare_parameter("use_cad_pose_reference", True).value
        )
        self._identified_pose_topic = str(
            self.declare_parameter("identified_pose_topic", "/identified_port_pose").value
        )
        self._identify_port_service = str(
            self.declare_parameter("identify_port_service", "/identify_port").value
        )
        self._nic_snapshot_topic = str(
            self.declare_parameter("nic_snapshot_topic", "/identified_ports/nic_snapshot").value
        )
        self._sc_snapshot_topic = str(
            self.declare_parameter("sc_snapshot_topic", "/identified_ports/sc_snapshot").value
        )

        if len(self._fixed_x_offsets) != 7:
            raise ValueError("fixed_x_offsets must have exactly 7 values")

        self._nic_fixed_x_offsets = self._fixed_x_offsets[:5]
        self._sc_fixed_x_offsets = self._fixed_x_offsets[5:]

        self.get_logger().info(f"PortIdentifierNode initialized:")
        self.get_logger().info(f"  NIC offsets: {self._nic_fixed_x_offsets}")
        self.get_logger().info(f"  SC offsets: {self._sc_fixed_x_offsets}")
        self.get_logger().info(f"  Max match error: {self._max_match_error_m}m")
        self.get_logger().info(f"  Min Y separation: {self._min_sfp_y_separation_m}m")
        self.get_logger().info(
            f"  Candidate history: {self._candidate_history_sec}s, dedup bin={self._candidate_dedup_bin_m}m, "
            f"use_history_candidates={self._use_history_candidates}, "
            f"history_requires_recent_cad_pose={self._history_requires_recent_cad_pose}"
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._cad_pose_msg: Optional[PoseStamped] = None
        self._cad_pose_receive_time: Optional[Time] = None
        self._camera_info: Optional[CameraInfo] = None
        self._latest_detections: list[DetectionCenter] = []
        self._latest_detection_time: Optional[Time] = None
        self._nic_candidate_history: list[tuple[Time, PortDetectionCandidate]] = []
        self._sc_candidate_history: list[tuple[Time, PortDetectionCandidate]] = []

        self.create_subscription(
            PoseStamped,
            self._cad_pose_topic,
            self._cad_pose_callback,
            10,
        )
        self.create_subscription(
            CameraInfo,
            self._camera_info_topic,
            self._camera_info_callback,
            10,
        )
        self.create_subscription(
            DETECTION_MSG,
            self._detections_topic,
            self._detections_callback,
            10,
        )

        snapshot_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._identified_pose_pub = self.create_publisher(
            PoseStamped,
            self._identified_pose_topic,
            snapshot_qos,
        )
        self._nic_snapshot_pub = self.create_publisher(
            PoseArray,
            self._nic_snapshot_topic,
            snapshot_qos,
        )
        self._sc_snapshot_pub = self.create_publisher(
            PoseArray,
            self._sc_snapshot_topic,
            snapshot_qos,
        )

        self.create_service(
            IdentifyPort,
            self._identify_port_service,
            self._identify_port_cb,
        )

    def _declare_float_list(self, name: str, default: list[float]) -> list[float]:
        value = self.declare_parameter(name, default).value
        if value is None:
            return list(default)
        vector = [float(x) for x in value]
        return vector

    def _cad_pose_callback(self, msg: PoseStamped) -> None:
        self._cad_pose_msg = msg
        self._cad_pose_receive_time = self.get_clock().now()

    def _camera_info_callback(self, msg: CameraInfo) -> None:
        self._camera_info = msg

    def _detections_callback(self, msg) -> None:
        now = self.get_clock().now()
        self._latest_detections = self._extract_detection_centers(msg)
        self._latest_detection_time = now

        if self._camera_info is None or not self._latest_detections:
            return

        if self._history_requires_recent_cad_pose:
            if self._cad_pose_receive_time is None:
                return
            cad_age = now - self._cad_pose_receive_time
            if cad_age > Duration(seconds=self._cad_pose_freshness_sec):
                return

        try:
            nic_candidates = self._build_candidates(
                self._latest_detections,
                self._nic_detection_class_name,
                self._nic_port_height_base,
            )
            sc_candidates = self._build_candidates(
                self._latest_detections,
                self._sc_detection_class_name,
                self._sc_port_height_base,
            )
        except (TransformException, ValueError):
            return

        for cand in nic_candidates:
            self._nic_candidate_history.append((now, cand))
        for cand in sc_candidates:
            self._sc_candidate_history.append((now, cand))
        self._prune_candidate_history(now)

    def _extract_detection_centers(self, msg) -> list[DetectionCenter]:
        return extract_detection_centers(msg)

    def _lookup_transform(self, target_frame: str, source_frame: str):
        return self._tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            Time(),
        )

    def _transform_pose_to_base(self, pose: PoseStamped) -> PoseStamped:
        source_frame = str(pose.header.frame_id or self._base_frame)
        if source_frame == self._base_frame:
            return pose

        transform = self._lookup_transform(self._base_frame, source_frame)
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        tf_translation = np.array(
            [translation.x, translation.y, translation.z],
            dtype=float,
        )
        tf_quat = self._quat_normalize(
            (rotation.w, rotation.x, rotation.y, rotation.z)
        )
        pose_translation = np.array(
            [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z],
            dtype=float,
        )
        pose_quat = self._quat_normalize(
            (
                pose.pose.orientation.w,
                pose.pose.orientation.x,
                pose.pose.orientation.y,
                pose.pose.orientation.z,
            )
        )
        base_translation = quat2mat(tf_quat) @ pose_translation + tf_translation
        base_quat = qmult(tf_quat, pose_quat)

        transformed = PoseStamped()
        transformed.header.frame_id = self._base_frame
        transformed.header.stamp = pose.header.stamp
        transformed.pose.position.x = float(base_translation[0])
        transformed.pose.position.y = float(base_translation[1])
        transformed.pose.position.z = float(base_translation[2])
        transformed.pose.orientation.w = float(base_quat[0])
        transformed.pose.orientation.x = float(base_quat[1])
        transformed.pose.orientation.y = float(base_quat[2])
        transformed.pose.orientation.z = float(base_quat[3])
        return transformed

    def _quat_normalize(self, quat: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
        q = np.asarray(quat, dtype=float)
        norm = float(np.linalg.norm(q))
        if norm <= 1e-12:
            return (1.0, 0.0, 0.0, 0.0)
        q = q / norm
        return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))

    def _compute_common_detection_depth(
        self,
        camera_frame: str,
        port_height_base: float,
    ) -> tuple[np.ndarray, np.ndarray, float]:
        camera_in_base = self._lookup_transform(self._base_frame, camera_frame)
        translation = camera_in_base.transform.translation
        rotation = camera_in_base.transform.rotation
        base_to_camera_translation = np.array(
            [translation.x, translation.y, translation.z],
            dtype=float,
        )
        base_to_camera_rotation = quat2mat(
            self._quat_normalize(
                (rotation.w, rotation.x, rotation.y, rotation.z)
            )
        )
        common_depth = float(base_to_camera_translation[2] - port_height_base)
        if common_depth <= 0.0:
            raise ValueError(
                f"Computed non-positive common depth {common_depth:.6f} for "
                f"camera frame {camera_frame} and port height {port_height_base:.6f}"
            )
        return base_to_camera_translation, base_to_camera_rotation, common_depth

    def _build_candidates(
        self,
        detections: list[DetectionCenter],
        class_name: str,
        port_height_base: float,
    ) -> list[PortDetectionCandidate]:
        return [c for c in build_candidates(detections, self._camera_info, self._camera_frame, self._tf_buffer, self._base_frame, port_height_base, self._detection_min_score) if c.class_name == class_name]

    def _prune_candidate_history(self, now: Time) -> None:
        max_age = Duration(seconds=self._candidate_history_sec)
        self._nic_candidate_history = [
            (stamp, cand)
            for stamp, cand in self._nic_candidate_history
            if (now - stamp) <= max_age
        ]
        self._sc_candidate_history = [
            (stamp, cand)
            for stamp, cand in self._sc_candidate_history
            if (now - stamp) <= max_age
        ]

    def _deduplicate_best_candidates(
        self,
        candidates: list[PortDetectionCandidate],
    ) -> list[PortDetectionCandidate]:
        if not candidates:
            return []

        bin_size = max(self._candidate_dedup_bin_m, 1e-6)
        best_by_bin: dict[tuple[int, int, int], PortDetectionCandidate] = {}
        for cand in candidates:
            key = (
                int(round(cand.point_base[0] / bin_size)),
                int(round(cand.point_base[1] / bin_size)),
                int(round(cand.point_base[2] / bin_size)),
            )
            current = best_by_bin.get(key)
            if current is None or cand.score > current.score:
                best_by_bin[key] = cand

        return sorted(best_by_bin.values(), key=lambda item: item.score, reverse=True)

    def _collect_candidates(
        self,
        duration_sec: float,
    ) -> tuple[list[PortDetectionCandidate], list[PortDetectionCandidate]]:
        now = self.get_clock().now()
        self._prune_candidate_history(now)

        if self._use_history_candidates:
            nic_hist = [cand for _, cand in self._nic_candidate_history]
            sc_hist = [cand for _, cand in self._sc_candidate_history]
            nic_hist_unique = self._deduplicate_best_candidates(nic_hist)
            sc_hist_unique = self._deduplicate_best_candidates(sc_hist)
            self.get_logger().info(
                f"[COLLECT] History candidates raw/unique: "
                f"NIC {len(nic_hist)}/{len(nic_hist_unique)}, "
                f"SC {len(sc_hist)}/{len(sc_hist_unique)}"
            )
            if nic_hist_unique or sc_hist_unique:
                return nic_hist_unique, sc_hist_unique

        deadline = self.get_clock().now() + Duration(seconds=duration_sec)
        nic_candidates: list[PortDetectionCandidate] = []
        sc_candidates: list[PortDetectionCandidate] = []

        self.get_logger().info(f"[COLLECT] Starting {duration_sec}s capture window")

        while self.get_clock().now() < deadline and rclpy.ok():
            if self._latest_detection_time is None:
                self.get_clock().sleep_for(Duration(seconds=self._capture_sample_period_sec))
                continue

            age = self.get_clock().now() - self._latest_detection_time
            if age > Duration(seconds=self._detection_freshness_sec):
                self.get_clock().sleep_for(Duration(seconds=self._capture_sample_period_sec))
                continue

            try:
                nic_cands = self._build_candidates(
                    self._latest_detections,
                    self._nic_detection_class_name,
                    self._nic_port_height_base,
                )
                sc_cands = self._build_candidates(
                    self._latest_detections,
                    self._sc_detection_class_name,
                    self._sc_port_height_base,
                )
                self.get_logger().info(f"[COLLECT] Got {len(nic_cands)} NIC + {len(sc_cands)} SC detections")
                nic_candidates.extend(nic_cands)
                sc_candidates.extend(sc_cands)
            except (TransformException, ValueError) as exc:
                self.get_logger().warning(str(exc))

            self.get_clock().sleep_for(Duration(seconds=self._capture_sample_period_sec))

        nic_unique = self._deduplicate_best_candidates(nic_candidates)
        sc_unique = self._deduplicate_best_candidates(sc_candidates)
        self.get_logger().info(
            f"[COLLECT] Total collected raw/unique: "
            f"NIC {len(nic_candidates)}/{len(nic_unique)}, "
            f"SC {len(sc_candidates)}/{len(sc_unique)}"
        )
        return nic_unique, sc_unique

    def _nearest_offset_index(self, value: float, offsets: list[float]) -> tuple[int, float]:
        best_index = 0
        best_error = float("inf")
        for idx, offset in enumerate(offsets):
            err = abs(value - offset)
            if err < best_error:
                best_error = err
                best_index = idx
        return best_index, best_error

    def _match_nic_candidates(
        self,
        candidates: list[PortDetectionCandidate],
        cad_pose_x: float,
    ) -> dict[tuple[int, int], PortDetectionCandidate]:
        grouped: dict[int, list[PortDetectionCandidate]] = {i: [] for i in range(5)}
        
        self.get_logger().info(f"[NIC MATCH] CAD X={cad_pose_x:.6f}, offsets={[f'{o:.4f}' for o in self._nic_fixed_x_offsets]}, max_err={self._max_match_error_m:.6f}m")
        self.get_logger().info(f"[NIC MATCH] Processing {len(candidates)} candidates:")

        for i, cand in enumerate(candidates):
            x_value = cand.point_base[0]
            if self._use_cad_pose_reference:
                x_value -= cad_pose_x
            index, error = self._nearest_offset_index(x_value, self._nic_fixed_x_offsets)
            accepted = error <= self._max_match_error_m
            self.get_logger().info(f"  Cand[{i}]: X_abs={cand.point_base[0]:8.6f}, X_rel={x_value:8.6f}, Y={cand.point_base[1]:8.6f}, offset_idx={index}, error={error:.6f}m, accept={int(accepted)}")
            if error <= self._max_match_error_m:
                grouped[index].append(cand)

        mapping: dict[tuple[int, int], PortDetectionCandidate] = {}
        for card_index, group in grouped.items():
            if len(group) < 2:
                self.get_logger().info(f"[NIC CARD {card_index}] SKIP: only {len(group)} cands (need 2)")
                continue
            
            group_sorted = sorted(group, key=lambda item: item.point_base[1])
            low = group_sorted[0]
            high = group_sorted[-1]
            if low is high:
                self.get_logger().info(f"[NIC CARD {card_index}] SKIP: low==high")
                continue
            y_sep = abs(high.point_base[1] - low.point_base[1])
            if y_sep < self._min_sfp_y_separation_m:
                self.get_logger().info(f"[NIC CARD {card_index}] SKIP: Y_sep={y_sep:.6f}m < {self._min_sfp_y_separation_m}m")
                continue

            mapping[(card_index, 0)] = low
            mapping[(card_index, 1)] = high
            self.get_logger().info(f"[NIC CARD {card_index}] MATCH: port_0 Y={low.point_base[1]:.6f}, port_1 Y={high.point_base[1]:.6f}, sep={y_sep:.6f}m")

        return mapping

    def _match_sc_candidates(
        self,
        candidates: list[PortDetectionCandidate],
        cad_pose_x: float,
    ) -> dict[int, PortDetectionCandidate]:
        mapping: dict[int, PortDetectionCandidate] = {}
        errors: dict[int, float] = {}
        
        self.get_logger().info(f"[SC MATCH] CAD X={cad_pose_x:.6f}, offsets={[f'{o:.4f}' for o in self._sc_fixed_x_offsets]}, max_err={self._max_match_error_m:.6f}m")
        self.get_logger().info(f"[SC MATCH] Processing {len(candidates)} candidates:")

        for i, cand in enumerate(candidates):
            x_value = cand.point_base[0]
            if self._use_cad_pose_reference:
                x_value -= cad_pose_x
            index, error = self._nearest_offset_index(x_value, self._sc_fixed_x_offsets)
            self.get_logger().info(f"  Cand[{i}]: X_abs={cand.point_base[0]:8.6f}, X_rel={x_value:8.6f}, Y={cand.point_base[1]:8.6f}, port_idx={index}, error={error:.6f}m, score={cand.score:.3f}")
            
            if error > self._max_match_error_m:
                self.get_logger().info(f"    -> REJECT (error {error:.6f}m > max {self._max_match_error_m}m)")
                continue

            existing = mapping.get(index)
            if existing is None or error < errors.get(index, float("inf")):
                mapping[index] = cand
                errors[index] = error
                self.get_logger().info(f"    -> ASSIGN sc_port_{index} (error={error:.6f}m)")
            elif existing is not None and error == errors.get(index, float("inf")):
                if cand.score > existing.score:
                    mapping[index] = cand
                    errors[index] = error
                    self.get_logger().info(f"    -> REASSIGN sc_port_{index} (better score {cand.score:.3f} > {existing.score:.3f})")

        return mapping

    def _pose_from_candidate(
        self,
        candidate: PortDetectionCandidate,
        orientation: Quaternion,
    ) -> Pose:
        pose = Pose()
        pose.position.x = float(candidate.point_base[0])
        pose.position.y = float(candidate.point_base[1])
        pose.position.z = float(candidate.point_base[2])
        pose.orientation = orientation
        return pose

    def _rotate_quaternion_x_180(self, quat: Quaternion) -> Quaternion:
        flip_x_180 = (0.0, 1.0, 0.0, 0.0)
        q = self._quat_normalize(
            (quat.w, quat.x, quat.y, quat.z)
        )
        rotated = qmult(q, flip_x_180)
        return Quaternion(
            w=float(rotated[0]),
            x=float(rotated[1]),
            y=float(rotated[2]),
            z=float(rotated[3]),
        )

    def _publish_snapshots(
        self,
        nic_candidates: list[PortDetectionCandidate],
        sc_candidates: list[PortDetectionCandidate],
    ) -> None:
        header = Header(
            frame_id=self._base_frame,
            stamp=self.get_clock().now().to_msg(),
        )
        identity = Quaternion(w=1.0, x=0.0, y=0.0, z=0.0)

        nic_msg = PoseArray(header=header)
        nic_msg.poses = [self._pose_from_candidate(c, identity) for c in nic_candidates]
        sc_msg = PoseArray(header=header)
        sc_msg.poses = [self._pose_from_candidate(c, identity) for c in sc_candidates]

        self._nic_snapshot_pub.publish(nic_msg)
        self._sc_snapshot_pub.publish(sc_msg)

    def _parse_index(self, name: str, prefix: str) -> Optional[int]:
        if not name.startswith(prefix):
            return None
        try:
            return int(name[len(prefix):])
        except ValueError:
            return None

    def _log_tf_port_entrance_differences(
        self,
        cad_pose_base: PoseStamped,
        task,
    ) -> None:
        port_name = str(getattr(task, "port_name", ""))
        target_module = str(getattr(task, "target_module_name", ""))
        if port_name.startswith("sc_port"):
            sc_index = self._parse_index(port_name, "sc_port_")
            if sc_index is None:
                return
            frame_name = f"task_board/sc_port_{sc_index}/sc_port_base_link_entrance"
            try:
                tf_pose = self._lookup_transform(self._base_frame, frame_name)
            except Exception as exc:
                self.get_logger().warning(f"[TF DEBUG] Could not lookup {frame_name}: {exc}")
                return
            dx = float(cad_pose_base.pose.position.x - tf_pose.transform.translation.x)
            dy = float(cad_pose_base.pose.position.y - tf_pose.transform.translation.y)
            dz = float(cad_pose_base.pose.position.z - tf_pose.transform.translation.z)
            self.get_logger().info(
                f"[TF DEBUG] CAD(base) vs {frame_name}: "
                f"cad=({cad_pose_base.pose.position.x:.6f}, {cad_pose_base.pose.position.y:.6f}, {cad_pose_base.pose.position.z:.6f}), "
                f"tf=({tf_pose.transform.translation.x:.6f}, {tf_pose.transform.translation.y:.6f}, {tf_pose.transform.translation.z:.6f}), "
                f"delta=({dx:.6f}, {dy:.6f}, {dz:.6f})"
            )
            return

        card_index = self._parse_index(target_module, "nic_card_")
        if card_index is None:
            card_index = self._parse_index(target_module, "nic_card_mount_")
        sfp_index = self._parse_index(port_name, "sfp_port_")
        if card_index is None or sfp_index is None:
            return
        frame_name = f"task_board/nic_card_mount_{card_index}/sfp_port_{sfp_index}_link_entrance"
        try:
            tf_pose = self._lookup_transform(self._base_frame, frame_name)
        except Exception as exc:
            self.get_logger().warning(f"[TF DEBUG] Could not lookup {frame_name}: {exc}")
            return
        dx = float(cad_pose_base.pose.position.x - tf_pose.transform.translation.x)
        dy = float(cad_pose_base.pose.position.y - tf_pose.transform.translation.y)
        dz = float(cad_pose_base.pose.position.z - tf_pose.transform.translation.z)
        self.get_logger().info(
            f"[TF DEBUG] CAD(base) vs {frame_name}: "
            f"cad=({cad_pose_base.pose.position.x:.6f}, {cad_pose_base.pose.position.y:.6f}, {cad_pose_base.pose.position.z:.6f}), "
            f"tf=({tf_pose.transform.translation.x:.6f}, {tf_pose.transform.translation.y:.6f}, {tf_pose.transform.translation.z:.6f}), "
            f"delta=({dx:.6f}, {dy:.6f}, {dz:.6f})"
        )

    def _resolve_target_pose(
        self,
        task,
        nic_candidates: list[PortDetectionCandidate],
        sc_candidates: list[PortDetectionCandidate],
        cad_pose: PoseStamped,
    ) -> PoseStamped:
        cad_pose_base = self._transform_pose_to_base(cad_pose)
        self._log_tf_port_entrance_differences(cad_pose_base, task)
        cad_pose_x = float(cad_pose_base.pose.position.x)
        nic_map = self._match_nic_candidates(nic_candidates, cad_pose_x)
        sc_map = self._match_sc_candidates(sc_candidates, cad_pose_x)

        # Orientation selection: prefer TF entrance frame orientation when available,
        # otherwise fall back to the CAD pose orientation (available on cad_pose/pose).
        orientation = cad_pose_base.pose.orientation
        orientation_source = "CAD"
        port_name = str(getattr(task, "port_name", ""))
        target_module = str(getattr(task, "target_module_name", ""))
        try:
            if port_name.startswith("sc_port"):
                sc_index = self._parse_index(port_name, "sc_port_")
                if sc_index is not None:
                    frame_name = f"task_board/sc_port_{sc_index}/sc_port_base_link_entrance"
                    try:
                        tf_pose = self._lookup_transform(self._base_frame, frame_name)
                        orientation = tf_pose.transform.rotation
                        orientation_source = "TF"
                    except Exception:
                        # TF not available for entrance frame; keep CAD orientation
                        pass
            else:
                card_index = self._parse_index(target_module, "nic_card_")
                if card_index is None:
                    card_index = self._parse_index(target_module, "nic_card_mount_")
                sfp_index = self._parse_index(port_name, "sfp_port_")
                if card_index is not None and sfp_index is not None:
                    frame_name = f"task_board/nic_card_mount_{card_index}/sfp_port_{sfp_index}_link_entrance"
                    try:
                        tf_pose = self._lookup_transform(self._base_frame, frame_name)
                        orientation = tf_pose.transform.rotation
                        orientation_source = "TF"
                    except Exception:
                        # TF not available for entrance frame; keep CAD orientation
                        pass
        except Exception:
            # If anything unexpected happens, keep CAD orientation.
            orientation = cad_pose_base.pose.orientation
            orientation_source = "CAD"

        orientation = self._rotate_quaternion_x_180(orientation)
        orientation_source = f"{orientation_source}+X180"

        self.get_logger().info(f"[RESOLVE] Task: port_name='{port_name}', target_module='{target_module}'")
        self.get_logger().info(f"[RESOLVE] Matches: NIC={list(nic_map.keys())}, SC={list(sc_map.keys())}")
        self.get_logger().info(f"[RESOLVE] Using orientation source: {orientation_source}")

        if port_name.startswith("sc_port"):
            sc_index = self._parse_index(port_name, "sc_port_")
            self.get_logger().info(f"[RESOLVE] SC target: parsed sc_port_{sc_index}")
            if sc_index is None or sc_index not in sc_map:
                error_msg = f"No SC detection for '{port_name}' (idx={sc_index})"
                self.get_logger().warning(f"[RESOLVE] {error_msg}")
                raise ValueError(error_msg)

            pose = self._pose_from_candidate(sc_map[sc_index], orientation)
            self.get_logger().info(f"[RESOLVE] SUCCESS: SC port found")
        else:
            card_index = self._parse_index(target_module, "nic_card_")
            if card_index is None:
                card_index = self._parse_index(target_module, "nic_card_mount_")
            sfp_index = self._parse_index(port_name, "sfp_port_")
            self.get_logger().info(f"[RESOLVE] NIC target: card_index={card_index}, sfp_port_index={sfp_index}")
            if card_index is None or sfp_index is None:
                error_msg = f"Parse failed: card={card_index}, sfp={sfp_index} from '{target_module}' + '{port_name}'"
                self.get_logger().warning(f"[RESOLVE] {error_msg}")
                raise ValueError(error_msg)

            candidate = nic_map.get((card_index, sfp_index))
            if candidate is None:
                error_msg = f"No NIC match for nic_card_{card_index} sfp_port_{sfp_index}"
                self.get_logger().warning(f"[RESOLVE] {error_msg}")
                raise ValueError(error_msg)
            pose = self._pose_from_candidate(candidate, orientation)
            self.get_logger().info(f"[RESOLVE] SUCCESS: NIC port found")

        return PoseStamped(
            header=Header(
                frame_id=self._base_frame,
                stamp=self.get_clock().now().to_msg(),
            ),
            pose=pose,
        )

    def _identify_port_cb(self, request: IdentifyPort.Request, response: IdentifyPort.Response):
        response.success = False
        response.message = ""

        self.get_logger().info(f"[SERVICE] IdentifyPort called")

        if self._cad_pose_msg is None or self._cad_pose_receive_time is None:
            response.message = "No CAD pose received"
            self.get_logger().warning(f"[SERVICE] {response.message}")
            return response

        cad_age = self.get_clock().now() - self._cad_pose_receive_time
        if cad_age > Duration(seconds=self._cad_pose_freshness_sec):
            response.message = "CAD pose is stale"
            self.get_logger().warning(f"[SERVICE] {response.message}")
            return response

        if self._camera_info is None:
            response.message = "Camera info not available"
            self.get_logger().warning(f"[SERVICE] {response.message}")
            return response

        capture_duration = float(request.capture_duration_sec)
        if capture_duration <= 0.0:
            capture_duration = self._capture_duration_sec

        nic_candidates, sc_candidates = self._collect_candidates(capture_duration)
        if not nic_candidates and not sc_candidates:
            response.message = "No detections collected"
            self.get_logger().warning(f"[SERVICE] {response.message}")
            return response

        self._publish_snapshots(nic_candidates, sc_candidates)

        try:
            target_pose = self._resolve_target_pose(
                task=request.task,
                nic_candidates=nic_candidates,
                sc_candidates=sc_candidates,
                cad_pose=self._cad_pose_msg,
            )
        except ValueError as exc:
            response.message = str(exc)
            self.get_logger().warning(f"[SERVICE] Resolve failed: {response.message}")
            return response

        response.success = True
        response.message = "ok"
        response.port_pose = target_pose
        self._identified_pose_pub.publish(target_pose)
        self.get_logger().info(f"[SERVICE] SUCCESS: Published identified_port_pose at ({target_pose.pose.position.x:.6f}, {target_pose.pose.position.y:.6f}, {target_pose.pose.position.z:.6f})")
        return response


def main() -> None:
    rclpy.init()
    node = PortIdentifierNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
