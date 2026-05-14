from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np
from aic_control_interfaces.msg import MotionUpdate, TrajectoryGenerationMode
from geometry_msgs.msg import Pose, PoseStamped, Twist, Vector3, Wrench
from rclpy.duration import Duration
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from tf2_ros import TransformException
from transforms3d.quaternions import mat2quat, quat2mat

from .controller import controller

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


class merged_policy(controller):
    """Hybrid policy:
    1. Vision-guided clearance/search until CAD match succeeds.
    2. Existing GT-based staging and insertion from controller.py.
    """

    def __init__(self, parent_node):
        super().__init__(parent_node)

        self._cad_pose_topic = str(
            parent_node.declare_parameter(
                "merged_policy_cad_pose_topic", "/cad_pose/pose"
            ).value
        )
        self._clearance_search_height_z = float(
            parent_node.declare_parameter(
                "merged_policy_clearance_search_height_z", 0.35
            ).value
        )
        self._clearance_search_timeout_sec = float(
            parent_node.declare_parameter(
                "merged_policy_clearance_search_timeout_sec", 12.0
            ).value
        )
        self._cad_pose_freshness_sec = float(
            parent_node.declare_parameter(
                "merged_policy_cad_pose_freshness_sec", 1.0
            ).value
        )
        self._cad_pose_required_matches = int(
            parent_node.declare_parameter(
                "merged_policy_cad_pose_required_matches", 1
            ).value
        )
        self._search_publish_rate_hz = float(
            parent_node.declare_parameter(
                "merged_policy_search_publish_rate_hz", 20.0
            ).value
        )
        self._search_dark_threshold = int(
            parent_node.declare_parameter(
                "merged_policy_search_dark_threshold", 80
            ).value
        )
        self._search_bw_percent_threshold = float(
            parent_node.declare_parameter(
                "merged_policy_search_bw_percent_threshold", 0.60
            ).value
        )
        self._search_xy_velocity_gain = float(
            parent_node.declare_parameter(
                "merged_policy_search_xy_velocity_gain", 2.0
            ).value
        )
        self._search_min_xy_velocity = float(
            parent_node.declare_parameter(
                "merged_policy_search_min_xy_velocity", 0.03
            ).value
        )
        self._search_max_xy_velocity = float(
            parent_node.declare_parameter(
                "merged_policy_search_max_xy_velocity", 0.20
            ).value
        )
        self._search_full_dark_fraction = float(
            parent_node.declare_parameter(
                "merged_policy_search_full_dark_fraction", 0.95
            ).value
        )
        self._search_hold_z_tolerance_m = float(
            parent_node.declare_parameter(
                "merged_policy_search_hold_z_tolerance_m", 0.01
            ).value
        )
        self._search_z_velocity_gain = float(
            parent_node.declare_parameter(
                "merged_policy_search_z_velocity_gain", 2.0
            ).value
        )
        self._search_min_z_velocity = float(
            parent_node.declare_parameter(
                "merged_policy_search_min_z_velocity", 0.03
            ).value
        )
        self._search_max_z_velocity = float(
            parent_node.declare_parameter(
                "merged_policy_search_max_z_velocity", 0.20
            ).value
        )
        self._search_controlled_frame = str(
            parent_node.declare_parameter(
                "merged_policy_search_controlled_frame", "center_camera/optical"
            ).value
        )
        self._search_reference_frame = str(
            parent_node.declare_parameter(
                "merged_policy_search_reference_frame", self._BASE_FRAME
            ).value
        )
        self._search_orientation_velocity_gain = float(
            parent_node.declare_parameter(
                "merged_policy_search_orientation_velocity_gain", 2.0
            ).value
        )
        self._search_min_angular_velocity = float(
            parent_node.declare_parameter(
                "merged_policy_search_min_angular_velocity", 0.05
            ).value
        )
        self._search_max_angular_velocity = float(
            parent_node.declare_parameter(
                "merged_policy_search_max_angular_velocity", 0.50
            ).value
        )
        self._search_orientation_tolerance_rad = float(
            parent_node.declare_parameter(
                "merged_policy_search_orientation_tolerance_rad", 0.08
            ).value
        )
        self._detections_topic = str(
            parent_node.declare_parameter(
                "merged_policy_detections_topic", "/yolo/detections"
            ).value
        )
        self._detection_min_score = float(
            parent_node.declare_parameter(
                "merged_policy_detection_min_score", 0.10
            ).value
        )
        self._detection_freshness_sec = float(
            parent_node.declare_parameter(
                "merged_policy_detection_freshness_sec", 1.0
            ).value
        )
        self._nic_detection_class_name = str(
            parent_node.declare_parameter(
                "merged_policy_nic_detection_class_name", "nic_port"
            ).value
        )
        self._sc_detection_class_name = str(
            parent_node.declare_parameter(
                "merged_policy_sc_detection_class_name", "sc_port"
            ).value
        )
        self._search_camera_frame = str(
            parent_node.declare_parameter(
                "merged_policy_search_camera_frame", "center_camera/optical"
            ).value
        )
        self._nic_port_height_base = float(
            parent_node.declare_parameter(
                "merged_policy_nic_port_height_base", 0.017
            ).value
        )
        self._sc_port_height_base = float(
            parent_node.declare_parameter(
                "merged_policy_sc_port_height_base", 0.0165
            ).value
        )
        self._require_target_detection_before_staging = bool(
            parent_node.declare_parameter(
                "merged_policy_require_target_detection_before_staging", False
            ).value
        )
        self._search_stiffness = self._declare_six_vector(
            parent_node,
            "merged_policy_search_stiffness",
            [85.0, 85.0, 85.0, 85.0, 85.0, 85.0],
        )
        self._search_damping = self._declare_six_vector(
            parent_node,
            "merged_policy_search_damping",
            [75.0, 75.0, 75.0, 75.0, 75.0, 75.0],
        )
        self._search_wrench_feedback_gains = self._declare_six_vector(
            parent_node,
            "merged_policy_search_wrench_feedback_gains",
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )
        self._post_cad_stop_timeout_sec = float(
            parent_node.declare_parameter(
                "merged_policy_post_cad_stop_timeout_sec", 1.5
            ).value
        )
        self._post_cad_stop_hold_sec = float(
            parent_node.declare_parameter(
                "merged_policy_post_cad_stop_hold_sec", 0.10
            ).value
        )

        self._cad_pose_msg: PoseStamped | None = None
        self._cad_pose_receive_time = None
        self._cad_pose_sequence = 0
        self._latest_detections: list[DetectionCenter] = []
        self._latest_detection_receive_time = None
        self._latest_target_candidates: list[PortDetectionCandidate] = []
        self._last_candidate_update_time = None
        self._active_detection_class_name: str | None = None

        self._parent_node.create_subscription(
            PoseStamped,
            self._cad_pose_topic,
            self._cad_pose_callback,
            10,
        )
        if DETECTION_MSG is None:
            self.get_logger().warn(
                "Could not import detection message type for YOLO detections. "
                "Target port detections will be disabled."
            )
        else:
            self._parent_node.create_subscription(
                DETECTION_MSG,
                self._detections_topic,
                self._detections_callback,
                10,
            )

    def _cad_pose_callback(self, msg: PoseStamped) -> None:
        self._cad_pose_msg = msg
        self._cad_pose_receive_time = self.time_now()
        self._cad_pose_sequence += 1

    def _detections_callback(self, msg) -> None:
        self._latest_detections = self._extract_detection_centers(msg)
        self._latest_detection_receive_time = self.time_now()

    def _image_msg_to_gray(self, msg: Image) -> np.ndarray:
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
            return np.ndarray(
                (msg.height, msg.width), dtype=np.uint8, buffer=msg.data
            ).copy()

        image = np.ndarray(
            (msg.height, msg.width, channels), dtype=np.uint8, buffer=msg.data
        )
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

    def _gray_to_black_white(self, gray: np.ndarray) -> np.ndarray:
        white_cutoff = int(round(255.0 * self._search_bw_percent_threshold))
        dark_cutoff = int(round(255.0 * (1.0 - self._search_bw_percent_threshold)))

        black_white = np.where(gray >= 128, 255, 0).astype(np.uint8)
        black_white[gray >= white_cutoff] = 255
        black_white[gray <= dark_cutoff] = 0
        return black_white

    def _scale_search_velocity(self, offset: float) -> float:
        velocity = float(
            np.clip(
                self._search_xy_velocity_gain * offset,
                -self._search_max_xy_velocity,
                self._search_max_xy_velocity,
            )
        )
        if velocity == 0.0:
            return 0.0
        if abs(velocity) < self._search_min_xy_velocity:
            return float(math.copysign(self._search_min_xy_velocity, velocity))
        return velocity

    def _scale_search_z_velocity(self, z_error: float) -> float:
        if abs(z_error) <= self._search_hold_z_tolerance_m:
            return 0.0

        velocity = float(
            np.clip(
                self._search_z_velocity_gain * z_error,
                -self._search_max_z_velocity,
                self._search_max_z_velocity,
            )
        )
        if velocity == 0.0:
            return 0.0
        if abs(velocity) < self._search_min_z_velocity:
            return float(math.copysign(self._search_min_z_velocity, velocity))
        return velocity

    def _scale_search_angular_velocity(self, angular_velocity: np.ndarray) -> np.ndarray:
        magnitude = float(np.linalg.norm(angular_velocity))
        if magnitude <= self._EPS:
            return np.zeros(3, dtype=float)
        if magnitude > self._search_max_angular_velocity:
            angular_velocity = angular_velocity * (
                self._search_max_angular_velocity / magnitude
            )
            magnitude = self._search_max_angular_velocity
        if magnitude < self._search_min_angular_velocity:
            angular_velocity = angular_velocity * (
                self._search_min_angular_velocity / max(magnitude, self._EPS)
            )
        return angular_velocity

    def _rotate_tcp_linear_velocity_to_base(
        self,
        observation,
        tcp_linear_velocity: np.ndarray,
    ) -> np.ndarray:
        rot = quat2mat(self._quat_from_pose(observation.controller_state.tcp_pose))
        return rot @ tcp_linear_velocity

    def _build_topdown_tcp_quaternion(self):
        tcp_to_controlled = self._lookup_transform(
            "gripper/tcp",
            self._search_controlled_frame,
        )
        r_tcp_controlled = quat2mat(
            self._quat_from_transform(tcp_to_controlled.transform)
        )

        if self._search_reference_frame == self._BASE_FRAME:
            r_base_reference = np.eye(3, dtype=float)
        else:
            base_to_reference = self._lookup_transform(
                self._BASE_FRAME,
                self._search_reference_frame,
            )
            r_base_reference = quat2mat(
                self._quat_from_transform(base_to_reference.transform)
            )

        x_ref = r_base_reference[:, 0]
        x_ref = x_ref / max(np.linalg.norm(x_ref), self._EPS)
        z_ref = r_base_reference[:, 2]
        z_ref = z_ref / max(np.linalg.norm(z_ref), self._EPS)

        z_des = -z_ref
        x_temp = x_ref - np.dot(x_ref, z_des) * z_des
        if np.linalg.norm(x_temp) < 1e-8:
            x_temp = np.array([1.0, 0.0, 0.0], dtype=float)
            x_temp = x_temp - np.dot(x_temp, z_des) * z_des
        x_des = x_temp / max(np.linalg.norm(x_temp), self._EPS)
        y_des = np.cross(z_des, x_des)
        y_des = y_des / max(np.linalg.norm(y_des), self._EPS)

        r_base_controlled_desired = np.column_stack((x_des, y_des, z_des))
        r_base_tcp_desired = r_base_controlled_desired @ r_tcp_controlled.T
        return self._quat_normalize(mat2quat(r_base_tcp_desired))

    def _build_search_angular_velocity_base(self, observation) -> np.ndarray:
        desired_quat = self._build_topdown_tcp_quaternion()
        measured_quat = self._quat_from_pose(observation.controller_state.tcp_pose)
        q_error = self._quat_multiply(
            desired_quat,
            self._quat_conjugate(measured_quat),
        )
        rotvec_error = np.asarray(self._quat_log_map(q_error), dtype=float)
        orientation_error_angle = float(np.linalg.norm(rotvec_error))
        if orientation_error_angle <= self._search_orientation_tolerance_rad:
            return np.zeros(3, dtype=float)

        rotvec_rate = (
            self._search_orientation_velocity_gain * rotvec_error
        )
        angular_velocity = self._rotation_vector_rate_to_angular_velocity(
            rotvec_error,
            rotvec_rate,
        )
        return self._scale_search_angular_velocity(angular_velocity)

    def _extract_detection_centers(self, msg) -> list[DetectionCenter]:
        detections: list[DetectionCenter] = []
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
            detections.append(
                DetectionCenter(
                    u=u,
                    v=v,
                    class_name=class_name,
                    score=score,
                    width=width,
                    height=height,
                )
            )
        return detections

    def _task_detection_spec(self, task) -> tuple[str, float]:
        port_name = str(getattr(task, "port_name", ""))
        port_type = str(getattr(task, "port_type", "")).lower()
        target_module_name = str(getattr(task, "target_module_name", ""))

        if port_name.startswith("sc_port") or port_type.startswith("sc"):
            return self._sc_detection_class_name, self._sc_port_height_base
        if target_module_name.startswith("sc_port"):
            return self._sc_detection_class_name, self._sc_port_height_base
        return self._nic_detection_class_name, self._nic_port_height_base

    def _camera_frame_for_observation(self, observation) -> str:
        header = getattr(observation.center_camera_info, "header", None)
        frame_id = getattr(header, "frame_id", "")
        return str(frame_id) if frame_id else self._search_camera_frame

    def _compute_common_detection_depth(
        self,
        camera_frame: str,
        port_height_base: float,
    ) -> tuple[np.ndarray, np.ndarray, float]:
        camera_in_base = self._lookup_transform(self._BASE_FRAME, camera_frame)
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

    def _update_target_detection_candidates(self, observation, task) -> None:
        if self._latest_detection_receive_time is None:
            return

        expected_class_name, port_height_base = self._task_detection_spec(task)
        self._active_detection_class_name = expected_class_name
        detection_age = self.time_now() - self._latest_detection_receive_time
        if detection_age > Duration(seconds=self._detection_freshness_sec):
            self._latest_target_candidates = []
            return

        detections = [
            det
            for det in self._latest_detections
            if det.class_name == expected_class_name
            and det.score >= self._detection_min_score
        ]
        if not detections:
            self._latest_target_candidates = []
            return

        cam = observation.center_camera_info
        fx = float(cam.k[0])
        fy = float(cam.k[4])
        cx = float(cam.k[2])
        cy = float(cam.k[5])
        if min(abs(fx), abs(fy)) <= self._EPS:
            self.get_logger().warn(
                "Center camera intrinsics are invalid for port detection backprojection",
                throttle_duration_sec=1.0,
            )
            return

        camera_frame = self._camera_frame_for_observation(observation)
        base_to_camera_translation, base_to_camera_rotation, common_depth = (
            self._compute_common_detection_depth(
                camera_frame=camera_frame,
                port_height_base=port_height_base,
            )
        )

        candidates: list[PortDetectionCandidate] = []
        for det in sorted(detections, key=lambda item: item.score, reverse=True):
            x = (det.u - cx) * common_depth / fx
            y = (det.v - cy) * common_depth / fy
            point_camera = np.array([x, y, common_depth], dtype=float)
            point_base = (base_to_camera_rotation @ point_camera) + base_to_camera_translation
            candidates.append(
                PortDetectionCandidate(
                    class_name=det.class_name,
                    score=det.score,
                    width=det.width,
                    height=det.height,
                    u=det.u,
                    v=det.v,
                    point_camera=(
                        float(point_camera[0]),
                        float(point_camera[1]),
                        float(point_camera[2]),
                    ),
                    point_base=(
                        float(point_base[0]),
                        float(point_base[1]),
                        float(point_base[2]),
                    ),
                )
            )

        self._latest_target_candidates = candidates
        self._last_candidate_update_time = self.time_now()

    def _has_recent_target_candidates(self) -> bool:
        if not self._latest_target_candidates or self._last_candidate_update_time is None:
            return False
        age = self.time_now() - self._last_candidate_update_time
        return age <= Duration(seconds=self._detection_freshness_sec)

    def _build_search_linear_velocity_base(self, observation) -> np.ndarray:
        tcp_linear_velocity = np.zeros(3, dtype=float)
        current_z = float(observation.controller_state.tcp_pose.position.z)
        z_error = self._clearance_search_height_z - current_z
        base_z_velocity = self._scale_search_z_velocity(z_error)

        gray = self._image_msg_to_gray(observation.center_image)
        black_white = self._gray_to_black_white(gray)
        dark_mask = black_white <= self._search_dark_threshold
        dark_fraction = float(np.count_nonzero(dark_mask)) / float(dark_mask.size)

        if dark_fraction >= self._search_full_dark_fraction or not np.any(dark_mask):
            base_linear_velocity = self._rotate_tcp_linear_velocity_to_base(
                observation=observation,
                tcp_linear_velocity=tcp_linear_velocity,
            )
            base_linear_velocity[2] = base_z_velocity
            return base_linear_velocity

        y_indices, x_indices = np.nonzero(dark_mask)
        center_x = (black_white.shape[1] - 1) * 0.5
        center_y = (black_white.shape[0] - 1) * 0.5

        offset_x = (float(np.mean(x_indices)) - center_x) / max(center_x, 1.0)
        offset_y = (float(np.mean(y_indices)) - center_y) / max(center_y, 1.0)
        tcp_linear_velocity[0] = self._scale_search_velocity(offset_x)
        tcp_linear_velocity[1] = self._scale_search_velocity(offset_y)

        base_linear_velocity = self._rotate_tcp_linear_velocity_to_base(
            observation=observation,
            tcp_linear_velocity=tcp_linear_velocity,
        )
        base_linear_velocity[2] = base_z_velocity
        return base_linear_velocity

    def _publish_search_velocity_target(
        self,
        move_robot,
        base_linear_velocity: np.ndarray,
        base_angular_velocity: np.ndarray,
    ) -> None:
        motion_update = MotionUpdate(
            header=Header(
                frame_id=self._BASE_FRAME,
                stamp=self._parent_node.get_clock().now().to_msg(),
            ),
            velocity=Twist(
                linear=Vector3(
                    x=float(base_linear_velocity[0]),
                    y=float(base_linear_velocity[1]),
                    z=float(base_linear_velocity[2]),
                ),
                angular=Vector3(
                    x=float(base_angular_velocity[0]),
                    y=float(base_angular_velocity[1]),
                    z=float(base_angular_velocity[2]),
                ),
            ),
            target_stiffness=np.diag(self._search_stiffness).flatten().tolist(),
            target_damping=np.diag(self._search_damping).flatten().tolist(),
            feedforward_wrench_at_tip=Wrench(
                force=Vector3(x=0.0, y=0.0, z=0.0),
                torque=Vector3(x=0.0, y=0.0, z=0.0),
            ),
            wrench_feedback_gains_at_tip=list(self._search_wrench_feedback_gains),
            trajectory_generation_mode=TrajectoryGenerationMode(
                mode=TrajectoryGenerationMode.MODE_VELOCITY
            ),
        )
        move_robot(motion_update=motion_update)

    def _stop_search_motion(self, move_robot) -> None:
        self._publish_search_velocity_target(
            move_robot,
            np.zeros(3, dtype=float),
            np.zeros(3, dtype=float),
        )

    def _wait_for_search_stop(
        self,
        get_observation,
        move_robot,
    ) -> bool:
        config = self._phase_configs["staging"]
        deadline = self.time_now() + Duration(seconds=self._post_cad_stop_timeout_sec)
        hold_start_time = None

        while self.time_now() < deadline:
            self._stop_search_motion(move_robot)
            observation = self._get_latest_observation(get_observation, timeout_sec=0.25)
            if observation is None:
                return False

            twist = observation.controller_state.tcp_velocity
            linear_speed = float(
                np.linalg.norm([twist.linear.x, twist.linear.y, twist.linear.z])
            )
            angular_speed = float(
                np.linalg.norm([twist.angular.x, twist.angular.y, twist.angular.z])
            )

            if (
                linear_speed <= config.linear_speed_tolerance
                and angular_speed <= config.angular_speed_tolerance
            ):
                if hold_start_time is None:
                    hold_start_time = self.time_now()
                hold_duration = self.time_now() - hold_start_time
                if hold_duration >= Duration(seconds=self._post_cad_stop_hold_sec):
                    return True
            else:
                hold_start_time = None

            self.sleep_for(self._dt)

        self.get_logger().warn(
            "CAD match acquired, but TCP did not settle to near-zero velocity "
            f"within {self._post_cad_stop_timeout_sec:.2f}s"
        )
        return False

    def _has_recent_cad_match(self, start_sequence: int) -> bool:
        if self._cad_pose_msg is None or self._cad_pose_receive_time is None:
            return False
        if (self._cad_pose_sequence - start_sequence) < self._cad_pose_required_matches:
            return False
        age = self.time_now() - self._cad_pose_receive_time
        return age <= Duration(seconds=self._cad_pose_freshness_sec)

    def _move_to_clearance_search_height(
        self,
        get_observation,
        move_robot,
    ) -> bool:
        observation = self._get_latest_observation(get_observation, timeout_sec=0.5)
        if observation is None:
            return False

        current_pose = observation.controller_state.tcp_pose
        target_pose = Pose()
        target_pose.position.x = current_pose.position.x
        target_pose.position.y = current_pose.position.y
        target_pose.position.z = self._clearance_search_height_z
        target_pose.orientation = current_pose.orientation

        config = self._phase_configs["clearance"]
        integral_velocity = np.zeros(self._DOFS, dtype=float)
        self.get_logger().info(
            f"Moving to clearance search height z={self._clearance_search_height_z:.3f} m"
        )
        return self._settle_phase_target(
            phase_name="clearance",
            goal_pose=target_pose,
            config=config,
            integral_velocity=integral_velocity,
            get_observation=get_observation,
            move_robot=move_robot,
        )

    def _execute_clearance_search_phase(
        self,
        get_observation,
        move_robot,
    ) -> bool:
        start_sequence = self._cad_pose_sequence
        deadline = self.time_now() + Duration(
            seconds=self._clearance_search_timeout_sec
        )
        sleep_period = 1.0 / max(self._search_publish_rate_hz, 1.0)

        self.get_logger().info(
            f"Starting CAD-guided clearance search with parallel ascent to "
            f"z={self._clearance_search_height_z:.3f} m for up to "
            f"{self._clearance_search_timeout_sec:.2f}s on {self._cad_pose_topic}"
        )

        while self.time_now() < deadline:
            observation = self._get_latest_observation(get_observation, timeout_sec=0.25)
            if observation is None:
                self._stop_search_motion(move_robot)
                return False

            try:
                self._update_target_detection_candidates(observation, self._task)
            except (TransformException, ValueError) as exc:
                self.get_logger().warn(str(exc), throttle_duration_sec=1.0)

            if self._has_recent_cad_match(start_sequence):
                if (
                    self._require_target_detection_before_staging
                    and not self._has_recent_target_candidates()
                ):
                    self.get_logger().info(
                        "CAD match acquired, but waiting for target-class detections "
                        f"for {self._active_detection_class_name}"
                    )
                else:
                    if not self._has_recent_target_candidates():
                        self.get_logger().warn(
                            "CAD match acquired without fresh target-class detections; "
                            "continuing to GT staging using the existing fallback path"
                        )
                    else:
                        top_candidate = self._latest_target_candidates[0]
                        self.get_logger().info(
                            "CAD match acquired with target detection "
                            f"{top_candidate.class_name} score={top_candidate.score:.3f} "
                            f"base_point={top_candidate.point_base}"
                        )
                    self.get_logger().info(
                        "Stopping clearance search and waiting for near-zero TCP "
                        "velocity before GT staging"
                    )
                    return self._wait_for_search_stop(
                        get_observation=get_observation,
                        move_robot=move_robot,
                    )

            try:
                base_linear_velocity = self._build_search_linear_velocity_base(observation)
            except ValueError as exc:
                self.get_logger().warn(str(exc), throttle_duration_sec=1.0)
                base_linear_velocity = np.zeros(3, dtype=float)
                current_z = float(observation.controller_state.tcp_pose.position.z)
                z_error = self._clearance_search_height_z - current_z
                base_linear_velocity[2] = self._scale_search_z_velocity(z_error)

            try:
                base_angular_velocity = self._build_search_angular_velocity_base(
                    observation
                )
            except TransformException as exc:
                self.get_logger().warn(str(exc), throttle_duration_sec=1.0)
                base_angular_velocity = np.zeros(3, dtype=float)

            self._publish_search_velocity_target(
                move_robot,
                base_linear_velocity,
                base_angular_velocity,
            )
            self.sleep_for(sleep_period)

        self._stop_search_motion(move_robot)
        self.get_logger().warn(
            f"Timed out waiting for CAD match on {self._cad_pose_topic}"
        )
        return False

    def insert_cable(
        self,
        task,
        get_observation,
        move_robot,
        send_feedback,
    ) -> bool:
        self._task = task
        self._active_detection_class_name = self._task_detection_spec(task)[0]
        self.get_logger().info(f"merged_policy.insert_cable() task: {task}")
        self.get_logger().info(
            f"Using target detection class '{self._active_detection_class_name}' "
            "during clearance"
        )
        self._start_run_artifacts(task)
        success = False

        try:
            if self._wait_for_observation(get_observation) is None:
                return False

            send_feedback("phase 1: clearance / cad search")
            if not self._execute_clearance_search_phase(
                get_observation=get_observation,
                move_robot=move_robot,
            ):
                return False

            port_frame = f"task_board/{task.target_module_name}/{task.port_name}_link"
            plug_frame = f"{task.cable_name}/{task.plug_name}_link"
            for frame in [port_frame, plug_frame]:
                if not self._wait_for_tf(self._BASE_FRAME, frame):
                    return False

            for phase_name, feedback_text in [
                ("staging", "phase 2: staging"),
                ("insertion", "phase 3: insertion"),
            ]:
                send_feedback(feedback_text)
                if not self._execute_ruckig_phase(
                    phase_name=phase_name,
                    task=task,
                    get_observation=get_observation,
                    move_robot=move_robot,
                ):
                    return False

            self.get_logger().info("merged_policy.insert_cable() exiting...")
            success = True
            return True
        except TransformException as ex:
            self.get_logger().warn(f"TF lookup failed in merged_policy: {ex}")
            return False
        finally:
            self._stop_search_motion(move_robot)
            self._finish_run_artifacts(success)
