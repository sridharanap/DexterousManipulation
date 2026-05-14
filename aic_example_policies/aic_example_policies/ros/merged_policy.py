from __future__ import annotations

import math

import numpy as np
from aic_control_interfaces.msg import MotionUpdate, TrajectoryGenerationMode
from geometry_msgs.msg import Pose, PoseStamped, Twist, Vector3, Wrench
from rclpy.duration import Duration
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from tf2_ros import TransformException

from .controller import controller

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

        self._parent_node.create_subscription(
            PoseStamped,
            self._cad_pose_topic,
            self._cad_pose_callback,
            10,
        )

    def _cad_pose_callback(self, msg: PoseStamped) -> None:
        self._cad_pose_msg = msg
        self._cad_pose_receive_time = self.time_now()
        self._cad_pose_sequence += 1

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

    def _rotate_tcp_linear_velocity_to_base(
        self,
        observation,
        tcp_linear_velocity: np.ndarray,
    ) -> np.ndarray:
        q = observation.controller_state.tcp_pose.orientation
        x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)

        rot = np.array(
            [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
                [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
                [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
            ],
            dtype=float,
        )
        return rot @ tcp_linear_velocity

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

    def _publish_search_velocity_target(self, move_robot, base_linear_velocity: np.ndarray) -> None:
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
                angular=Vector3(x=0.0, y=0.0, z=0.0),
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
        self._publish_search_velocity_target(move_robot, np.zeros(3, dtype=float))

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

            if self._has_recent_cad_match(start_sequence):
                self.get_logger().info(
                    "CAD match acquired; stopping clearance search and waiting for "
                    "near-zero TCP velocity before GT staging"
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

            self._publish_search_velocity_target(move_robot, base_linear_velocity)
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
        self.get_logger().info(f"merged_policy.insert_cable() task: {task}")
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
