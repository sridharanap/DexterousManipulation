from dataclasses import dataclass
from datetime import datetime
import csv
import json
import math
import os
from pathlib import Path

import numpy as np
from ruckig import InputParameter, OutputParameter, Result, Ruckig, Synchronization
from transforms3d.quaternions import (
    qconjugate, 
    qmult,
    quat2mat,
    quat2axangle,
    axangle2quat,
)

from aic_control_interfaces.msg import MotionUpdate, TrajectoryGenerationMode
from aic_model.policy import (
    GetObservationCallback,
    MoveRobotCallback,
    Policy,
    SendFeedbackCallback,
)
from aic_task_interfaces.msg import Task
from geometry_msgs.msg import Point, Pose, Quaternion, Transform, Twist, Vector3, Wrench
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import Header
from tf2_ros import TransformException


QuaternionTuple = tuple[float, float, float, float]  # Stored as (w, x, y, z).


@dataclass(frozen=True)
class PhaseConfig:
    """Everything needed to track one semantic phase."""

    offset_from_port_z: float
    max_velocity: list[float]
    max_acceleration: list[float]
    max_jerk: list[float]
    stiffness: list[float]
    damping: list[float]
    wrench_feedback_gains: list[float]
    outer_p_gain: list[float]
    outer_i_gain: list[float]
    # integral_velocity_limit: list[float]
    command_velocity_limit: list[float]
    position_tolerance_m: float
    orientation_tolerance_rad: float
    linear_speed_tolerance: float
    angular_speed_tolerance: float
    convergence_hold_time_sec: float
    convergence_timeout_sec: float


@dataclass(frozen=True)
class ReferenceSample:
    """One sampled Ruckig reference expressed as pose plus base-frame twist."""

    pose: Pose
    velocity: np.ndarray
    acceleration: np.ndarray
    jerk: np.ndarray
    phase_time: float


class controller(Policy):
    """Three-phase Ruckig policy with outer PI velocity servo tracking coupled
    with the existing inner Cartesian Impedence controller.

    Control structure:
      1. Ruckig plans a point-to-point reference for each semantic phase.
      2. An outer Cartesian PI loop tracks the sampled Ruckig reference.
      3. The inner aic_controller receives Cartesian velocity targets in
         MODE_VELOCITY together with phase-specific impedance gains.

    The outer loop uses:
      xi_cmd = xi_ref + Kp * e + xi_I

    where e is the 6D Cartesian position-orientation error expressed in the
    base frame, and xi_I is an integral velocity contribution with
    conditional-integration anti-windup.

    """

    _DOFS = 6
    _BASE_FRAME = "base_link"
    _EPS = 1e-12
    _SFP_TCP_TO_PLUG_TRANSLATION = (0.0, -0.021, 0.054)
    _SFP_TCP_TO_PLUG_QUAT_XYZW = (0.178, 0.005, -0.027, 0.984)
    _SC_TCP_TO_PLUG_TRANSLATION = (0.0, -0.013, 0.017)
    _SC_TCP_TO_PLUG_QUAT_XYZW = (0.159, -0.166, 0.695, 0.682)

    def __init__(self, parent_node):
        self._task = None

        # Keep this near the high-level command rate documented for aic_model.
        self._dt = float(
            parent_node.declare_parameter("controller_dt", 1.0 / 30.0).value
        )
        self._tf_timeout_sec = float(
            parent_node.declare_parameter("controller_tf_timeout_sec", 10.0).value
        )
        self._observation_timeout_sec = float(
            parent_node.declare_parameter(
                "controller_observation_timeout_sec", 2.0
            ).value
        )
        self._max_steps_per_phase = int(
            parent_node.declare_parameter("controller_max_steps_per_phase", 2000).value
        )
        self._use_observed_start_velocity = bool(
            parent_node.declare_parameter(
                "controller_use_observed_start_velocity", True
            ).value
        )
        self._use_phase_synchronization = bool(
            parent_node.declare_parameter(
                "controller_use_phase_synchronization", True
            ).value
        )
        self._sc_staging_offset_from_port_z = float(
            parent_node.declare_parameter(
                "controller_sc_staging_offset_from_port_z", 0.03
            ).value
        )
        self._phase_configs = self._declare_phase_configs(parent_node)

        # Keep the same default artifact root as my_policy so the existing
        # live logger can attach without additional configuration.
        self._artifacts_root = Path(
            os.path.expanduser(
                parent_node.declare_parameter(
                    "controller_artifacts_root",
                    "~/aic_results/my_policy_diagnostics",
                ).value
            )
        )
        self._artifacts_root.mkdir(parents=True, exist_ok=True)
        self._run_id = None
        self._run_dir = None
        self._tracking_csv_file = None
        self._tracking_csv_writer = None
        self._sample_index = 0
        self._port_pose_override: Pose | None = None
        self._port_pose_override_frame = self._BASE_FRAME

        super().__init__(parent_node)

    def _declare_phase_configs(self, parent_node) -> dict[str, PhaseConfig]:
        defaults = {
            "clearance": PhaseConfig(
                offset_from_port_z=0.30,
                max_velocity=[0.22, 0.22, 0.22, 1.80, 1.80, 1.80], # m/s for translation, rad/s for rotation
                max_acceleration=[0.05, 0.05, 0.05, 0.30, 0.30, 0.30],
                max_jerk=[0.10, 0.10, 0.10, 0.50, 0.50, 0.50],
                stiffness=[120.0, 120.0, 120.0, 100.0, 100.0, 100.0],
                damping=[30.0, 30.0, 30.0, 20.0, 20.0, 20.0],
                wrench_feedback_gains=[0.5, 0.5, 0.5, 0.0, 0.0, 0.0],
                outer_p_gain=[2.0, 2.0, 2.0, 2.0, 2.0, 2.0],
                outer_i_gain=[0.08, 0.08, 0.15, 0.08, 0.08, 0.08],
                # integral_velocity_limit=[0.03, 0.03, 0.02, 0.15, 0.15, 0.15],
                command_velocity_limit=[0.22, 0.22, 0.22, 1.80, 1.80, 1.80],
                position_tolerance_m=0.003,
                orientation_tolerance_rad=0.03,
                linear_speed_tolerance=0.01,
                angular_speed_tolerance=0.08,
                convergence_hold_time_sec=0.20,
                convergence_timeout_sec=3.0,
            ),
            "staging": PhaseConfig(
                offset_from_port_z=0.10,
                max_velocity=[0.22, 0.22, 0.22, 1.80, 1.80, 1.80],
                max_acceleration=[0.05, 0.05, 0.05, 0.30, 0.30, 0.30],
                max_jerk=[0.10, 0.10, 0.10, 0.50, 0.50, 0.50],
                stiffness=[120.0, 120.0, 120.0, 100.0, 100.0, 100.0],
                damping=[60.0, 60.0, 60.0, 20.0, 20.0, 20.0],
                wrench_feedback_gains=[0.5, 0.5, 0.5, 0.0, 0.0, 0.0],
                outer_p_gain=[2.0, 2.0, 2.0, 2.0, 2.0, 2.0],
                outer_i_gain=[0.08, 0.08, 0.15, 0.08, 0.08, 0.08],
                # integral_velocity_limit=[0.035, 0.035, 0.02, 0.15, 0.15, 0.15],
                command_velocity_limit=[0.22, 0.22, 0.22, 1.80, 1.80, 1.80],
                position_tolerance_m=0.003,
                orientation_tolerance_rad=0.03,
                linear_speed_tolerance=0.01,
                angular_speed_tolerance=0.08,
                convergence_hold_time_sec=0.25,
                convergence_timeout_sec=3.0,
            ),
            "insertion": PhaseConfig(
                offset_from_port_z=-0.015,
                max_velocity=[0.15, 0.15, 0.15, 1.00, 1.00, 1.00],
                max_acceleration=[0.03, 0.03, 0.03, 0.2, 0.2, 0.2],
                max_jerk=[0.10, 0.10, 0.10, 0.50, 0.50, 0.50],
                stiffness=[90.0, 90.0, 90.0, 80.0, 80.0, 80.0],
                damping=[40.0, 40.0, 40.0, 30.0, 30.0, 30.0],
                wrench_feedback_gains=[0.5, 0.5, 0.5, 0.0, 0.0, 0.0],
                outer_p_gain=[2.0, 2.0, 2.0, 2.0, 2.0, 2.0],
                outer_i_gain=[0.08, 0.08, 0.05, 0.0, 0.0, 0.0],
                # integral_velocity_limit=[0.015, 0.015, 0.01, 0.08, 0.08, 0.08],
                command_velocity_limit=[0.15, 0.15, 0.15, 1.00, 1.00, 1.00],
                position_tolerance_m=0.002,
                orientation_tolerance_rad=0.025,
                linear_speed_tolerance=0.01,
                angular_speed_tolerance=0.08,
                convergence_hold_time_sec=0.30,
                convergence_timeout_sec=4.0,
            ),
        }

        configs = {}
        for name, default in defaults.items():
            configs[name] = PhaseConfig(
                offset_from_port_z=float(
                    parent_node.declare_parameter(
                        f"controller_{name}_offset_from_port_z",
                        default.offset_from_port_z,
                    ).value
                ),
                max_velocity=self._declare_six_vector(
                    parent_node, f"controller_{name}_max_velocity", default.max_velocity
                ),
                max_acceleration=self._declare_six_vector(
                    parent_node,
                    f"controller_{name}_max_acceleration",
                    default.max_acceleration,
                ),
                max_jerk=self._declare_six_vector(
                    parent_node, f"controller_{name}_max_jerk", default.max_jerk
                ),
                stiffness=self._declare_six_vector(
                    parent_node, f"controller_{name}_stiffness", default.stiffness
                ),
                damping=self._declare_six_vector(
                    parent_node, f"controller_{name}_damping", default.damping
                ),
                wrench_feedback_gains=self._declare_six_vector(
                    parent_node,
                    f"controller_{name}_wrench_feedback_gains",
                    default.wrench_feedback_gains,
                ),
                outer_p_gain=self._declare_six_vector(
                    parent_node,
                    f"controller_{name}_outer_p_gain",
                    default.outer_p_gain,
                ),
                outer_i_gain=self._declare_six_vector(
                    parent_node,
                    f"controller_{name}_outer_i_gain",
                    default.outer_i_gain,
                ),
                # integral_velocity_limit=self._declare_six_vector(
                #    parent_node,
                #    f"controller_{name}_integral_velocity_limit",
                #    default.integral_velocity_limit,
                #),
                command_velocity_limit=self._declare_six_vector(
                    parent_node,
                    f"controller_{name}_command_velocity_limit",
                    default.command_velocity_limit,
                ),
                position_tolerance_m=float(
                    parent_node.declare_parameter(
                        f"controller_{name}_position_tolerance_m",
                        default.position_tolerance_m,
                    ).value
                ),
                orientation_tolerance_rad=float(
                    parent_node.declare_parameter(
                        f"controller_{name}_orientation_tolerance_rad",
                        default.orientation_tolerance_rad,
                    ).value
                ),
                linear_speed_tolerance=float(
                    parent_node.declare_parameter(
                        f"controller_{name}_linear_speed_tolerance",
                        default.linear_speed_tolerance,
                    ).value
                ),
                angular_speed_tolerance=float(
                    parent_node.declare_parameter(
                        f"controller_{name}_angular_speed_tolerance",
                        default.angular_speed_tolerance,
                    ).value
                ),
                convergence_hold_time_sec=float(
                    parent_node.declare_parameter(
                        f"controller_{name}_convergence_hold_time_sec",
                        default.convergence_hold_time_sec,
                    ).value
                ),
                convergence_timeout_sec=float(
                    parent_node.declare_parameter(
                        f"controller_{name}_convergence_timeout_sec",
                        default.convergence_timeout_sec,
                    ).value
                ),
            )
        return configs

    def _declare_six_vector(
        self, parent_node, name: str, default: list[float]
    ) -> list[float]:
        value = parent_node.declare_parameter(name, default).value
        vector = [float(x) for x in value]
        if len(vector) != self._DOFS:
            raise ValueError(f"{name} must have exactly {self._DOFS} values")
        return vector

    def _start_run_artifacts(self, task: Task) -> None:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self._run_id = f"controller_{timestamp}"
        self._run_dir = self._artifacts_root / self._run_id
        self._run_dir.mkdir(parents=True, exist_ok=True)
        self._sample_index = 0

        run_config = {
            "run_id": self._run_id,
            "policy": "aic_example_policies.ros.controller",
            "dt": self._dt,
            "use_phase_synchronization": self._use_phase_synchronization,
            "use_observed_start_velocity": self._use_observed_start_velocity,
            "task": {
                "target_module_name": task.target_module_name,
                "port_name": task.port_name,
                "cable_name": task.cable_name,
                "plug_name": task.plug_name,
            },
            "phases": {
                name: {
                    "offset_from_port_z": cfg.offset_from_port_z,
                    "max_velocity": cfg.max_velocity,
                    "max_acceleration": cfg.max_acceleration,
                    "max_jerk": cfg.max_jerk,
                    "stiffness": cfg.stiffness,
                    "damping": cfg.damping,
                    "wrench_feedback_gains": cfg.wrench_feedback_gains,
                    "outer_p_gain": cfg.outer_p_gain,
                    "outer_i_gain": cfg.outer_i_gain,
                    # "integral_velocity_limit": cfg.integral_velocity_limit,
                    "command_velocity_limit": cfg.command_velocity_limit,
                    "position_tolerance_m": cfg.position_tolerance_m,
                    "orientation_tolerance_rad": cfg.orientation_tolerance_rad,
                    "linear_speed_tolerance": cfg.linear_speed_tolerance,
                    "angular_speed_tolerance": cfg.angular_speed_tolerance,
                    "convergence_hold_time_sec": cfg.convergence_hold_time_sec,
                    "convergence_timeout_sec": cfg.convergence_timeout_sec,
                }
                for name, cfg in self._phase_configs.items()
            },
        }

        with open(self._run_dir / "run_config.json", "w", encoding="utf-8") as f:
            json.dump(run_config, f, indent=2)

        with open(self._artifacts_root / "active_run.json", "w", encoding="utf-8") as f:
            json.dump(
                {"run_id": self._run_id, "run_dir": str(self._run_dir)},
                f,
                indent=2,
            )

        self._tracking_csv_file = open(
            self._run_dir / "tracking_samples.csv",
            "w",
            newline="",
            encoding="utf-8",
        )
        self._tracking_csv_writer = csv.writer(self._tracking_csv_file)
        self._tracking_csv_writer.writerow(
            [
                "stamp_sec",
                "run_id",
                "phase_name",
                "sample_index",
                "phase_mode",
                "phase_time",
                "ref_px",
                "ref_py",
                "ref_pz",
                "ref_qx",
                "ref_qy",
                "ref_qz",
                "ref_qw",
                "ref_vx",
                "ref_vy",
                "ref_vz",
                "ref_wx",
                "ref_wy",
                "ref_wz",
                "ref_ax",
                "ref_ay",
                "ref_az",
                "ref_awx",
                "ref_awy",
                "ref_awz",
                "ref_jx",
                "ref_jy",
                "ref_jz",
                "ref_jwx",
                "ref_jwy",
                "ref_jwz",
                "meas_px",
                "meas_py",
                "meas_pz",
                "meas_qx",
                "meas_qy",
                "meas_qz",
                "meas_qw",
                "meas_vx",
                "meas_vy",
                "meas_vz",
                "meas_wx",
                "meas_wy",
                "meas_wz",
                "err_x",
                "err_y",
                "err_z",
                "err_rx",
                "err_ry",
                "err_rz",
                "i_vx",
                "i_vy",
                "i_vz",
                "i_wx",
                "i_wy",
                "i_wz",
                "cmd_vx",
                "cmd_vy",
                "cmd_vz",
                "cmd_wx",
                "cmd_wy",
                "cmd_wz",
                "sat_x",
                "sat_y",
                "sat_z",
                "sat_rx",
                "sat_ry",
                "sat_rz",
            ]
        )

    def _finish_run_artifacts(self, success: bool) -> None:
        if self._run_dir is not None:
            with open(self._run_dir / "run_summary.json", "w", encoding="utf-8") as f:
                json.dump(
                    {"run_id": self._run_id, "success": bool(success)},
                    f,
                    indent=2,
                )

        if self._tracking_csv_file is not None:
            self._tracking_csv_file.close()
            self._tracking_csv_file = None
            self._tracking_csv_writer = None

    def _record_tracking_sample(
        self,
        phase_name: str,
        phase_mode: str,
        reference: ReferenceSample,
        observation,
        pose_error: np.ndarray,
        integral_velocity: np.ndarray,
        commanded_velocity: np.ndarray,
        saturated_axes: np.ndarray,
    ) -> None:
        if self._tracking_csv_writer is None:
            return

        stamp_msg = self._parent_node.get_clock().now().to_msg()
        stamp_sec = float(stamp_msg.sec) + 1e-9 * float(stamp_msg.nanosec)
        tcp_pose = observation.controller_state.tcp_pose
        tcp_twist = observation.controller_state.tcp_velocity

        self._tracking_csv_writer.writerow(
            [
                stamp_sec,
                self._run_id or "",
                phase_name,
                self._sample_index,
                phase_mode,
                reference.phase_time,
                reference.pose.position.x,
                reference.pose.position.y,
                reference.pose.position.z,
                reference.pose.orientation.x,
                reference.pose.orientation.y,
                reference.pose.orientation.z,
                reference.pose.orientation.w,
                *reference.velocity.tolist(),
                *reference.acceleration.tolist(),
                *reference.jerk.tolist(),
                tcp_pose.position.x,
                tcp_pose.position.y,
                tcp_pose.position.z,
                tcp_pose.orientation.x,
                tcp_pose.orientation.y,
                tcp_pose.orientation.z,
                tcp_pose.orientation.w,
                tcp_twist.linear.x,
                tcp_twist.linear.y,
                tcp_twist.linear.z,
                tcp_twist.angular.x,
                tcp_twist.angular.y,
                tcp_twist.angular.z,
                *pose_error.tolist(),
                *integral_velocity.tolist(),
                *commanded_velocity.tolist(),
                *saturated_axes.astype(int).tolist(),
            ]
        )
        self._sample_index += 1

    def _wait_for_tf(self, target_frame: str, source_frame: str) -> bool:
        start = self.time_now()
        timeout = Duration(seconds=self._tf_timeout_sec)
        attempt = 0

        while (self.time_now() - start) < timeout:
            try:
                self._lookup_transform(target_frame, source_frame)
                return True
            except TransformException:
                if attempt % 20 == 0:
                    self.get_logger().info(
                        f"Waiting for transform '{source_frame}' -> '{target_frame}'..."
                    )
                attempt += 1
                self.sleep_for(0.1)

        self.get_logger().error(
            f"Transform '{source_frame}' not available after {self._tf_timeout_sec}s"
        )
        return False

    def _lookup_transform(self, target_frame: str, source_frame: str):
        return self._parent_node._tf_buffer.lookup_transform(
            target_frame,
            source_frame,
            Time(),
        )

    def _wait_for_observation(
        self,
        get_observation: GetObservationCallback,
        timeout_sec: float | None = None,
    ):
        start = self.time_now()
        timeout = Duration(
            seconds=self._observation_timeout_sec if timeout_sec is None else timeout_sec
        )

        while (self.time_now() - start) < timeout:
            observation = get_observation()
            if observation is not None:
                return observation
            self.sleep_for(0.02)

        self.get_logger().warn("Timed out waiting for observation")
        return None

    def _get_latest_observation(
        self,
        get_observation: GetObservationCallback,
        timeout_sec: float = 0.25,
    ):
        observation = get_observation()
        if observation is not None:
            return observation
        return self._wait_for_observation(get_observation, timeout_sec=timeout_sec)

    def set_port_pose_override(self, pose: Pose | None, frame_id: str | None = None) -> None:
        self._port_pose_override = pose
        self._port_pose_override_frame = frame_id or self._BASE_FRAME

    def _apply_port_pose_override(self, port_transform: Transform) -> Transform:
        if self._port_pose_override is None:
            return port_transform
        if self._port_pose_override_frame != self._BASE_FRAME:
            self.get_logger().warn(
                "Port pose override is not in base frame; ignoring override."
            )
            return port_transform

        return Transform(
            translation=Vector3(
                x=float(self._port_pose_override.position.x),
                y=float(self._port_pose_override.position.y),
                z=float(self._port_pose_override.position.z),
            ),
            rotation=port_transform.rotation,
        )

    def _hardcoded_tcp_to_plug_transform(self, task: Task) -> Transform:
        plug_name = str(task.plug_name).lower()
        port_type = str(getattr(task, "port_type", "")).lower()

        if plug_name.startswith("sc") or port_type.startswith("sc"):
            translation = self._SC_TCP_TO_PLUG_TRANSLATION
            quat_xyzw = self._SC_TCP_TO_PLUG_QUAT_XYZW
        elif plug_name.startswith("sfp") or port_type.startswith("sfp"):
            translation = self._SFP_TCP_TO_PLUG_TRANSLATION
            quat_xyzw = self._SFP_TCP_TO_PLUG_QUAT_XYZW
        else:
            raise ValueError(
                "Unsupported plug type for hard-coded tcp->plug transform: "
                f"plug_name='{task.plug_name}', port_type='{getattr(task, 'port_type', '')}'"
            )

        return Transform(
            translation=Vector3(
                x=float(translation[0]),
                y=float(translation[1]),
                z=float(translation[2]),
            ),
            rotation=Quaternion(
                x=float(quat_xyzw[0]),
                y=float(quat_xyzw[1]),
                z=float(quat_xyzw[2]),
                w=float(quat_xyzw[3]),
            ),
        )

    def _compose_base_tcp_and_tcp_plug(
        self, tcp_pose: Pose, tcp_to_plug: Transform
    ) -> Transform:
        q_base_tcp = self._quat_from_pose(tcp_pose)
        q_tcp_plug = self._quat_from_transform(tcp_to_plug)
        rotation_base_tcp = quat2mat(q_base_tcp)
        translation_tcp_plug = np.array(
            [
                tcp_to_plug.translation.x,
                tcp_to_plug.translation.y,
                tcp_to_plug.translation.z,
            ],
            dtype=float,
        )
        translation_base_tcp = np.array(
            [
                tcp_pose.position.x,
                tcp_pose.position.y,
                tcp_pose.position.z,
            ],
            dtype=float,
        )
        translation_base_plug = (
            rotation_base_tcp @ translation_tcp_plug
        ) + translation_base_tcp
        q_base_plug = self._quat_multiply(q_base_tcp, q_tcp_plug)

        return Transform(
            translation=Vector3(
                x=float(translation_base_plug[0]),
                y=float(translation_base_plug[1]),
                z=float(translation_base_plug[2]),
            ),
            rotation=self._quaternion_msg(q_base_plug),
        )

    def _lookup_task_transforms(
        self, task: Task, observation
    ) -> tuple[Transform, Transform]:
        port_frame = f"task_board/{task.target_module_name}/{task.port_name}_link"
        
        # Try to lookup port frame from TF; fall back to port_pose_override if unavailable
        try:
            port_tf_stamped = self._lookup_transform(self._BASE_FRAME, port_frame)
            port_transform = self._apply_port_pose_override(port_tf_stamped.transform)
        except TransformException:
            # TF not available, try to use full port_pose_override
            if self._port_pose_override is not None and self._port_pose_override_frame == self._BASE_FRAME:
                self.get_logger().info(
                    f"Port frame '{port_frame}' not available in TF; using full port_pose_override"
                )
                port_transform = self._pose_to_transform(self._port_pose_override)
            else:
                self.get_logger().error(
                    f"Port frame '{port_frame}' not available in TF and no valid port_pose_override set"
                )
                raise
        
        tcp_to_plug = self._hardcoded_tcp_to_plug_transform(task)
        plug_transform = self._compose_base_tcp_and_tcp_plug(
            observation.controller_state.tcp_pose,
            tcp_to_plug,
        )
        return port_transform, plug_transform

    def _effective_offset_from_port_z(self, phase_name: str, task: Task) -> float:
        config = self._phase_configs[phase_name]

        if phase_name == "staging" and task.port_name.startswith("sc_port"):
            self.get_logger().info(
                f"Using SC-specific staging offset {self._sc_staging_offset_from_port_z:.3f} m "
                f"for port '{task.port_name}'")
            return self._sc_staging_offset_from_port_z

        return config.offset_from_port_z

    def _build_phase_target_pose(
        self,
        phase_name: str,
        task: Task,
        start_pose: Pose,
        port_transform: Transform,
        plug_transform: Transform,
    ) -> Pose:

        config = self._phase_configs[phase_name]
        effective_offset_from_port_z = self._effective_offset_from_port_z(
            phase_name=phase_name,
            task=task)

        if phase_name == "clearance":
            target_x = start_pose.position.x
            target_y = start_pose.position.y
        else:
            target_x = port_transform.translation.x
            target_y = port_transform.translation.y

        # Preserve the measured TCP-to-plug-tip offset so the target TCP pose
        # places the plug tip at the intended height relative to the port.
        plug_tip_to_tcp_z = start_pose.position.z - plug_transform.translation.z
        target_z = (
            port_transform.translation.z
            + effective_offset_from_port_z
            + plug_tip_to_tcp_z
        )

        q_goal = self._aligned_tcp_orientation(
            start_pose=start_pose,
            port_transform=port_transform,
            plug_transform=plug_transform,
        )
        return Pose(
            position=Point(x=float(target_x), y=float(target_y), z=float(target_z)),
            orientation=self._quaternion_msg(q_goal),
        )

    def _aligned_tcp_orientation(
        self,
        start_pose: Pose,
        port_transform: Transform,
        plug_transform: Transform,
    ) -> QuaternionTuple:
        q_port = self._quat_from_transform(port_transform)
        q_plug = self._quat_from_transform(plug_transform)
        q_tcp = self._quat_from_pose(start_pose)

        # Align the currently observed plug frame to the port frame, then apply
        # that correction to the current TCP orientation.
        q_plug_to_port = self._quat_multiply(q_port, self._quat_conjugate(q_plug))
        return self._quat_multiply(q_plug_to_port, q_tcp)

    def _configure_ruckig_input(
        self,
        phase_name: str,
        observation,
        start_pose: Pose,
        goal_pose: Pose,
    ) -> tuple[Ruckig, InputParameter, OutputParameter, QuaternionTuple]:
        config = self._phase_configs[phase_name]
        q_start = self._quat_from_pose(start_pose)
        q_goal = self._quat_from_pose(goal_pose)
        q_delta = self._quat_multiply(q_goal, self._quat_conjugate(q_start))
        target_rotvec = self._quat_log_map(q_delta)

        inp = InputParameter(self._DOFS)
        inp.current_position = [
            start_pose.position.x,
            start_pose.position.y,
            start_pose.position.z,
            0.0, # becuase in every phase start, 
            0.0, # we make it look like the traget_rotvec is w.r.t the base-frame 
            0.0, # (which should be when assigning the velocity-mode MotionUpdate())
        ]

        inp.current_velocity = self._start_velocity_vector(observation)
        inp.current_acceleration = [0.0] * self._DOFS
        inp.target_position = [
            goal_pose.position.x,
            goal_pose.position.y,
            goal_pose.position.z,
            target_rotvec[0],
            target_rotvec[1],
            target_rotvec[2],
        ]
        inp.target_velocity = [0.0] * self._DOFS
        inp.target_acceleration = [0.0] * self._DOFS
        inp.max_velocity = list(config.max_velocity)
        inp.max_acceleration = list(config.max_acceleration)
        inp.max_jerk = list(config.max_jerk)
        inp.synchronization = (
            Synchronization.Phase
            if self._use_phase_synchronization
            else Synchronization.Time
        )

        otg = Ruckig(self._DOFS, self._dt) # 30 Hz update rate with Ruckig's built-in synchronization and interpolation
        out = OutputParameter(self._DOFS)
        self._validate_or_relax_synchronization(otg, inp, phase_name)
        return otg, inp, out, q_start

    def _validate_or_relax_synchronization(
        self, otg: Ruckig, inp: InputParameter, phase_name: str
    ) -> None:
        try:
            otg.validate_input(inp)
            return
        except Exception as ex:
            if inp.synchronization != Synchronization.Phase:
                raise
            self.get_logger().warn(
                f"Ruckig phase synchronization rejected for '{phase_name}', "
                f"falling back to time synchronization: {ex}"
            )

        inp.synchronization = Synchronization.Time
        otg.validate_input(inp)

    def _start_velocity_vector(self, observation) -> list[float]:
        if not self._use_observed_start_velocity:
            return [0.0] * self._DOFS

        twist = observation.controller_state.tcp_velocity
        return [
            twist.linear.x,
            twist.linear.y,
            twist.linear.z,
            twist.angular.x,
            twist.angular.y,
            twist.angular.z,
        ]

    def _build_reference_sample(
        self,
        out: OutputParameter,
        q_start: QuaternionTuple) -> ReferenceSample:
        new_waypoint_pose = [float(value) for value in out.new_position] 
        # new waypoint pose from Ruckig's position+rotation vector output
        pose = self._pose_from_ruckig(new_waypoint_pose, q_start)
        # Convert Ruckig's position+rotation vector output into a Pose message (position+quaternion) for the MotionUpdate innerloop.

        velocity = np.zeros(self._DOFS, dtype=float) # m/s and rad/s in the base frame
        velocity[:3] = np.array(out.new_velocity[:3], dtype=float)
        
        r = np.array(out.new_position[3:6], dtype=float)
        r_dot = np.array(out.new_velocity[3:6], dtype=float)
        velocity[3:] = self._rotation_vector_rate_to_angular_velocity(r, r_dot)

        acceleration = np.array(out.new_acceleration, dtype=float)
        jerk = np.array(out.new_jerk, dtype=float)

        return ReferenceSample(
                pose=pose,
                velocity=velocity,
                acceleration=acceleration,
                jerk=jerk,
                phase_time=float(out.time),
            )

    def _execute_ruckig_phase(
        self,
        phase_name: str,
        task: Task,
        get_observation: GetObservationCallback,
        move_robot: MoveRobotCallback,
    ) -> bool:
        observation = self._wait_for_observation(get_observation, timeout_sec=0.5)
        if observation is None:
            return False

        try:
            port_transform, plug_transform = self._lookup_task_transforms(task, observation)
        except (TransformException, ValueError) as ex:
            self.get_logger().warn(f"Task transform setup failed before '{phase_name}': {ex}")
            return False

        start_pose = observation.controller_state.tcp_pose
        goal_pose = self._build_phase_target_pose(
            phase_name=phase_name,
            task=task,
            start_pose=start_pose,
            port_transform=port_transform,
            plug_transform=plug_transform,
        )

        try:
            otg, inp, out, q_start = self._configure_ruckig_input(
                phase_name=phase_name,
                observation=observation,
                start_pose=start_pose,
                goal_pose=goal_pose,
            )
        except Exception as ex:
            self.get_logger().error(f"Could not configure Ruckig for '{phase_name}': {ex}")
            return False

        config = self._phase_configs[phase_name]
        integral_velocity = np.zeros(self._DOFS, dtype=float)
        reported_duration = False

        for _ in range(self._max_steps_per_phase):
            observation = self._get_latest_observation(get_observation, timeout_sec=0.25)
            if observation is None:
                return False

            result = otg.update(inp, out)
            if int(result) < 0:
                self.get_logger().error(
                    f"Ruckig otg.update failed in '{phase_name}' with result {result}"
                )
                return False

            if not reported_duration:
                self._log_ruckig_duration(phase_name, out)
                reported_duration = True

            reference = self._build_reference_sample(
                out=out,
                q_start=q_start)

            (commanded_velocity, integral_velocity, pose_error, saturated_axes) = self._compute_tracking_command(
                observation=observation,
                reference=reference,
                config=config,
                integral_velocity=integral_velocity)

            self._record_tracking_sample(
                phase_name=phase_name,
                phase_mode="tracking",
                reference=reference,
                observation=observation,
                pose_error=pose_error,
                integral_velocity=integral_velocity,
                commanded_velocity=commanded_velocity,
                saturated_axes=saturated_axes,
            )
            self._publish_velocity_target(move_robot, commanded_velocity, config)

            out.pass_to_input(inp)
            if result == Result.Finished:
                return self._settle_phase_target(
                    phase_name=phase_name,
                    goal_pose=goal_pose,
                    config=config,
                    integral_velocity=integral_velocity,
                    get_observation=get_observation,
                    move_robot=move_robot,
                )

            self.sleep_for(self._dt)

        self.get_logger().error(
            f"Phase '{phase_name}' exceeded {self._max_steps_per_phase} Ruckig steps"
        )
        return False

    def _settle_phase_target(
        self,
        phase_name: str,
        goal_pose: Pose,
        config: PhaseConfig,
        integral_velocity: np.ndarray,
        get_observation: GetObservationCallback,
        move_robot: MoveRobotCallback,
    ) -> bool:
        hold_start_time = None
        settle_deadline = self.time_now() + Duration(seconds=config.convergence_timeout_sec)

        while self.time_now() < settle_deadline:
            observation = self._get_latest_observation(get_observation, timeout_sec=0.25)
            if observation is None:
                return False

            reference = ReferenceSample(
                pose=goal_pose,
                velocity=np.zeros(self._DOFS, dtype=float),
                acceleration=np.zeros(self._DOFS, dtype=float),
                jerk=np.zeros(self._DOFS, dtype=float),
                phase_time=float("nan"),
            )
            (commanded_velocity,
                integral_velocity,
                pose_error,
                saturated_axes) = self._compute_tracking_command(
                observation=observation,
                reference=reference,
                config=config,
                integral_velocity=integral_velocity)

            self._record_tracking_sample(
                phase_name=phase_name,
                phase_mode="settle",
                reference=reference,
                observation=observation,
                pose_error=pose_error,
                integral_velocity=integral_velocity,
                commanded_velocity=commanded_velocity,
                saturated_axes=saturated_axes,
            )
            self._publish_velocity_target(move_robot, commanded_velocity, config)

            if self._is_converged(observation=observation, pose_error=pose_error, config=config):
                # one instant is not enough, because the signal may briefly dip 
                # inside the threshold and then leave again.
                if hold_start_time is None:
                    hold_start_time = self.time_now()
                hold_duration = self.time_now() - hold_start_time
                if hold_duration >= Duration(seconds=config.convergence_hold_time_sec):
                    return True
            else:
                hold_start_time = None

            self.sleep_for(self._dt)

        self.get_logger().warn(
            f"Phase '{phase_name}' did not converge within "
            f"{config.convergence_timeout_sec:.2f}s"
        )
        return False

    def _compute_tracking_command(
        self,
        observation,
        reference: ReferenceSample,
        config: PhaseConfig,
        integral_velocity: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        measured_pose = observation.controller_state.tcp_pose
        pose_error = self._cartesian_pose_error(reference.pose, measured_pose)

        proportional_term = np.array(config.outer_p_gain, dtype=float) * pose_error
        integral_delta = np.array(config.outer_i_gain, dtype=float) * pose_error * self._dt

        command_limit = np.array(config.command_velocity_limit, dtype=float)

        # Predict what would happen if we integrated on every axis.
        predicted_integral = integral_velocity + integral_delta
        predicted_command = reference.velocity + proportional_term + predicted_integral
        predicted_saturated_command = np.clip(predicted_command, -command_limit, command_limit)
        predicted_saturated_axes = (np.abs(predicted_command - predicted_saturated_command) > 1e-9)

        # Conditional integration:
        # - integrate if the axis is not saturated
        # - also integrate if the error would help drive/unwind the command back out of saturation
        integrate_mask = (~predicted_saturated_axes) | ((pose_error * predicted_command) <= 0.0)

        updated_integral = integral_velocity.copy()
        updated_integral[integrate_mask] += integral_delta[integrate_mask]

        unsaturated_command = reference.velocity + proportional_term + updated_integral
        saturated_command = np.clip(unsaturated_command, -command_limit, command_limit)
        saturated_axes = np.abs(unsaturated_command - saturated_command) > 1e-9

        return saturated_command, updated_integral, pose_error, saturated_axes

    def _is_converged(
        self,
        observation,
        pose_error: np.ndarray,
        config: PhaseConfig,
    ) -> bool:
        twist = observation.controller_state.tcp_velocity
        linear_speed = np.linalg.norm(
            [twist.linear.x, twist.linear.y, twist.linear.z])
        angular_speed = np.linalg.norm(
            [twist.angular.x, twist.angular.y, twist.angular.z])
        position_error = np.linalg.norm(pose_error[:3])
        # orientation_error = np.linalg.norm(pose_error[3:])
        orientation_error_sin_half = float(np.linalg.norm(pose_error[3:]))
        orientation_error = 2.0 * math.asin(min(1.0, orientation_error_sin_half))

        return (
            position_error <= config.position_tolerance_m
            and orientation_error <= config.orientation_tolerance_rad
            and linear_speed <= config.linear_speed_tolerance
            and angular_speed <= config.angular_speed_tolerance
        )

    def _log_ruckig_duration(self, phase_name: str, out: OutputParameter) -> None:
        duration = None
        try:
            duration = float(out.trajectory.duration)
        except Exception:
            pass

        if duration is None:
            self.get_logger().info(f"Starting Ruckig phase '{phase_name}'")
        else:
            self.get_logger().info(
                f"Starting Ruckig phase '{phase_name}' with duration {duration:.3f}s"
            )

    def _cartesian_pose_error(self, desired_pose: Pose, measured_pose: Pose) -> np.ndarray:
        position_error = np.array(
            [
                desired_pose.position.x - measured_pose.position.x,
                desired_pose.position.y - measured_pose.position.y,
                desired_pose.position.z - measured_pose.position.z,
            ],
            dtype=float,
        )

        q_desired = np.asarray(self._quat_normalize(self._quat_from_pose(desired_pose)), dtype=float)
        q_measured = np.asarray(self._quat_normalize(self._quat_from_pose(measured_pose)), dtype=float)

        # Keep both quaternions in the same hemisphere so the error follows the shortest rotation.
        if float(np.dot(q_desired, q_measured)) < 0.0:
            q_desired = -q_desired

        qd0, qd = float(q_desired[0]), q_desired[1:]
        q0, q = float(q_measured[0]), q_measured[1:]

        # Robotics 1 Eq. (4.93), adapted to the desired-minus-measured convention:
        # e_o = vec(Q_d * Q^*)
        orientation_error = (q0 * qd) - (qd0 * q) + np.cross(q, qd)
        return np.concatenate([position_error, orientation_error])


    def _pose_from_ruckig(
        self, position: list[float], q_start: QuaternionTuple
    ) -> Pose:
        """
        Convert Ruckig's position+rotation vector output 
        into a Pose message for the MotionUpdate innerloop.
        """
        rotvec = [float(position[3]), float(position[4]), float(position[5])]
        q_delta = self._quat_exp_map(rotvec)
        q_target = self._quat_multiply(q_delta, q_start)

        return Pose(
            position=Point(
                x=float(position[0]),
                y=float(position[1]),
                z=float(position[2]),
            ),
            orientation=self._quaternion_msg(q_target),
        )

    def _publish_velocity_target(
        self,
        move_robot: MoveRobotCallback,
        velocity: np.ndarray,
        config: PhaseConfig,
    ) -> None:
        motion_update = MotionUpdate(
            header=Header(
                frame_id=self._BASE_FRAME,
                stamp=self._parent_node.get_clock().now().to_msg(),
            ),
            velocity=Twist(
                linear=Vector3(
                    x=float(velocity[0]),
                    y=float(velocity[1]),
                    z=float(velocity[2]),
                ),
                angular=Vector3(
                    x=float(velocity[3]),
                    y=float(velocity[4]),
                    z=float(velocity[5]),
                ),
            ),
            target_stiffness=np.diag(config.stiffness).flatten().tolist(),
            target_damping=np.diag(config.damping).flatten().tolist(),
            feedforward_wrench_at_tip=Wrench(
                force=Vector3(x=0.0, y=0.0, z=0.0),
                torque=Vector3(x=0.0, y=0.0, z=0.0),
            ),
            wrench_feedback_gains_at_tip=list(config.wrench_feedback_gains),
            trajectory_generation_mode=TrajectoryGenerationMode(
                mode=TrajectoryGenerationMode.MODE_VELOCITY
            ),
        )
        move_robot(motion_update=motion_update)

    def insert_cable(
        self,
        task: Task,
        get_observation: GetObservationCallback,
        move_robot: MoveRobotCallback,
        send_feedback: SendFeedbackCallback,
    ) -> bool:
        self._task = task
        self.get_logger().info(f"controller.insert_cable() task: {task}")
        self._start_run_artifacts(task)
        success = False

        try:
            port_frame = f"task_board/{task.target_module_name}/{task.port_name}_link"
            if not self._wait_for_tf(self._BASE_FRAME, port_frame):
                return False

            self._hardcoded_tcp_to_plug_transform(task)

            if self._wait_for_observation(get_observation) is None:
                return False

            semantic_plan = [
                ("clearance", "phase 1: clearance"),
                ("staging", "phase 2: staging"),
                ("insertion", "phase 3: insertion"),
            ]

            for phase_name, feedback_text in semantic_plan:
                send_feedback(feedback_text)
                if not self._execute_ruckig_phase(
                    phase_name=phase_name,
                    task=task,
                    get_observation=get_observation,
                    move_robot=move_robot,
                ):
                    return False

            self.get_logger().info("controller.insert_cable() exiting...")
            success = True
            return True

        finally:
            self._finish_run_artifacts(success)

    def _quat_from_pose(self, pose: Pose) -> QuaternionTuple:
        return self._quat_normalize(
            (pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z)
        )

    def _quat_from_transform(self, transform: Transform) -> QuaternionTuple:
        return self._quat_normalize(
            (
                transform.rotation.w,
                transform.rotation.x,
                transform.rotation.y,
                transform.rotation.z,
            )
        )

    def _pose_to_transform(self, pose: Pose) -> Transform:
        """Convert a Pose message to a Transform message."""
        return Transform(
            translation=Vector3(
                x=float(pose.position.x),
                y=float(pose.position.y),
                z=float(pose.position.z),
            ),
            rotation=pose.orientation,
        )

    def _quaternion_msg(self, quat: QuaternionTuple) -> Quaternion:
        q = self._quat_normalize(quat)
        return Quaternion(w=q[0], x=q[1], y=q[2], z=q[3])

    def _quat_normalize(self, quat: QuaternionTuple | np.ndarray) -> QuaternionTuple:
        q = np.asarray(quat, dtype=float)
        norm = float(np.linalg.norm(q))
        if norm <= self._EPS:
            return (1.0, 0.0, 0.0, 0.0)
        q = q / norm
        return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))

    def _quat_canonicalize(self, quat: QuaternionTuple | np.ndarray) -> QuaternionTuple:
        q = np.asarray(self._quat_normalize(quat), dtype=float)
        if q[0] < 0.0:
            q = -q
        return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))

    def _quat_conjugate(self, quat: QuaternionTuple) -> QuaternionTuple:
        return self._quat_normalize(qconjugate(self._quat_normalize(quat)))

    def _quat_multiply(
        self, first: QuaternionTuple, second: QuaternionTuple
    ) -> QuaternionTuple:
        return self._quat_normalize(qmult(self._quat_normalize(first), self._quat_normalize(second)))


    def _quat_log_map(self, quat: QuaternionTuple) -> list[float]:
        q = self._quat_canonicalize(quat)
        axis, angle = quat2axangle(q)

        if not np.isfinite(angle) or abs(angle) < self._EPS:
            return [0.0, 0.0, 0.0]

        rotvec = np.asarray(axis, dtype=float) * float(angle)
        return [float(rotvec[0]), float(rotvec[1]), float(rotvec[2])]
    
    def _quat_exp_map(self, rotvec: list[float] | np.ndarray) -> QuaternionTuple:
        vector = np.asarray(rotvec, dtype=float)
        angle = float(np.linalg.norm(vector))

        if angle < self._EPS:
            return (1.0, 0.0, 0.0, 0.0)

        axis = vector / angle
        return self._quat_normalize(axangle2quat(axis, angle, is_normalized=True))

    def _skew(self, vector: np.ndarray) -> np.ndarray:
        x, y, z = vector
        return np.array(
            [
                [0.0, -z, y],
                [z, 0.0, -x],
                [-y, x, 0.0],
            ],
            dtype=float,
        )

    def _rotation_vector_rate_to_angular_velocity(
        self,
        rotation_vector: np.ndarray,
        rotation_vector_rate: np.ndarray,
    ) -> np.ndarray:
        theta = float(np.linalg.norm(rotation_vector))
        skew_r = self._skew(rotation_vector)
        identity = np.eye(3, dtype=float)

        if theta < 1e-8:
            left_jacobian = (
                identity
                + 0.5 * skew_r
                + (1.0 / 6.0) * (skew_r @ skew_r)
            )
        else:
            theta2 = theta * theta
            left_jacobian = (
                identity
                + ((1.0 - math.cos(theta)) / theta2) * skew_r
                + ((theta - math.sin(theta)) / (theta2 * theta)) * (skew_r @ skew_r)
            )

        return left_jacobian @ rotation_vector_rate
