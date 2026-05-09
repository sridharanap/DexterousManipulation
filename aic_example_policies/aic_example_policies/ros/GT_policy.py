from dataclasses import dataclass

import numpy as np

from aic_model.policy import (
    GetObservationCallback,
    MoveRobotCallback,
    Policy,
    SendFeedbackCallback,
)
from aic_task_interfaces.msg import Task
from geometry_msgs.msg import Point, Pose, Quaternion, Transform
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import TransformException
from transforms3d._gohlketransforms import quaternion_multiply, quaternion_slerp

QuaternionTuple = tuple[float, float, float, float]


@dataclass
class ComplianceProfile:
    stiffness: list[float]
    damping: list[float]


class GT_policy(Policy):
    """Ground-truth development policy using only Cartesian MotionUpdate targets.

    The path is expressed as semantic phases rather than a flat trajectory:
    - raise_clearance
    - staging
    - pre_insert
    - insertion

    This structure can be modified later using perception.
    Future collision-aware logic can change:
    - the waypoint geometry via set_waypoint_adjustment()
    - the controller compliance via set_phase_compliance()
    """

    def __init__(self, parent_node):
        self._task = None
        self._xy_error_integrator = np.zeros(2, dtype=float)

        self._dt = parent_node.declare_parameter("gt_policy_dt", 0.05).value # 20 Hz update rate
        self._raise_clearance_offset = parent_node.declare_parameter(
            "gt_policy_raise_clearance_offset", 0.3
        ).value
        self._staging_offset = parent_node.declare_parameter(
            "gt_policy_staging_offset", 0.16
        ).value
        self._pre_insert_offset = parent_node.declare_parameter(
            "gt_policy_pre_insert_offset", 0.1
        ).value
        self._insert_stop_offset = parent_node.declare_parameter(
            "gt_policy_insert_stop_offset", -0.012
        ).value
        self._insert_step = parent_node.declare_parameter(
            "gt_policy_insert_step", 0.0005
        ).value
        self._xy_i_gain = parent_node.declare_parameter(
            "gt_policy_xy_i_gain", 0.2
        ).value
        self._max_integrator_windup = parent_node.declare_parameter(
            "gt_policy_max_integrator_windup", 0.04
        ).value

        self._default_profiles = {
            "raise_clearance": ComplianceProfile(
                stiffness=[70.0, 70.0, 70.0, 40.0, 40.0, 40.0],
                damping=[40.0, 40.0, 40.0, 18.0, 18.0, 18.0],
            ),
            "staging": ComplianceProfile(
                stiffness=[62.0, 62.0, 62.0, 34.0, 34.0, 34.0],
                damping=[36.0, 36.0, 36.0, 16.0, 16.0, 16.0],
            ),
            "pre_insert": ComplianceProfile(
                stiffness=[52.0, 52.0, 48.0, 24.0, 24.0, 24.0],
                damping=[30.0, 30.0, 28.0, 12.0, 12.0, 12.0],
            ),
            "insertion": ComplianceProfile(
                stiffness=[40.0, 40.0, 32.0, 18.0, 18.0, 18.0],
                damping=[25.0, 25.0, 22.0, 10.0, 10.0, 10.0],
            ),
        }
        self._profile_overrides: dict[str, ComplianceProfile] = {}

        # These semantic waypoint adjustments are deliberately exposed so a
        # later perception module can nudge geometry without changing the
        # overall control logic.
        self._waypoint_adjustments = {
            "raise_clearance": {"xy_bias": np.zeros(2, dtype=float), "z_offset": 0.0},
            "staging": {"xy_bias": np.zeros(2, dtype=float), "z_offset": 0.0},
            "pre_insert": {"xy_bias": np.zeros(2, dtype=float), "z_offset": 0.0},
            "insertion": {"xy_bias": np.zeros(2, dtype=float), "z_offset": 0.0},
        }

        super().__init__(parent_node)

    def set_phase_compliance(
        self,
        phase_name: str,
        stiffness: list[float] | None = None,
        damping: list[float] | None = None,
    ) -> None:
        """Override compliance for a semantic phase.

        This is intended for future perception-driven adaptation. A vision
        module can call this to make the arm more compliant near suspected
        collisions without rewriting the waypoint planner.
        """
        base_profile = self._resolve_profile(phase_name)
        self._profile_overrides[phase_name] = ComplianceProfile(
            stiffness=stiffness or list(base_profile.stiffness),
            damping=damping or list(base_profile.damping),
        )

    def clear_phase_compliance(self, phase_name: str) -> None:
        self._profile_overrides.pop(phase_name, None)

    def set_waypoint_adjustment(
        self,
        phase_name: str,
        xy_bias: tuple[float, float] | None = None,
        z_offset: float | None = None,
    ) -> None:
        """Adjust waypoint geometry for a semantic phase."""
        if phase_name not in self._waypoint_adjustments:
            raise KeyError(f"Unknown phase_name: {phase_name}")

        if xy_bias is not None:
            self._waypoint_adjustments[phase_name]["xy_bias"] = np.array(
                xy_bias, dtype=float
            )
        if z_offset is not None:
            self._waypoint_adjustments[phase_name]["z_offset"] = float(z_offset)

    def _resolve_profile(self, phase_name: str) -> ComplianceProfile:
        return self._profile_overrides.get(
            phase_name, self._default_profiles[phase_name]
        )

    def _wait_for_tf(
        self, target_frame: str, source_frame: str, timeout_sec: float = 10.0
    ) -> bool:
        start = self.time_now()
        timeout = Duration(seconds=timeout_sec)
        attempt = 0
        while (self.time_now() - start) < timeout:
            try:
                self._parent_node._tf_buffer.lookup_transform(
                    target_frame,
                    source_frame,
                    Time(),
                )
                return True
            except TransformException:
                if attempt % 20 == 0:
                    self.get_logger().info(
                        f"Waiting for transform '{source_frame}' -> '{target_frame}'..."
                    )
                attempt += 1
                self.sleep_for(0.1)

        self.get_logger().error(
            f"Transform '{source_frame}' not available after {timeout_sec}s"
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
        timeout_sec: float = 2.0,
    ):
        start = self.time_now()
        timeout = Duration(seconds=timeout_sec)

        while (self.time_now() - start) < timeout:
            observation = get_observation()
            if observation is not None:
                return observation
            self.sleep_for(0.05)

        self.get_logger().warn("Timed out waiting for observation")
        return None

    def _quat_tuple_from_msg(self, quat_msg) -> QuaternionTuple:
        return (quat_msg.w, quat_msg.x, quat_msg.y, quat_msg.z)

    def _pose_interpolate(self, start_pose: Pose, goal_pose: Pose, alpha: float) -> Pose:
        q_start = self._quat_tuple_from_msg(start_pose.orientation)
        q_goal = self._quat_tuple_from_msg(goal_pose.orientation)
        q_interp = quaternion_slerp(q_start, q_goal, alpha)

        return Pose(
            position=Point(
                x=(1.0 - alpha) * start_pose.position.x + alpha * goal_pose.position.x,
                y=(1.0 - alpha) * start_pose.position.y + alpha * goal_pose.position.y,
                z=(1.0 - alpha) * start_pose.position.z + alpha * goal_pose.position.z,
            ),
            orientation=Quaternion(
                w=q_interp[0],
                x=q_interp[1],
                y=q_interp[2],
                z=q_interp[3],
            ),
        )

    def _aligned_tcp_orientation(
        self, tcp_pose: Pose, port_transform: Transform, plug_transform: Transform
    ) -> QuaternionTuple:
        q_port: QuaternionTuple = (
            port_transform.rotation.w,
            port_transform.rotation.x,
            port_transform.rotation.y,
            port_transform.rotation.z,
        )
        q_plug: QuaternionTuple = (
            plug_transform.rotation.w,
            plug_transform.rotation.x,
            plug_transform.rotation.y,
            plug_transform.rotation.z,
        )
        q_plug_inv: QuaternionTuple = (-q_plug[0], q_plug[1], q_plug[2], q_plug[3])
        q_diff = quaternion_multiply(q_port, q_plug_inv)
        q_tcp = self._quat_tuple_from_msg(tcp_pose.orientation)
        return quaternion_multiply(q_diff, q_tcp)

    def _build_phase_target_pose(
        self,
        phase_name: str,
        observation,
        port_transform: Transform,
        plug_transform: Transform,
    ) -> Pose:
        tcp_pose = observation.controller_state.tcp_pose

        port_xy = np.array(
            [port_transform.translation.x, port_transform.translation.y], dtype=float # get port x-y coordinates
        )
        plug_xy = np.array(
            [plug_transform.translation.x, plug_transform.translation.y], dtype=float # get plug x-y coordinates
        )
        tcp_xy = np.array([tcp_pose.position.x, tcp_pose.position.y], dtype=float)

        phase_adjustment = self._waypoint_adjustments[phase_name]
        xy_bias = phase_adjustment["xy_bias"]

        if phase_name == "raise_clearance":
            target_xy = tcp_xy + xy_bias
            nominal_z_offset = self._raise_clearance_offset
            # Does aic_controller state machine spit out the distance from tcp to the z=0.0 of the task board?
        elif phase_name == "staging":
            target_xy = port_xy + xy_bias
            nominal_z_offset = self._staging_offset
        elif phase_name == "pre_insert":
            target_xy = port_xy + xy_bias
            nominal_z_offset = self._pre_insert_offset
        else:
            target_xy = port_xy + xy_bias
            nominal_z_offset = self._pre_insert_offset

        if phase_name == "pre_insert":
            self._xy_error_integrator[:] = 0.0

        if phase_name == "insertion":
            tip_xy_error = port_xy - plug_xy
            self._xy_error_integrator = np.clip(
                self._xy_error_integrator + tip_xy_error,
                -self._max_integrator_windup,
                self._max_integrator_windup,
            )
            target_xy = target_xy + self._xy_i_gain * self._xy_error_integrator

        gripper_z = tcp_pose.position.z
        plug_z = plug_transform.translation.z
        plug_tip_gripper_offset_z = gripper_z - plug_z
        target_z = (
            port_transform.translation.z
            + nominal_z_offset
            + phase_adjustment["z_offset"]
            - plug_tip_gripper_offset_z
        )

        q_goal = self._aligned_tcp_orientation(tcp_pose, port_transform, plug_transform)

        return Pose(
            position=Point(
                x=float(target_xy[0]),
                y=float(target_xy[1]),
                z=float(target_z),
            ),
            orientation=Quaternion(
                w=q_goal[0],
                x=q_goal[1],
                y=q_goal[2],
                z=q_goal[3],
            ),
        )

    def _follow_pose_segment(
        self,
        move_robot: MoveRobotCallback,
        start_pose: Pose,
        goal_pose: Pose,
        duration_sec: float,
        phase_name: str,
    ) -> None:
        profile = self._resolve_profile(phase_name)
        steps = max(2, int(duration_sec / self._dt))

        for step in range(steps):
            alpha = float(step + 1) / float(steps)
            target_pose = self._pose_interpolate(start_pose, goal_pose, alpha)
            self.set_pose_target(
                move_robot=move_robot,
                pose=target_pose,
                frame_id="base_link",
                stiffness=profile.stiffness,
                damping=profile.damping,
            )
            self.sleep_for(self._dt)

    def _lookup_gt_transforms(self, task: Task):
        port_frame = f"task_board/{task.target_module_name}/{task.port_name}_link"
        plug_frame = f"{task.cable_name}/{task.plug_name}_link"

        port_tf_stamped = self._lookup_transform("base_link", port_frame)
        plug_tf_stamped = self._lookup_transform("base_link", plug_frame)
        return port_tf_stamped.transform, plug_tf_stamped.transform

    def insert_cable(
        self,
        task: Task,
        get_observation: GetObservationCallback,
        move_robot: MoveRobotCallback,
        send_feedback: SendFeedbackCallback,
    ):
        self._task = task
        self.get_logger().info(f"GT_policy.insert_cable() task: {task}")

        port_frame = f"task_board/{task.target_module_name}/{task.port_name}_link"
        plug_frame = f"{task.cable_name}/{task.plug_name}_link"

        for frame in [port_frame, plug_frame]:
            if not self._wait_for_tf("base_link", frame):
                return False

        observation = self._wait_for_observation(get_observation)
        if observation is None:
            return False

        try:
            port_transform, plug_transform = self._lookup_gt_transforms(task)
        except TransformException as ex:
            self.get_logger().error(f"Could not look up GT transforms: {ex}")
            return False

        semantic_plan = [
            ("raise_clearance", "phase 1: raise to clearance", 1.5),
            ("staging", "phase 2: move to staging waypoint", 2.0),
            ("pre_insert", "phase 3: move to pre-insertion waypoint", 1.4),
        ]

        current_pose = observation.controller_state.tcp_pose

        for phase_name, feedback_text, duration_sec in semantic_plan:
            send_feedback(feedback_text)
            try:
                port_transform, plug_transform = self._lookup_gt_transforms(task)
            except TransformException as ex:
                self.get_logger().warn(
                    f"TF lookup failed before phase '{phase_name}': {ex}"
                )
                return False

            observation = self._wait_for_observation(get_observation, timeout_sec=0.5)
            if observation is None:
                return False

            target_pose = self._build_phase_target_pose(
                phase_name=phase_name,
                observation=observation,
                port_transform=port_transform,
                plug_transform=plug_transform,
            )

            self._follow_pose_segment(
                move_robot=move_robot,
                start_pose=current_pose,
                goal_pose=target_pose,
                duration_sec=duration_sec,
                phase_name=phase_name,
            )
            current_pose = target_pose

        send_feedback("phase 4: compliant insertion")
        insertion_offset = self._pre_insert_offset

        while insertion_offset > self._insert_stop_offset:
            observation = self._wait_for_observation(get_observation, timeout_sec=0.5)
            if observation is None:
                return False

            try:
                port_transform, plug_transform = self._lookup_gt_transforms(task)
            except TransformException as ex:
                self.get_logger().warn(f"TF lookup failed during insertion: {ex}")
                return False

            insertion_offset -= self._insert_step
            self._waypoint_adjustments["insertion"]["z_offset"] = (
                insertion_offset - self._pre_insert_offset
            )

            target_pose = self._build_phase_target_pose(
                phase_name="insertion",
                observation=observation,
                port_transform=port_transform,
                plug_transform=plug_transform,
            )

            profile = self._resolve_profile("insertion")
            self.set_pose_target(
                move_robot=move_robot,
                pose=target_pose,
                frame_id="base_link",
                stiffness=profile.stiffness,
                damping=profile.damping,
            )
            self.sleep_for(self._dt)

        self._waypoint_adjustments["insertion"]["z_offset"] = 0.0

        self.get_logger().info("Waiting for connector to settle...")
        self.sleep_for(2.0)
        self.get_logger().info("GT_policy.insert_cable() exiting...")
        return True
