# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Cheat-insertion base-policy action term.

Implements the same ground-truth, geometry-driven three-phase insertion
(approach → spiral descent → settle) as ``scripts/cheat_insertion.py``, but
packaged as an ``ActionTerm`` that can be used as the frozen base policy inside
the ResiP framework.

Design contract
---------------
* ``action_dim``    – number of controlled joints for joint-space residuals,
  or 7 for task-space residuals (dx, dy, dz, dqw, dqx, dqy, dqz).
* ``raw_actions``   – the residual delta provided by PPO (passed through).
* ``processed_actions`` / ``base_actions`` – the cheat joint targets produced by
    the IK solver built into the low-level action term.

Phase finite-state machine (per environment)
--------------------------------------------
  APPROACH  →  APPROACH_HOLD  →  DESCENT  →  SETTLED
Each environment maintains its own phase counter so that multi-env resets work
correctly.
"""

from __future__ import annotations

import math
import os
from dataclasses import MISSING
from enum import IntEnum
from typing import TYPE_CHECKING

import torch

import isaaclab.sim as sim_utils
import isaaclab.utils.math as math_utils
from isaaclab.assets import Articulation
from isaaclab.managers import ActionTerm, ActionTermCfg
from isaaclab.utils import configclass

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


# ---------------------------------------------------------------------------
# Phase enum
# ---------------------------------------------------------------------------

class _Phase(IntEnum):
    APPROACH = 0
    APPROACH_HOLD = 1
    DESCENT = 2
    SETTLED = 3


# ---------------------------------------------------------------------------
# Helper utilities (mirrored from cheat_insertion.py)
# ---------------------------------------------------------------------------

def _quat_slerp(q0: torch.Tensor, q1: torch.Tensor, t: float) -> torch.Tensor:
    """Spherical linear interpolation (w, x, y, z), shape (..., 4)."""
    dot = (q0 * q1).sum(dim=-1, keepdim=True)
    q1 = torch.where(dot < 0, -q1, q1)
    dot = dot.abs().clamp(max=1.0)
    theta = torch.acos(dot)
    sin_theta = torch.sin(theta).clamp(min=1e-8)
    w0 = torch.sin((1.0 - t) * theta) / sin_theta
    w1 = torch.sin(t * theta) / sin_theta
    close = dot > 0.9995
    w0 = torch.where(close, torch.tensor(1.0 - t, device=q0.device), w0)
    w1 = torch.where(close, torch.tensor(t, device=q0.device), w1)
    return w0 * q0 + w1 * q1


def _make_ik_action(
    pos: torch.Tensor, quat_wxyz: torch.Tensor, num_envs: int, device: torch.device
) -> torch.Tensor:
    """Pack (pos, quat) into the 7-dim absolute-pose IK action tensor."""
    action = torch.zeros(num_envs, 7, device=device)
    action[:, 0:3] = pos
    action[:, 3:7] = quat_wxyz
    return action


# ---------------------------------------------------------------------------
# CheatInsertionActionSC
# ---------------------------------------------------------------------------

class CheatInsertionActionSC(ActionTerm):
    """Ground-truth insertion base policy as an ``ActionTerm``.

    The term drives the UR5e end-effector through three phases (approach →
    spiral descent → settle) using the same geometry as
    ``scripts/cheat_insertion.py``.  The resulting *joint targets* (from an
    internal DifferentialIK low-level term) are exposed as ``base_actions``.
    In task-space residual mode, ``base_actions`` reflects the IK result after
    applying the task-space delta.

    PPO's raw actions are accepted but only added *after* clamping to the
    residual window. For task-space residuals, the delta is applied directly
    to the IK pose target before running the low-level IK.
    """

    cfg: CheatInsertionActionCfgSC

    # ------------------------------------------------------------------ init --

    def __init__(self, cfg: CheatInsertionActionCfgSC, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)

        self.robot: Articulation = env.scene[cfg.asset_name]
        self._joint_ids, self._joint_names = self.robot.find_joints(cfg.joint_names)
        self._num_joints = len(self._joint_ids)
        if self._num_joints == self.robot.num_joints:
            self._joint_ids = slice(None)

        if cfg.residual_in_task_space and cfg.student_passthrough:
            raise ValueError("task-space residuals are not compatible with student_passthrough")

        self._action_dim = 7 if cfg.residual_in_task_space else self._num_joints

        # Buffers
        N = self.num_envs
        D = self.device
        self._raw_actions = torch.zeros(N, self._action_dim, device=D)
        self._base_actions = torch.zeros(N, self._num_joints, device=D)
        self._residual_actions = torch.zeros(N, self._action_dim, device=D)
        self._fused_actions = torch.zeros(N, self._num_joints, device=D)

        self._joint_min = self.robot.data.soft_joint_pos_limits[:, self._joint_ids, 0].clone()
        self._joint_max = self.robot.data.soft_joint_pos_limits[:, self._joint_ids, 1].clone()

        # Per-environment cheat state
        self._phase = torch.zeros(N, dtype=torch.long, device=D)  # _Phase value
        self._step_counter = torch.zeros(N, dtype=torch.long, device=D)

        # Cached geometry (filled on first reset)
        self._approach_tip_pos_b = torch.zeros(N, 3, device=D)
        self._target_tip_quat_b = torch.zeros(N, 4, device=D)
        self._target_tip_quat_b[:, 0] = 1.0  # identity
        self._wrist_in_tip_pos = torch.zeros(N, 3, device=D)
        self._wrist_in_tip_quat = torch.zeros(N, 4, device=D)
        self._wrist_in_tip_quat[:, 0] = 1.0
        self._port_pos_b = torch.zeros(N, 3, device=D)
        self._port_surface_pos_b = torch.zeros(N, 3, device=D)
        self._z_offset = torch.full((N,), cfg.approach_height + cfg.port_surface_offset, device=D)
        self._insert_tip_pos_b = torch.zeros(N, 3, device=D)
        self._tip_body_id: int | None = None
        self._wrist_body_id: int | None = None
        self._geometry_ready = torch.zeros(N, dtype=torch.bool, device=D)

        # Low-level IK action term (re-uses DifferentialIK from IsaacLab)
        self._ik_term: ActionTerm = cfg.low_level_actions.class_type(cfg.low_level_actions, env)

    # ---------------------------------------------------------------- props --

    @property
    def action_dim(self) -> int:
        return self._action_dim

    @property
    def raw_actions(self) -> torch.Tensor:
        return self._raw_actions

    @property
    def processed_actions(self) -> torch.Tensor:
        return self._fused_actions

    @property
    def base_actions(self) -> torch.Tensor:
        return self._base_actions

    @property
    def residual_actions(self) -> torch.Tensor:
        return self._residual_actions

    # --------------------------------------------------------------- reset --

    def reset(self, env_ids: torch.Tensor | None = None):
        if env_ids is None:
            env_ids = torch.arange(self.num_envs, device=self.device)

        self._phase[env_ids] = _Phase.APPROACH
        self._step_counter[env_ids] = 0
        self._z_offset[env_ids] = self.cfg.approach_height + self.cfg.port_surface_offset
        self._geometry_ready[env_ids] = False

        self._base_actions[env_ids] = 0.0
        self._residual_actions[env_ids] = 0.0
        self._fused_actions[env_ids] = 0.0
        self._raw_actions[env_ids] = 0.0

        # For task-space residuals, set quaternion to identity instead of zero
        if self.cfg.residual_in_task_space:
            self._residual_actions[env_ids, 3:7] = torch.tensor([1.0, 0.0, 0.0, 0.0], device=self.device)

        self._ik_term.reset(env_ids)

    # --------------------------------------------------- process_actions --

    def process_actions(self, actions: torch.Tensor):
        """Accept actions from policy."""
        self._raw_actions[:] = actions
        if self.cfg.residual_in_task_space:
            if not self.cfg.student_passthrough:
                # Task-space mode: 3D position delta + 4D quaternion delta
                pos = torch.clamp(actions[:, 0:3], -self.cfg.task_pos_clip, self.cfg.task_pos_clip)

                # Quaternion residual: normalize then clip rotation magnitude via axis-angle
                quat_raw = actions[:, 3:7]
                quat_norm = math_utils.normalize(quat_raw)

                # Convert to axis-angle vector (axis * angle)
                axis_angle = math_utils.axis_angle_from_quat(quat_norm)
                angles = torch.linalg.norm(axis_angle, dim=-1)

                # Clip angles to max allowed rotation
                clipped_angles = angles.clamp(max=self.cfg.task_rot_clip)

                # Compute axes safely (avoid div-by-zero)
                axis = torch.zeros_like(axis_angle)
                nonzero = angles > 1e-8
                if nonzero.any():
                    axis[nonzero] = axis_angle[nonzero] / angles[nonzero].unsqueeze(-1)

                # Reconstruct quaternion from clipped axis-angle
                quat_delta = math_utils.quat_from_angle_axis(clipped_angles, axis)

                self._residual_actions[:, 0:3] = pos
                self._residual_actions[:, 3:7] = quat_delta
            else:
                self._residual_actions[:] = actions
        elif not self.cfg.student_passthrough:
            # Residual mode: clip PPO actions to the residual window
            self._residual_actions[:] = torch.clamp(
                actions, -self.cfg.residual_clip, self.cfg.residual_clip
            )
        else:
            # Passthrough mode: student outputs absolute joint positions
            # We store them in residual_actions too for consistency, but without clipping
            self._residual_actions[:] = actions

    # ---------------------------------------------------- apply_actions --

    def apply_actions(self):
        # Auto-reset envs whose episode just started
        if hasattr(self._env, "episode_length_buf"):
            reset_ids = torch.nonzero(self._env.episode_length_buf == 0, as_tuple=False).squeeze(-1)
            if reset_ids.numel() > 0:
                self.reset(reset_ids)

        # Lazily resolve body IDs (bodies only exist after scene creation)
        if self._tip_body_id is None:
            tip_ids, _ = self.robot.find_bodies(self.cfg.tip_body_name)
            self._tip_body_id = tip_ids[0]
            wrist_ids, _ = self.robot.find_bodies(self.cfg.wrist_body_name)
            self._wrist_body_id = wrist_ids[0]

        # Initialise geometry for envs that just reset
        newly_ready = ~self._geometry_ready
        if newly_ready.any():
            ids = torch.nonzero(newly_ready, as_tuple=False).squeeze(-1)
            self._init_geometry(ids)

        # Compute per-env IK target and step
        ik_action_base = self._compute_ik_targets()  # (N, 7)
        if self.cfg.residual_in_task_space:
            # Task-space residuals are corrections on top of the absolute IK pose.
            # The absolute base pose is left unchanged; only the residual is weighted.
            ik_action = self._apply_task_space_residual(
                ik_action_base, self.cfg.residual_weight * self.cfg.alpha
            )
        else:
            ik_action = ik_action_base

        # Run the IK term to compute and apply joint position targets to the robot.
        # The DifferentialInverseKinematicsAction.apply_actions() calls
        # asset.set_joint_position_target(...) internally, so we just run it
        # and then read back the target that was set on the articulation.
        with torch.no_grad():
            self._ik_term.process_actions(ik_action)
            self._ik_term.apply_actions()

        # Capture the joint position targets that the IK just wrote to the robot.
        # joint_pos_target is kept in sync by the articulation after set_joint_position_target().
        ik_joint_ids = getattr(self._ik_term, "_joint_ids", slice(None))
        self._base_actions[:] = self.robot.data.joint_pos_target[:, ik_joint_ids]

        if self.cfg.residual_in_task_space:
            self._fused_actions[:] = torch.clamp(self._base_actions, self._joint_min, self._joint_max)
        elif self.cfg.student_passthrough:
            # Student outputs absolute joint targets — apply directly
            self._fused_actions[:] = torch.clamp(self._raw_actions, self._joint_min, self._joint_max)
        else:
            # ResiP fusion: combine base IK target with PPO residual correction
            fused = (
                self.cfg.base_weight * self._base_actions
                + self.cfg.residual_weight * self.cfg.alpha * self._residual_actions
            )
            self._fused_actions[:] = torch.clamp(fused, self._joint_min, self._joint_max)

        # CRITICAL: Overwrite the joint position targets that the IK term set.
        # Without this, the residual correction has zero effect on the robot.
        self.robot.set_joint_position_target(self._fused_actions, joint_ids=self._joint_ids)

        # Advance phase counters
        self._step_counter += 1

    # ----------------------------------------- geometry initialisation --

    def _init_geometry(self, env_ids: torch.Tensor):
        """Compute approach target, port frame, and wrist-in-tip offset for *env_ids*."""
        robot = self.robot
        N_init = env_ids.numel()

        root_pos_w = robot.data.root_pos_w[env_ids]
        root_quat_w = robot.data.root_quat_w[env_ids]

        tip_pos_w = robot.data.body_pos_w[env_ids, self._tip_body_id]
        tip_quat_w = robot.data.body_quat_w[env_ids, self._tip_body_id]
        wrist_pos_w = robot.data.body_pos_w[env_ids, self._wrist_body_id]
        wrist_quat_w = robot.data.body_quat_w[env_ids, self._wrist_body_id]

        # Port pose from USD stage (local offset relative to nic_card root)
        # We compute this once and cache it, then combine with current physics root
        if not hasattr(self, "_port_local_pos_b"):
            stage = sim_utils.get_current_stage()
            local_pos_list, local_quat_list = [], []
            for env_i in range(self.num_envs):
                nic_prim = stage.GetPrimAtPath(f"/World/envs/env_{env_i}/{self.cfg.port_asset_name}")
                nic_usd_pos, nic_usd_quat = sim_utils.resolve_prim_pose(nic_prim)
                nic_usd_pos_t = torch.tensor(nic_usd_pos, dtype=torch.float32, device=self.device).unsqueeze(0)
                nic_usd_quat_t = torch.tensor(nic_usd_quat, dtype=torch.float32, device=self.device).unsqueeze(0)
                
                port_prim = stage.GetPrimAtPath(self.cfg.port_prim_path.format(env_i=env_i))
                port_usd_pos, port_usd_quat = sim_utils.resolve_prim_pose(port_prim)
                port_usd_pos_t = torch.tensor(port_usd_pos, dtype=torch.float32, device=self.device).unsqueeze(0)
                port_usd_quat_t = torch.tensor(port_usd_quat, dtype=torch.float32, device=self.device).unsqueeze(0)
                
                loc_p, loc_q = math_utils.subtract_frame_transforms(nic_usd_pos_t, nic_usd_quat_t, port_usd_pos_t, port_usd_quat_t)
                local_pos_list.append(loc_p[0])
                local_quat_list.append(loc_q[0])
                
            self._port_local_pos_b = torch.stack(local_pos_list)
            self._port_local_quat_b = torch.stack(local_quat_list)
            
        nic_card = self._env.scene[self.cfg.port_asset_name]
        nic_root_pos_w = nic_card.data.root_pos_w[env_ids]
        nic_root_quat_w = nic_card.data.root_quat_w[env_ids]
        
        port_pos_w, port_quat_w = math_utils.combine_frame_transforms(
            nic_root_pos_w, nic_root_quat_w, 
            self._port_local_pos_b[env_ids], self._port_local_quat_b[env_ids]
        )

        # Convert to robot-base frame
        tip_pos_b, tip_quat_b = math_utils.subtract_frame_transforms(root_pos_w, root_quat_w, tip_pos_w, tip_quat_w)
        wrist_pos_b, wrist_quat_b = math_utils.subtract_frame_transforms(root_pos_w, root_quat_w, wrist_pos_w, wrist_quat_w)
        port_pos_b, port_quat_b = math_utils.subtract_frame_transforms(root_pos_w, root_quat_w, port_pos_w, port_quat_w)

        # Wrist offset relative to tip (constant for a rigid robot). Prefer the
        # authored fixed-joint parent/child transform, then fall back to the
        # current simulated body poses.
        wrist_in_tip_pos, wrist_in_tip_quat = math_utils.subtract_frame_transforms(
            tip_pos_b, tip_quat_b, wrist_pos_b, wrist_quat_b
        )
        authored_wrist_in_tip = self._get_authored_wrist_in_tip_offset(env_ids)
        if authored_wrist_in_tip is not None:
            wrist_in_tip_pos, wrist_in_tip_quat = authored_wrist_in_tip

        # Port surface pose (link at max depth, surface is above by offset)
        port_surface_pos_b = port_pos_b.clone()
        port_surface_pos_b[:, 2] += self.cfg.port_surface_offset

        # Approach target: XY aligned with port surface, Z = surface_z + approach_height
        approach_tip_pos_b = port_surface_pos_b.clone()
        approach_tip_pos_b[:, 2] += self.cfg.approach_height

        # Rotate the SC tip frame +90 degrees about X, then 180 degrees about
        # the resulting local Z axis so it faces the port frame.
        q_x_90 = torch.tensor(
            [[math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0]], device=self.device
        ).repeat(N_init, 1)
        q_z_180 = torch.tensor(
            [[0.0, 0.0, 0.0, 1.0]], device=self.device
        ).repeat(N_init, 1)
        flip = math_utils.quat_mul(q_x_90, q_z_180)
        target_tip_quat_b = math_utils.quat_mul(port_quat_b, flip)

        # Store into persistent buffers
        self._approach_tip_pos_b[env_ids] = approach_tip_pos_b
        self._target_tip_quat_b[env_ids] = target_tip_quat_b
        self._wrist_in_tip_pos[env_ids] = wrist_in_tip_pos
        self._wrist_in_tip_quat[env_ids] = wrist_in_tip_quat
        self._port_pos_b[env_ids] = port_pos_b
        self._port_surface_pos_b[env_ids] = port_surface_pos_b
        self._z_offset[env_ids] = self.cfg.approach_height + self.cfg.port_surface_offset
        self._insert_tip_pos_b[env_ids] = approach_tip_pos_b.clone()

        # Snapshot of tip pose at reset time (used for slerp)
        # We overwrite step counter so slerp starts from zero
        self._step_counter[env_ids] = 0
        self._phase[env_ids] = _Phase.APPROACH
        self._geometry_ready[env_ids] = True

        # Cache the tip pose at the beginning of the approach phase so we can
        # interpolate from it even after later steps.
        # We repurpose _insert_tip_pos_b as a "start tip pos" scratch for now
        # and keep a separate start buffer.
        if not hasattr(self, "_approach_start_tip_pos_b"):
            self._approach_start_tip_pos_b = torch.zeros_like(self._approach_tip_pos_b)
            self._approach_start_tip_quat_b = torch.zeros_like(self._target_tip_quat_b)
            self._approach_start_tip_quat_b[:, 0] = 1.0
        self._approach_start_tip_pos_b[env_ids] = tip_pos_b
        self._approach_start_tip_quat_b[env_ids] = tip_quat_b

        if os.getenv("CHEAT_DEBUG_APPROACH_POSE", "0") == "1":
            roll, pitch, yaw = math_utils.euler_xyz_from_quat(target_tip_quat_b)
            for local_i, env_id in enumerate(env_ids.tolist()):
                pos = approach_tip_pos_b[local_i].detach().cpu().tolist()
                quat = target_tip_quat_b[local_i].detach().cpu().tolist()
                euler_rad = [roll[local_i].item(), pitch[local_i].item(), yaw[local_i].item()]
                euler_deg = [math.degrees(v) for v in euler_rad]
                print(
                    f"[CHEAT_DEBUG_APPROACH_POSE][env_{env_id}] "
                    f"tip_body={self.cfg.tip_body_name} "
                    f"approach_pos_b_xyz={pos} "
                    f"approach_quat_b_wxyz={quat} "
                    f"approach_euler_xyz_rad={euler_rad} "
                    f"approach_euler_xyz_deg={euler_deg}"
                )

    def _get_authored_wrist_in_tip_offset(
        self, env_ids: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor] | None:
        """Return wrist pose in tip frame from the gripper attach joint, if available."""
        joint_name = self.cfg.gripper_attach_joint_name
        if not joint_name:
            return None

        try:
            from pxr import UsdPhysics
        except ImportError:
            return None

        stage = sim_utils.get_current_stage()
        pos_list, quat_list = [], []
        for env_id in env_ids.tolist():
            robot_prim = stage.GetPrimAtPath(f"/World/envs/env_{env_id}/Robot")
            if not robot_prim.IsValid():
                return None

            joint_prim = None
            for prim in stage.Traverse():
                if prim.GetName() == joint_name and str(prim.GetPath()).startswith(str(robot_prim.GetPath())):
                    joint_prim = prim
                    break
            if joint_prim is None or not joint_prim.IsValid():
                return None

            joint = UsdPhysics.Joint(joint_prim)
            body0_targets = joint.GetBody0Rel().GetTargets()
            body1_targets = joint.GetBody1Rel().GetTargets()
            if not body0_targets or not body1_targets:
                return None

            body0_prim = stage.GetPrimAtPath(body0_targets[0])
            body1_prim = stage.GetPrimAtPath(body1_targets[0])
            body0_name = body0_prim.GetName()
            body1_name = body1_prim.GetName()
            body0_pos, body0_quat = self._resolve_prim_pose_tensor(body0_prim)
            body1_pos, body1_quat = self._resolve_prim_pose_tensor(body1_prim)

            if body0_name == self.cfg.tip_body_name and body1_name == self.cfg.wrist_body_name:
                wrist_pos, wrist_quat = math_utils.subtract_frame_transforms(
                    body0_pos, body0_quat, body1_pos, body1_quat
                )
            elif body0_name == self.cfg.wrist_body_name and body1_name == self.cfg.tip_body_name:
                wrist_pos, wrist_quat = math_utils.subtract_frame_transforms(
                    body1_pos, body1_quat, body0_pos, body0_quat
                )
            else:
                wrist_prim = self._find_child_prim_by_name(robot_prim, self.cfg.wrist_body_name)
                tip_prim = self._find_child_prim_by_name(robot_prim, self.cfg.tip_body_name)
                if wrist_prim is None or tip_prim is None:
                    return None
                wrist_pos_w, wrist_quat_w = self._resolve_prim_pose_tensor(wrist_prim)
                tip_pos_w, tip_quat_w = self._resolve_prim_pose_tensor(tip_prim)
                wrist_pos, wrist_quat = math_utils.subtract_frame_transforms(
                    tip_pos_w, tip_quat_w, wrist_pos_w, wrist_quat_w
                )

            pos_list.append(wrist_pos[0])
            quat_list.append(wrist_quat[0])

        return torch.stack(pos_list), torch.stack(quat_list)

    def _find_child_prim_by_name(self, root_prim, name: str):
        """Find a descendant prim by name below *root_prim*."""
        stage = sim_utils.get_current_stage()
        root_path = str(root_prim.GetPath())
        for prim in stage.Traverse():
            if prim.GetName() == name and str(prim.GetPath()).startswith(root_path):
                return prim
        return None

    def _resolve_prim_pose_tensor(self, prim) -> tuple[torch.Tensor, torch.Tensor]:
        """Resolve a USD prim pose as batched tensors on this action term's device."""
        pos, quat = sim_utils.resolve_prim_pose(prim)
        pos_t = torch.tensor(pos, dtype=torch.float32, device=self.device).unsqueeze(0)
        quat_t = torch.tensor(quat, dtype=torch.float32, device=self.device).unsqueeze(0)
        return pos_t, quat_t

    # ----------------------------------------------- IK target compute --

    def _compute_ik_targets(self) -> torch.Tensor:
        """Return a (N, 7) absolute-pose IK action for all environments."""
        N = self.num_envs

        # We compute per-env targets by phase and concatenate
        # For simplicity, process all envs uniformly (phase check per env)
        step = self._step_counter  # (N,)
        approach_steps = self.cfg.approach_steps
        hold_steps = self.cfg.approach_hold_steps

        tip_pos_target = torch.zeros(N, 3, device=self.device)
        tip_quat_target = self._target_tip_quat_b.clone()

        for phase in [_Phase.APPROACH, _Phase.APPROACH_HOLD, _Phase.DESCENT, _Phase.SETTLED]:
            mask = (self._phase == int(phase))
            if not mask.any():
                continue

            if phase == _Phase.APPROACH:
                # Slerp from start to approach target
                frac = (step[mask].float() + 1.0) / approach_steps
                frac = frac.clamp(0.0, 1.0)

                start_pos = self._approach_start_tip_pos_b[mask] if hasattr(self, "_approach_start_tip_pos_b") else self._port_pos_b[mask]
                start_quat = self._approach_start_tip_quat_b[mask] if hasattr(self, "_approach_start_tip_quat_b") else self._target_tip_quat_b[mask]

                for i, (f, m_idx) in enumerate(zip(frac.tolist(), mask.nonzero(as_tuple=False).squeeze(-1).tolist())):
                    tip_pos_target[m_idx] = (1.0 - f) * start_pos[i] + f * self._approach_tip_pos_b[m_idx]
                    tip_quat_target[m_idx] = _quat_slerp(start_quat[i:i+1], self._target_tip_quat_b[m_idx:m_idx+1], f)[0]

                # Advance to APPROACH_HOLD when done
                done = (step[mask] >= approach_steps - 1)
                done_global = mask.clone()
                done_global[mask] = done
                if done_global.any():
                    self._phase[done_global] = _Phase.APPROACH_HOLD
                    self._step_counter[done_global] = 0

            elif phase == _Phase.APPROACH_HOLD:
                tip_pos_target[mask] = self._approach_tip_pos_b[mask]
                # Advance after hold steps
                done = (step[mask] >= hold_steps - 1)
                done_global = mask.clone()
                done_global[mask] = done
                if done_global.any():
                    self._phase[done_global] = _Phase.DESCENT
                    self._step_counter[done_global] = 0
                    self._insert_tip_pos_b[done_global] = self._approach_tip_pos_b[done_global].clone()

            elif phase == _Phase.DESCENT:
                local_step = step[mask].tolist()
                mask_indices = mask.nonzero(as_tuple=False).squeeze(-1).tolist()
                for i, m_idx in enumerate(mask_indices):
                    s = local_step[i]
                    z_off = self._z_offset[m_idx].item()
                    # Check if we should descend
                    curr_tip_w = self.robot.data.body_pos_w[m_idx, self._tip_body_id]
                    curr_tip_b, _ = math_utils.subtract_frame_transforms(
                        self.robot.data.root_pos_w[m_idx:m_idx+1],
                        self.robot.data.root_quat_w[m_idx:m_idx+1],
                        curr_tip_w.unsqueeze(0),
                        self.robot.data.body_quat_w[m_idx:m_idx+1, self._tip_body_id],
                    )
                    # z_off is measured from the port link base, so do not add the
                    # surface offset a second time here.
                    target_z = self._port_pos_b[m_idx, 2].item() + z_off
                    current_z = curr_tip_b[0, 2].item()
                    if current_z - target_z < self.cfg.descent_max_z_error:
                        self._z_offset[m_idx] -= self.cfg.descent_step_size
                    # Spiral wiggle
                    radius = min(self.cfg.spiral_max_radius, self.cfg.spiral_growth_rate * s)
                    angle = self.cfg.spiral_omega * s
                    x_off = radius * math.cos(angle)
                    y_off = radius * math.sin(angle)
                    self._insert_tip_pos_b[m_idx, 0] = self._approach_tip_pos_b[m_idx, 0] + x_off
                    self._insert_tip_pos_b[m_idx, 1] = self._approach_tip_pos_b[m_idx, 1] + y_off
                    self._insert_tip_pos_b[m_idx, 2] = self._port_pos_b[m_idx, 2] + self._z_offset[m_idx]
                    tip_pos_target[m_idx] = self._insert_tip_pos_b[m_idx]
                    # Transition to SETTLED
                    if self._z_offset[m_idx] <= -self.cfg.insertion_depth:
                        self._phase[m_idx] = _Phase.SETTLED
                        self._step_counter[m_idx] = 0

            elif phase == _Phase.SETTLED:
                tip_pos_target[mask] = self._insert_tip_pos_b[mask]

        # Convert tip targets to wrist targets for IK
        wrist_pos_target, wrist_quat_target = math_utils.combine_frame_transforms(
            tip_pos_target, tip_quat_target,
            self._wrist_in_tip_pos, self._wrist_in_tip_quat,
        )
        return _make_ik_action(wrist_pos_target, wrist_quat_target, N, self.device)

    def _apply_task_space_residual(self, ik_action: torch.Tensor, residual_weight: float = 1.0) -> torch.Tensor:
        """Apply a task-space residual (pos residual + quat residual) to the IK target.
        
        The residual quaternion is applied as a right-multiplicative correction in the 
        end-effector frame: quat_new = quat_base * (identity slerp toward quat_residual by weight).
        This makes small residuals correspond to local end-effector frame perturbations.
        
        Args:
            ik_action: Base IK action (N, 7) with [pos (3), quat (4)]
            residual_weight: Weight to scale the residual (default 1.0, range [0, 1])
        """
        pos = ik_action[:, 0:3]
        quat = ik_action[:, 3:7]
        # Scale position residual by weight
        residual_pos = residual_weight * self._residual_actions[:, 0:3]
        
        # For quaternion, interpolate from identity to residual by weight factor
        # This ensures that weight=0 → identity rotation, weight=1 → full residual rotation
        residual_quat = self._residual_actions[:, 3:7]
        identity_quat = torch.tensor([1.0, 0.0, 0.0, 0.0], device=residual_quat.device, dtype=residual_quat.dtype)
        # Slerp between identity and residual: (1-t)*identity + t*residual, normalized
        weighted_quat = (1.0 - residual_weight) * identity_quat + residual_weight * residual_quat
        weighted_quat = math_utils.normalize(weighted_quat)
        
        # Right-multiply: apply the weighted rotation residual in the end-effector frame
        quat_corrected = math_utils.quat_mul(quat, weighted_quat)
        return torch.cat([pos + residual_pos, quat_corrected], dim=-1)

    def __del__(self):
        pass


# ---------------------------------------------------------------------------
# Configuration dataclass
# ---------------------------------------------------------------------------

@configclass
class CheatInsertionActionCfgSC(ActionTermCfg):
    """Configuration for the cheat-insertion base-policy action term."""

    class_type: type[ActionTerm] = CheatInsertionActionSC

    # ---- mandatory ----
    asset_name: str = MISSING
    joint_names: list[str] = MISSING
    low_level_actions: ActionTermCfg = MISSING

    # ---- robot body names ----
    tip_body_name: str = "sc_tip_link"
    wrist_body_name: str = "wrist_3_link"
    gripper_attach_joint_name: str = "gripper_attach_joint"
    """Fixed joint whose parent/child links define the gripper attachment transform."""

    # ---- port scene entity & USD prim path template ----
    # Used to dynamically compute the port pose when the port's rigid body is randomized
    port_asset_name: str = "nic_card"
    # Use {env_i} as a placeholder for the environment index, e.g.
    #   "/World/envs/env_{env_i}/nic_card/sfp_port_0_link"
    port_prim_path: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link"

    # ---- port geometry offsets ----
    port_surface_offset: float = 0.0458
    """Offset from port depth link to port surface along +Z (m)."""

    # ---- cheat-code motion parameters ----
    approach_height: float = 0.05
    """Z offset above the port for the approach waypoint (m)."""

    approach_steps: int = 200
    """Number of env steps for the linear approach interpolation."""

    approach_hold_steps: int = 50
    """Steps to hold at the approach waypoint before descending."""

    insertion_depth: float = 0.005
    """How far below the port surface to push (m)."""

    descent_step_size: float = 0.0005
    """Z decrement per step during the insertion descent (m)."""

    descent_max_z_error: float = 0.005
    """Max Z error before descent is paused (compliance simulation)."""

    spiral_growth_rate: float = 0.000015
    """Radius growth per step for the spiral search (m/step)."""

    spiral_max_radius: float = 0.004
    """Maximum spiral search radius (m)."""

    spiral_omega: float = 0.2
    """Angular velocity for the spiral search (rad/step)."""

    student_passthrough: bool = False
    """If True, ignore fusion and apply policy actions directly as absolute joint targets.
    IK still runs and populates base_actions for the teacher.
    """

    # ---- ResiP fusion ----
    alpha: float = 0.1
    residual_clip: float = 0.2
    base_weight: float = 1.0
    """Weight applied to the cheat base-policy output."""
    residual_weight: float = 0.0
    """Weight for the PPO residual correction (0 = debug cheat only)."""

    # ---- task-space residuals ----
    residual_in_task_space: bool = False
    """If True, PPO residuals are 7D task-space deltas (dx, dy, dz, dqw, dqx, dqy, dqz)."""
    task_pos_clip: float = 0.01
    """Clip for task-space position residuals (m)."""
    task_rot_clip: float = 0.2
    """Maximum rotation (rad) for task-space quaternion residuals (clipped via axis-angle)."""
