# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Reward functions for the aic task (UR5e assembly with task board).

Includes:
- Command-tracking rewards with exponential / tanh kernels (inspired by the
  gear-assembly deploy environment).
- A sparse reaching bonus.
- Smoothness and safety penalties (torques, joint acceleration, action rate).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import torch

from isaaclab.assets import Articulation, RigidObject
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils.math import combine_frame_transforms, quat_error_magnitude, quat_mul, subtract_frame_transforms

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def _relative_pose(
    env: ManagerBasedRLEnv,
    plug_cfg: SceneEntityCfg,
    socket_cfg: SceneEntityCfg,
) -> tuple[torch.Tensor, torch.Tensor]:
    plug: RigidObject = env.scene[plug_cfg.name]
    socket: RigidObject = env.scene[socket_cfg.name]
    rel_pos, rel_quat = subtract_frame_transforms(
        socket.data.root_pos_w,
        socket.data.root_quat_w,
        plug.data.root_pos_w,
        plug.data.root_quat_w,
    )
    return rel_pos, rel_quat


# ---------------------------------------------------------------------------
# Command-pose tracking (position)
# ---------------------------------------------------------------------------


def position_command_error(
    env: ManagerBasedRLEnv, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Penalize tracking of the position error using L2-norm."""
    asset: RigidObject = env.scene[asset_cfg.name]
    command = env.command_manager.get_command(command_name)
    des_pos_b = command[:, :3]
    des_pos_w, _ = combine_frame_transforms(
        asset.data.root_pos_w, asset.data.root_quat_w, des_pos_b
    )
    curr_pos_w = asset.data.body_pos_w[:, asset_cfg.body_ids[0]]  # type: ignore
    return torch.norm(curr_pos_w - des_pos_w, dim=1)


def position_command_error_tanh(
    env: ManagerBasedRLEnv, std: float, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Reward tracking of the position using the tanh kernel."""
    asset: RigidObject = env.scene[asset_cfg.name]
    command = env.command_manager.get_command(command_name)
    des_pos_b = command[:, :3]
    des_pos_w, _ = combine_frame_transforms(
        asset.data.root_pos_w, asset.data.root_quat_w, des_pos_b
    )
    curr_pos_w = asset.data.body_pos_w[:, asset_cfg.body_ids[0]]  # type: ignore
    distance = torch.norm(curr_pos_w - des_pos_w, dim=1)
    return 1 - torch.tanh(distance / std)


def position_command_error_exp(
    env: ManagerBasedRLEnv, sigma: float, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Reward position tracking using a Gaussian (exponential) kernel.

    Unlike tanh, this kernel drops off very steeply beyond *sigma*, providing
    almost no gradient far from the target while giving a strong signal
    close-in — ideal for fine insertion tasks.
    """
    asset: RigidObject = env.scene[asset_cfg.name]
    command = env.command_manager.get_command(command_name)
    des_pos_b = command[:, :3]
    des_pos_w, _ = combine_frame_transforms(
        asset.data.root_pos_w, asset.data.root_quat_w, des_pos_b
    )
    curr_pos_w = asset.data.body_pos_w[:, asset_cfg.body_ids[0]]  # type: ignore
    dist_sq = torch.sum(torch.square(curr_pos_w - des_pos_w), dim=1)
    return torch.exp(-dist_sq / (sigma**2))


# ---------------------------------------------------------------------------
# Command-pose tracking (orientation)
# ---------------------------------------------------------------------------


def orientation_command_error(
    env: ManagerBasedRLEnv, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Penalize orientation error (shortest-path angular distance in rad)."""
    asset: RigidObject = env.scene[asset_cfg.name]
    command = env.command_manager.get_command(command_name)
    des_quat_b = command[:, 3:7]
    des_quat_w = quat_mul(asset.data.root_quat_w, des_quat_b)
    curr_quat_w = asset.data.body_quat_w[:, asset_cfg.body_ids[0]]  # type: ignore
    return quat_error_magnitude(curr_quat_w, des_quat_w)


def orientation_command_error_tanh(
    env: ManagerBasedRLEnv, std: float, command_name: str, asset_cfg: SceneEntityCfg
) -> torch.Tensor:
    """Reward orientation tracking using the tanh kernel.

    Maps the angular error through ``1 - tanh(error / std)`` so that perfectly
    aligned orientations yield 1.0.
    """
    asset: RigidObject = env.scene[asset_cfg.name]
    command = env.command_manager.get_command(command_name)
    des_quat_b = command[:, 3:7]
    des_quat_w = quat_mul(asset.data.root_quat_w, des_quat_b)
    curr_quat_w = asset.data.body_quat_w[:, asset_cfg.body_ids[0]]  # type: ignore
    ang_error = quat_error_magnitude(curr_quat_w, des_quat_w)
    return 1.0 - torch.tanh(ang_error / std)


# ---------------------------------------------------------------------------
# Sparse reaching bonus
# ---------------------------------------------------------------------------


def ee_reaching_bonus(
    env: ManagerBasedRLEnv,
    threshold: float,
    command_name: str,
    asset_cfg: SceneEntityCfg,
) -> torch.Tensor:
    """Sparse +1 bonus when the EE is within *threshold* (m) of the command position."""
    asset: RigidObject = env.scene[asset_cfg.name]
    command = env.command_manager.get_command(command_name)
    des_pos_b = command[:, :3]
    des_pos_w, _ = combine_frame_transforms(
        asset.data.root_pos_w, asset.data.root_quat_w, des_pos_b
    )
    curr_pos_w = asset.data.body_pos_w[:, asset_cfg.body_ids[0]]  # type: ignore
    distance = torch.norm(curr_pos_w - des_pos_w, dim=1)
    return (distance < threshold).float()


# ---------------------------------------------------------------------------
# Smoothness / safety penalties
# ---------------------------------------------------------------------------


def joint_torques_l2(
    env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Penalize applied joint torques (L2 squared)."""
    asset: Articulation = env.scene[asset_cfg.name]
    return torch.sum(
        torch.square(asset.data.applied_torque[:, asset_cfg.joint_ids]), dim=1
    )


def joint_acc_l2(
    env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Penalize joint accelerations (L2 squared) for smoother motion."""
    asset: Articulation = env.scene[asset_cfg.name]
    return torch.sum(torch.square(asset.data.joint_acc[:, asset_cfg.joint_ids]), dim=1)


def joint_pos_limits(
    env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Penalize joints that exceed their soft position limits."""
    asset: Articulation = env.scene[asset_cfg.name]
    out_of_limits = -(
        asset.data.joint_pos[:, asset_cfg.joint_ids]
        - asset.data.soft_joint_pos_limits[:, asset_cfg.joint_ids, 0]
    ).clip(max=0.0)
    out_of_limits += (
        asset.data.joint_pos[:, asset_cfg.joint_ids]
        - asset.data.soft_joint_pos_limits[:, asset_cfg.joint_ids, 1]
    ).clip(min=0.0)
    return torch.sum(out_of_limits, dim=1)


def body_lin_acc_l2(
    env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")
) -> torch.Tensor:
    """Penalize linear acceleration of selected bodies (encourages gentle motion)."""
    asset: Articulation = env.scene[asset_cfg.name]
    return torch.sum(
        torch.norm(asset.data.body_lin_acc_w[:, asset_cfg.body_ids, :], dim=-1), dim=1
    )


def insertion_depth_progress(
    env: ManagerBasedRLEnv,
    plug_cfg: SceneEntityCfg,
    socket_cfg: SceneEntityCfg,
    target_depth: float,
    axis_index: int = 0,
) -> torch.Tensor:
    """Dense geometric insertion progress based on relative translation along socket axis."""
    rel_pos, _ = _relative_pose(env, plug_cfg, socket_cfg)
    depth = torch.clamp(-rel_pos[:, axis_index], min=0.0)
    return torch.clamp(depth / max(target_depth, 1.0e-6), max=1.0)


def insertion_success_condition(
    env: ManagerBasedRLEnv,
    plug_cfg: SceneEntityCfg,
    socket_cfg: SceneEntityCfg,
    position_tolerance: float,
    orientation_tolerance: float,
    contact_sensor_cfg: SceneEntityCfg | None = None,
    contact_threshold: float = 0.0,
) -> torch.Tensor:
    """Binary insertion success condition from geometry + contact force."""
    from isaaclab.sensors import ContactSensor

    rel_pos, rel_quat = _relative_pose(env, plug_cfg, socket_cfg)
    pos_ok = torch.norm(rel_pos, dim=-1) <= position_tolerance
    rot_ok = quat_error_magnitude(
        rel_quat,
        torch.tensor([1.0, 0.0, 0.0, 0.0], device=env.device).repeat(env.num_envs, 1),
    ) <= orientation_tolerance

    if contact_sensor_cfg is None:
        contact_ok = torch.ones(env.num_envs, dtype=torch.bool, device=env.device)
    else:
        contact_sensor: ContactSensor = env.scene.sensors[contact_sensor_cfg.name]
        contact_forces = contact_sensor.data.net_forces_w
        contact_mag = torch.norm(contact_forces.reshape(env.num_envs, -1, 3), dim=-1).max(dim=1).values
        contact_ok = contact_mag >= contact_threshold
    return pos_ok & rot_ok & contact_ok


def insertion_success_bonus(
    env: ManagerBasedRLEnv,
    plug_cfg: SceneEntityCfg,
    socket_cfg: SceneEntityCfg,
    position_tolerance: float,
    orientation_tolerance: float,
    contact_sensor_cfg: SceneEntityCfg | None = None,
    contact_threshold: float = 0.0,
) -> torch.Tensor:
    """Sparse insertion success bonus."""
    return insertion_success_condition(
        env,
        plug_cfg,
        socket_cfg,
        position_tolerance,
        orientation_tolerance,
        contact_sensor_cfg,
        contact_threshold,
    ).float()


def residual_action_l2(env: ManagerBasedRLEnv, action_name: str) -> torch.Tensor:
    """Penalize residual magnitude to keep corrections small and stable."""
    term = env.action_manager.get_term(action_name)
    residual = getattr(term, "residual_actions", None)
    if residual is None:
        return torch.zeros(env.num_envs, device=env.device)
    return torch.sum(torch.square(residual), dim=-1)


def insertion_contact_force_tanh(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg | None,
    target_force: float,
    std: float,
) -> torch.Tensor:
    """Reward contact force magnitude near a desired target band."""
    if sensor_cfg is None:
        return torch.zeros(env.num_envs, device=env.device)

    from isaaclab.sensors import ContactSensor

    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]
    contact_forces = contact_sensor.data.net_forces_w
    contact_mag = torch.norm(contact_forces.reshape(env.num_envs, -1, 3), dim=-1).max(dim=1).values
    return 1.0 - torch.tanh(torch.abs(contact_mag - target_force) / max(std, 1.0e-6))
