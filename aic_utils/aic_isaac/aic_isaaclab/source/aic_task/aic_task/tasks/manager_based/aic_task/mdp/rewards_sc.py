# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""SC reward functions for the aic task (UR5e assembly with task board).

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

    # Joint-space residuals: standard L2 on the residual vector.
    if residual.shape[-1] != 7:
        return torch.sum(torch.square(residual), dim=-1)

    # Task-space residuals: [dx, dy, dz, dqw, dqx, dqy, dqz].
    # Penalize position deltas directly and quaternion delta via angular error
    # w.r.t. identity, so "no rotation residual" gets zero penalty.
    pos_penalty = torch.sum(torch.square(residual[:, 0:3]), dim=-1)
    identity = torch.tensor([1.0, 0.0, 0.0, 0.0], device=env.device).repeat(env.num_envs, 1)
    rot_error = quat_error_magnitude(residual[:, 3:7], identity)
    rot_penalty = torch.square(rot_error)
    return pos_penalty + rot_penalty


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


# ---------------------------------------------------------------------------
# Tip-to-port rewards (for cheat-insertion base policy)
#
# These measure the actual robot tip body position against the port frame
# from the USD stage. Unlike insertion_depth_progress, they work even when
# the plug/socket scene objects are kinematic (static).
# ---------------------------------------------------------------------------


def _get_port_poses(
    env: ManagerBasedRLEnv,
    port_prim_template: str,
    nic_card_name: str = "nic_card"
) -> tuple[torch.Tensor, torch.Tensor]:
    """Dynamically compute port world poses by combining the SC plug root with USD local offset."""
    port_asset_name = getattr(env.cfg, "port_asset_name", nic_card_name)
    port_asset = env.scene[port_asset_name]
    
    if not hasattr(env, "_sc_port_local_pos"):
        import isaaclab.sim as sim_utils
        from isaaclab.utils.math import subtract_frame_transforms
        stage = sim_utils.get_current_stage()
        local_pos_list, local_quat_list = [], []
        
        for i in range(env.num_envs):
            asset_prim = stage.GetPrimAtPath(f"/World/envs/env_{i}/{port_asset_name}")
            asset_usd_pos, asset_usd_quat = sim_utils.resolve_prim_pose(asset_prim)
            asset_usd_pos_t = torch.tensor(asset_usd_pos, dtype=torch.float32, device=env.device).unsqueeze(0)
            asset_usd_quat_t = torch.tensor(asset_usd_quat, dtype=torch.float32, device=env.device).unsqueeze(0)
            
            port_prim = stage.GetPrimAtPath(port_prim_template.format(env_i=i))
            port_usd_pos, port_usd_quat = sim_utils.resolve_prim_pose(port_prim)
            port_usd_pos_t = torch.tensor(port_usd_pos, dtype=torch.float32, device=env.device).unsqueeze(0)
            port_usd_quat_t = torch.tensor(port_usd_quat, dtype=torch.float32, device=env.device).unsqueeze(0)
            
            loc_p, loc_q = subtract_frame_transforms(asset_usd_pos_t, asset_usd_quat_t, port_usd_pos_t, port_usd_quat_t)
            local_pos_list.append(loc_p[0])
            local_quat_list.append(loc_q[0])
            
        env._sc_port_local_pos = torch.stack(local_pos_list)
        env._sc_port_local_quat = torch.stack(local_quat_list)
        
    return combine_frame_transforms(
        port_asset.data.root_pos_w, port_asset.data.root_quat_w,
        env._sc_port_local_pos, env._sc_port_local_quat
    )


def _tip_to_port_relative_pose(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg,
    port_prim_template: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
) -> tuple[torch.Tensor, torch.Tensor]:
    """Return the tip pose expressed in the port frame."""
    asset: Articulation = env.scene[asset_cfg.name]
    body_id = asset_cfg.body_ids[0]
    tip_pos_w = asset.data.body_pos_w[:, body_id]
    tip_quat_w = asset.data.body_quat_w[:, body_id]
    port_pos_w, port_quat_w = _get_port_poses(env, port_prim_template)
    return subtract_frame_transforms(port_pos_w, port_quat_w, tip_pos_w, tip_quat_w)


def tip_to_port_axis_error(
    env: ManagerBasedRLEnv,
    axis_index: int,
    asset_cfg: SceneEntityCfg,
    port_prim_template: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
) -> torch.Tensor:
    """Absolute tip offset along a single port-frame axis."""
    rel_pos, _ = _tip_to_port_relative_pose(env, asset_cfg, port_prim_template)
    return torch.abs(rel_pos[:, axis_index])


def tip_to_port_orientation_error(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg,
    port_prim_template: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
) -> torch.Tensor:
    """Angular error (rad) between tip and port frames."""
    _, rel_quat = _tip_to_port_relative_pose(env, asset_cfg, port_prim_template)
    identity = torch.tensor([1.0, 0.0, 0.0, 0.0], device=env.device).repeat(env.num_envs, 1)
    return quat_error_magnitude(rel_quat, identity)


def tip_to_port_distance(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg,
    port_prim_template: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
) -> torch.Tensor:
    """L2 distance between the robot tip body and the dynamically computed port frame."""
    asset: Articulation = env.scene[asset_cfg.name]
    body_id = asset_cfg.body_ids[0]
    tip_pos_w = asset.data.body_pos_w[:, body_id]  # (N, 3)
    port_pos_w, _ = _get_port_poses(env, port_prim_template)
    return torch.norm(tip_pos_w - port_pos_w, dim=-1)


def tip_to_port_distance_tanh(
    env: ManagerBasedRLEnv,
    std: float,
    asset_cfg: SceneEntityCfg,
    port_prim_template: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
) -> torch.Tensor:
    """Dense reward: 1 − tanh(distance / std).  1.0 when tip is exactly at port."""
    dist = tip_to_port_distance(env, asset_cfg, port_prim_template)
    return 1.0 - torch.tanh(dist / std)


def tip_to_port_distance_exp(
    env: ManagerBasedRLEnv,
    sigma: float,
    asset_cfg: SceneEntityCfg,
    port_prim_template: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
) -> torch.Tensor:
    """Gaussian (exponential) kernel reward.  Sharp peak near the port."""
    dist = tip_to_port_distance(env, asset_cfg, port_prim_template)
    return torch.exp(-(dist ** 2) / (sigma ** 2))


def tip_to_port_z_progress(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg,
    approach_height: float = 0.05,
    xy_tolerance: float = 0.005,
    port_prim_template: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
    port_surface_offset: float = 0.0458,
) -> torch.Tensor:
    """Normalised vertical progress: 0 at approach height, 1 at port Z level.
    
    Progress is multiplied by an XY alignment factor to prevent the agent from
    "reward hacking" by sliding the plug down the outside of the port.
    """
    asset: Articulation = env.scene[asset_cfg.name]
    body_id = asset_cfg.body_ids[0]
    tip_pos_w = asset.data.body_pos_w[:, body_id]

    port_pos_w, _ = _get_port_poses(env, port_prim_template)

    # Z progress is measured relative to the port surface, not the port link base.
    port_surf_pos_w = port_pos_w.clone()
    port_surf_pos_w[:, 2] += port_surface_offset
    z_above = tip_pos_w[:, 2] - port_surf_pos_w[:, 2]
    z_progress = 1.0 - torch.clamp(z_above / max(approach_height, 1e-6), 0.0, 1.0)
    
    # XY Alignment: 1.0 when perfectly aligned, drops off as it moves away
    xy_dist = torch.norm(tip_pos_w[:, :2] - port_surf_pos_w[:, :2], dim=-1)
    xy_alignment = torch.exp(-(xy_dist ** 2) / (xy_tolerance ** 2))
    
    return z_progress * xy_alignment


def tip_to_port_success_condition(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg,
    position_tolerance: float = 0.005,
    port_prim_template: str = "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
    xy_tolerance: float | None = None,
    z_min_offset: float | None = None,
    z_max_offset: float | None = None,
) -> torch.Tensor:
    """Termination condition for tip insertion success.

    Args:
        asset_cfg: SceneEntityCfg for the robot, with ``body_names`` set to the
            tip link (e.g. ``"sfp_tip_link"``).
        position_tolerance: L2 distance threshold (m) used in default radial mode.
        port_prim_template: USD prim path template with ``{env_i}`` placeholder.
        xy_tolerance: Optional XY radial tolerance (m) around the port center.
            If provided, switches success logic to XY+Z window mode.
        z_min_offset: Optional lower bound (m) for ``tip_z - port_z``.
            Negative values mean the tip is below the port plane.
        z_max_offset: Optional upper bound (m) for ``tip_z - port_z``.

    Returns:
        Boolean tensor (num_envs,).  True = insertion success.
    """
    if xy_tolerance is None and z_min_offset is None and z_max_offset is None:
        dist = tip_to_port_distance(env, asset_cfg, port_prim_template)
        return dist < position_tolerance

    asset: Articulation = env.scene[asset_cfg.name]
    body_id = asset_cfg.body_ids[0]
    tip_pos_w = asset.data.body_pos_w[:, body_id]
    port_pos_w, _ = _get_port_poses(env, port_prim_template)
    delta = tip_pos_w - port_pos_w

    xy_tol = position_tolerance if xy_tolerance is None else xy_tolerance
    xy_ok = torch.norm(delta[:, :2], dim=-1) < xy_tol

    z_ok = torch.ones(env.num_envs, dtype=torch.bool, device=env.device)
    if z_min_offset is not None:
        z_ok = z_ok & (delta[:, 2] >= z_min_offset)
    if z_max_offset is not None:
        z_ok = z_ok & (delta[:, 2] <= z_max_offset)

    return xy_ok & z_ok

def joint_jerk_l2(env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")) -> torch.Tensor:
    """Penalize joint jerk using L2-norm."""
    asset: Articulation = env.scene[asset_cfg.name]
    curr_acc = asset.data.joint_acc
    if not hasattr(env, "_prev_joint_acc"):
        env._prev_joint_acc = curr_acc.clone()
    jerk = (curr_acc - env._prev_joint_acc) / env.step_dt
    env._prev_joint_acc[:] = curr_acc
    return torch.sum(torch.square(jerk), dim=1)


def body_lin_jerk_l2(env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")) -> torch.Tensor:
    """Penalize body linear jerk using L2-norm."""
    asset: Articulation = env.scene[asset_cfg.name]
    curr_acc = asset.data.body_lin_acc_w[:, asset_cfg.body_ids[0]]
    if not hasattr(env, "_prev_body_lin_acc"):
        env._prev_body_lin_acc = curr_acc.clone()
    jerk = (curr_acc - env._prev_body_lin_acc) / env.step_dt
    env._prev_body_lin_acc[:] = curr_acc
    return torch.sum(torch.square(jerk), dim=1)


def body_lin_acc_l2(env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")) -> torch.Tensor:
    """Penalize body linear acceleration using L2-norm."""
    asset: Articulation = env.scene[asset_cfg.name]
    return torch.sum(torch.square(asset.data.body_lin_acc_w[:, asset_cfg.body_ids[0]]), dim=1)


def body_incoming_wrench_l2(env: ManagerBasedRLEnv, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Penalize incoming wrench magnitude on specified bodies."""
    asset: Articulation = env.scene[asset_cfg.name]
    # body_incoming_joint_wrench_b shape is (N, B, 6)
    wrench = asset.data.body_incoming_joint_wrench_b[:, asset_cfg.body_ids[0]]
    return torch.sum(torch.square(wrench), dim=1)


def body_incoming_wrench_force_tanh(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg,
    target_force: float,
    std: float,
) -> torch.Tensor:
    """Reward ATI force magnitude near a desired target band.

    Uses only the force part (Fx, Fy, Fz) of the 6D incoming wrench.
    """
    # TODO: could be extended to torques later. Check how it is calculated in AIC Eval
    asset: Articulation = env.scene[asset_cfg.name]
    wrench = asset.data.body_incoming_joint_wrench_b[:, asset_cfg.body_ids[0]]
    force_mag = torch.norm(wrench[:, :3], dim=-1)
    return 1.0 - torch.tanh(torch.abs(force_mag - target_force) / max(std, 1.0e-6))


def step_penalty(env: ManagerBasedRLEnv) -> torch.Tensor:
    """Constant per-step cost to encourage faster task completion."""
    return torch.ones(env.num_envs, device=env.device)
