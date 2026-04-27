# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from __future__ import annotations

from dataclasses import MISSING
from typing import TYPE_CHECKING, Literal

import torch
import torch.nn.functional as F

from isaaclab.assets import Articulation
from isaaclab.managers import ActionTerm, ActionTermCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import combine_frame_transforms, compute_pose_error

from .resip_policy_client import ResiPPolicyClient

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


class ResiPActResidualAction(ActionTerm):
    """Frozen base-policy (remote server) with trainable residual action fusion.

    The term expects residual actions from PPO in joint-space and fuses them with
    the frozen base policy action as:

        a_final = clamp(a_base + alpha * delta)

    The fused action is then routed into the configured low-level joint action term.

    The base policy (ACT) outputs **absolute joint positions**. The server is called
    every sim step. LeRobot's internal ``_action_queue`` handles the chunk-level
    temporal buffering (only re-running the model every ``n_action_steps`` calls).
    This avoids double-buffering and the "step-and-hold" artifact.
    """

    cfg: ResiPActResidualActionCfg

    def __init__(self, cfg: ResiPActResidualActionCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)

        self.robot: Articulation = env.scene[cfg.asset_name]
        self._joint_ids, self._joint_names = self.robot.find_joints(cfg.joint_names)
        self._num_joints = len(self._joint_ids)

        if self._num_joints == self.robot.num_joints:
            self._joint_ids = slice(None)

        self._raw_actions = torch.zeros(self.num_envs, self._num_joints, device=self.device)
        self._residual_actions = torch.zeros_like(self._raw_actions)
        self._base_actions = torch.zeros_like(self._raw_actions)
        self._fused_actions = torch.zeros_like(self._raw_actions)

        self._joint_min = self.robot.data.soft_joint_pos_limits[:, self._joint_ids, 0].clone()
        self._joint_max = self.robot.data.soft_joint_pos_limits[:, self._joint_ids, 1].clone()

        # Optional state normalization buffers (kept None unless explicitly provided).
        self._state_mean: torch.Tensor | None = None
        self._state_std: torch.Tensor | None = None

        self._client = ResiPPolicyClient(
            host=self.cfg.policy_server_host,
            port=self.cfg.policy_server_port,
            timeout_ms=self.cfg.policy_server_timeout_ms,
            chunk_size=self.cfg.chunk_size,
            device=self.device,
        )

        self._low_level_action_term: ActionTerm = cfg.low_level_actions.class_type(cfg.low_level_actions, env)
        if self._low_level_action_term.action_dim != self._num_joints:
            raise ValueError(
                "Low-level action dimension mismatch. "
                f"Expected {self._num_joints}, got {self._low_level_action_term.action_dim}."
            )

    @property
    def action_dim(self) -> int:
        return self._num_joints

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

    def reset(self, env_ids: torch.Tensor | None = None):
        if env_ids is None:
            env_ids = torch.arange(self.num_envs, device=self.device)
        self._client.queue_reset_ids(env_ids)
        self._base_actions[env_ids] = 0.0
        self._residual_actions[env_ids] = 0.0
        self._fused_actions[env_ids] = 0.0
        self._raw_actions[env_ids] = 0.0
        self._low_level_action_term.reset(env_ids)

    def process_actions(self, actions: torch.Tensor):
        self._raw_actions[:] = actions
        self._residual_actions[:] = torch.clamp(actions, -self.cfg.residual_clip, self.cfg.residual_clip)

    def apply_actions(self):
        if hasattr(self._env, "episode_length_buf"):
            reset_env_ids = torch.nonzero(self._env.episode_length_buf == 0, as_tuple=False).squeeze(-1)
            if reset_env_ids.numel() > 0:
                self.reset(reset_env_ids)

        # Query the server every step. LeRobot's select_action() handles
        # chunk buffering internally (only runs the model every n_action_steps
        # calls, returning cached actions in between).
        all_env_ids = torch.arange(self.num_envs, device=self.device)
        obs_dict = self._build_lerobot_obs(all_env_ids)
        server_env_ids, base_action = self._client.fetch_action_chunk(all_env_ids, obs_dict)
        base_action = self._adapt_action_dim(base_action)

        # select_action returns (N_envs, action_dim) — one action per env per step
        if base_action.ndim == 3:
            # If server returns a chunk, take only the first step
            base_action = base_action[:, 0, :]

        self._base_actions[server_env_ids] = base_action

        # ResiP fusion: absolute joint target = base_weight * base + residual_weight * alpha * residual
        # Set residual_weight=0.0 to debug ACT base policy in isolation.
        fused = (
            self.cfg.base_weight * self._base_actions
            + self.cfg.residual_weight * self.cfg.alpha * self._residual_actions
        )
        self._fused_actions[:] = torch.clamp(fused, self._joint_min, self._joint_max)

        self._low_level_action_term.process_actions(self._fused_actions)
        self._low_level_action_term.apply_actions()

    def _adapt_action_dim(self, action_chunk: torch.Tensor) -> torch.Tensor:
        act_dim = action_chunk.shape[-1]
        if act_dim == self._num_joints:
            return action_chunk
        if act_dim > self._num_joints:
            if self.cfg.action_dim_adapter != "drop_last":
                raise ValueError(
                    f"ACT action dim ({act_dim}) exceeds residual joint dim ({self._num_joints}) and adapter is "
                    f"'{self.cfg.action_dim_adapter}'."
                )
            return action_chunk[..., : self._num_joints]
        if self.cfg.action_dim_adapter != "pad_zero":
            raise ValueError(
                f"ACT action dim ({act_dim}) is smaller than residual joint dim ({self._num_joints}) and adapter is "
                f"'{self.cfg.action_dim_adapter}'."
            )
        pad = torch.zeros(*action_chunk.shape[:-1], self._num_joints - act_dim, device=action_chunk.device)
        return torch.cat([action_chunk, pad], dim=-1)

    def _build_lerobot_obs(self, env_ids: torch.Tensor) -> dict[str, torch.Tensor]:
        center = self._prepare_camera_tensor("center_camera", env_ids, "observation.images.center_camera")
        left = self._prepare_camera_tensor("left_camera", env_ids, "observation.images.left_camera")
        right = self._prepare_camera_tensor("right_camera", env_ids, "observation.images.right_camera")

        ft_body_ids, _ = self.robot.find_bodies(self.cfg.ft_sensor_body_name)
        ft_body_id = ft_body_ids[0]

        # These are computed but not sent — kept for potential future use or debugging.
        # The ACT policy state uses joint_pos, joint_vel, and wrench from the configured F/T link.
        ee_pos = self.robot.data.body_pos_w[env_ids, ft_body_id]
        ee_quat_wxyz = self.robot.data.body_quat_w[env_ids, ft_body_id]

        q = self.robot.data.joint_pos[env_ids]
        qd = self.robot.data.joint_vel[env_ids]
        wrench = self.robot.data.body_incoming_joint_wrench_b[env_ids, ft_body_id]

        state = torch.zeros(env_ids.numel(), self.cfg.state_dim, device=self.device)
        state[:, 0:6] = q[:, :6]
        state[:, 6:12] = qd[:, :6]
        state[:, 12:18] = wrench

        if self._state_mean is not None and self._state_std is not None:
            state = (state - self._state_mean) / torch.clamp(self._state_std, min=1.0e-6)

        return {
            "observation.images.center_camera": center,
            "observation.images.left_camera": left,
            "observation.images.right_camera": right,
            "observation.state": state,
        }

    def _prepare_camera_tensor(self, scene_sensor_name: str, env_ids: torch.Tensor, stats_prefix: str) -> torch.Tensor:
        camera = self._env.scene[scene_sensor_name]
        rgb = camera.data.output["rgb"][env_ids]
        image = rgb.permute(0, 3, 1, 2).float() / 255.0

        if self.cfg.image_scale != 1.0:
            size = (
                max(1, int(image.shape[-2] * self.cfg.image_scale)),
                max(1, int(image.shape[-1] * self.cfg.image_scale)),
            )
            image = F.interpolate(image, size=size, mode="bilinear", align_corners=False)

        # Keep raw [0,1] tensors on the client side. Normalization is server-side.

        return image

    def __del__(self):
        try:
            self._client.close()
        except Exception:
            pass


@configclass
class ResiPActResidualActionCfg(ActionTermCfg):
    """Configuration for remote base-policy + residual action fusion term."""

    class_type: type[ActionTerm] = ResiPActResidualAction

    asset_name: str = MISSING
    joint_names: list[str] = MISSING
    low_level_actions: ActionTermCfg = MISSING

    policy_server_host: str = "127.0.0.1"
    policy_server_port: int = 5555
    policy_server_timeout_ms: int = 5000

    chunk_size: int = 30
    """ACT action chunk size. Must match the policy's ``n_action_steps``.
    Only used as metadata sent to the server; the actual chunk buffering
    is handled by LeRobot's ``select_action()`` internally."""

    alpha: float = 0.1
    residual_clip: float = 0.2

    base_weight: float = 1.0
    """Weight applied to the base (ACT) policy output. Set to 1.0 for normal operation."""

    residual_weight: float = 0.0
    """Weight applied to the residual (RL) correction. Set to 0.0 to debug ACT in isolation,
    1.0 for normal ResiP training."""

    state_dim: int = 18
    state_joint_dim: int = 6
    image_scale: float = 1.0

    ft_sensor_body_name: str = "ati_tool_link"
    command_name: str = "ee_pose"

    action_dim_adapter: Literal["drop_last", "pad_zero"] = "drop_last"