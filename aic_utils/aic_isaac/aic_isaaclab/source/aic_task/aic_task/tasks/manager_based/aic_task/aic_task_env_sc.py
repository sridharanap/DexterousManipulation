# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""SC custom RL environment for AIC tasks with extra logging."""

from __future__ import annotations

from collections.abc import Sequence

import torch

from isaaclab.envs import ManagerBasedRLEnv
from isaaclab.managers import SceneEntityCfg

from .mdp.rewards_sc import (
    tip_to_port_axis_error,
    tip_to_port_distance,
    tip_to_port_orientation_error,
)


class AICManagerBasedRLEnvSC(ManagerBasedRLEnv):
    """SC ManagerBasedRLEnv variant that logs tip-to-port metrics per episode."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)

        self._tip_port_asset_cfg = SceneEntityCfg(
            "robot",
            body_names=getattr(self.cfg, "tip_body_name", "sc_tip_link"),
        )
        self._tip_port_asset_cfg.resolve(self.scene)
        self._tip_port_port_prim_template = getattr(
            self.cfg,
            "tip_port_prim_template",
            "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
        )

        device = self.device
        num_envs = self.num_envs
        self._tip_port_metric_latest = {
            "distance": torch.zeros(num_envs, device=device),
            "orientation_error": torch.zeros(num_envs, device=device),
            "axis_error_x": torch.zeros(num_envs, device=device),
            "axis_error_y": torch.zeros(num_envs, device=device),
            "axis_error_z": torch.zeros(num_envs, device=device),
        }

    def _update_tip_port_metrics(self) -> None:
        """Update the latest tip-to-port metrics values from current step."""
        with torch.no_grad():
            self._tip_port_metric_latest["distance"] = tip_to_port_distance(
                self, self._tip_port_asset_cfg, self._tip_port_port_prim_template
            )
            self._tip_port_metric_latest["orientation_error"] = tip_to_port_orientation_error(
                self, self._tip_port_asset_cfg, self._tip_port_port_prim_template
            )
            self._tip_port_metric_latest["axis_error_x"] = tip_to_port_axis_error(
                self,
                0,
                self._tip_port_asset_cfg,
                self._tip_port_port_prim_template,
            )
            self._tip_port_metric_latest["axis_error_y"] = tip_to_port_axis_error(
                self,
                1,
                self._tip_port_asset_cfg,
                self._tip_port_port_prim_template,
            )
            self._tip_port_metric_latest["axis_error_z"] = tip_to_port_axis_error(
                self,
                2,
                self._tip_port_asset_cfg,
                self._tip_port_port_prim_template,
            )

    def _log_tip_port_metrics(self, env_ids: Sequence[int] | slice) -> None:
        """Log final tip-to-port metrics (mean of latest values across reset env_ids)."""
        self.extras["log"]["Metrics/tip_port_distance"] = torch.mean(
            self._tip_port_metric_latest["distance"][env_ids]
        ).item()
        self.extras["log"]["Metrics/tip_port_orientation_error"] = torch.mean(
            self._tip_port_metric_latest["orientation_error"][env_ids]
        ).item()
        self.extras["log"]["Metrics/tip_port_axis_error_x"] = torch.mean(
            self._tip_port_metric_latest["axis_error_x"][env_ids]
        ).item()
        self.extras["log"]["Metrics/tip_port_axis_error_y"] = torch.mean(
            self._tip_port_metric_latest["axis_error_y"][env_ids]
        ).item()
        self.extras["log"]["Metrics/tip_port_axis_error_z"] = torch.mean(
            self._tip_port_metric_latest["axis_error_z"][env_ids]
        ).item()

    def step(self, action: torch.Tensor):
        # process actions
        self.action_manager.process_action(action.to(self.device))

        self.recorder_manager.record_pre_step()

        # check if we need to do rendering within the physics loop
        is_rendering = self.sim.has_gui() or self.sim.has_rtx_sensors()

        # perform physics stepping
        for _ in range(self.cfg.decimation):
            self._sim_step_counter += 1
            # set actions into buffers
            self.action_manager.apply_action()
            # set actions into simulator
            self.scene.write_data_to_sim()
            # simulate
            self.sim.step(render=False)
            self.recorder_manager.record_post_physics_decimation_step()
            # render between steps only if the GUI or an RTX sensor needs it
            if self._sim_step_counter % self.cfg.sim.render_interval == 0 and is_rendering:
                self.sim.render()
            # update buffers at sim dt
            self.scene.update(dt=self.physics_dt)

        # post-step:
        self.episode_length_buf += 1
        self.common_step_counter += 1
        # -- check terminations
        self.reset_buf = self.termination_manager.compute()
        self.reset_terminated = self.termination_manager.terminated
        self.reset_time_outs = self.termination_manager.time_outs
        # -- reward computation
        self.reward_buf = self.reward_manager.compute(dt=self.step_dt)

        self._update_tip_port_metrics()

        if len(self.recorder_manager.active_terms) > 0:
            # update observations for recording if needed
            self.obs_buf = self.observation_manager.compute()
            self.recorder_manager.record_post_step()

        # -- reset envs that terminated/timed-out and log the episode information
        reset_env_ids = self.reset_buf.nonzero(as_tuple=False).squeeze(-1)
        if len(reset_env_ids) > 0:
            # trigger recorder terms for pre-reset calls
            self.recorder_manager.record_pre_reset(reset_env_ids)

            self._reset_idx(reset_env_ids)

            # if sensors are added to the scene, make sure we render to reflect changes in reset
            if self.sim.has_rtx_sensors() and self.cfg.num_rerenders_on_reset > 0:
                for _ in range(self.cfg.num_rerenders_on_reset):
                    self.sim.render()

            # trigger recorder terms for post-reset calls
            self.recorder_manager.record_post_reset(reset_env_ids)

        # -- update command
        self.command_manager.compute(dt=self.step_dt)
        # -- step interval events
        if "interval" in self.event_manager.available_modes:
            self.event_manager.apply(mode="interval", dt=self.step_dt)
        # -- compute observations
        self.obs_buf = self.observation_manager.compute(update_history=True)

        # return observations, rewards, resets and extras
        return self.obs_buf, self.reward_buf, self.reset_terminated, self.reset_time_outs, self.extras

    def _reset_idx(self, env_ids: Sequence[int]):
        super()._reset_idx(env_ids)
        self._log_tip_port_metrics(env_ids)
