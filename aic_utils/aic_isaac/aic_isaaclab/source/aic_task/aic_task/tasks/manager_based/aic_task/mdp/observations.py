# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Observation functions for the AIC task (e.g. contact sensing)."""

from __future__ import annotations

import re
from typing import TYPE_CHECKING

import torch
from isaaclab.sensors import ContactSensor

from isaaclab.managers import SceneEntityCfg

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv


def contact_net_forces(
    env: ManagerBasedRLEnv,
    sensor_cfg: SceneEntityCfg,
) -> torch.Tensor:
    """Net contact forces (world frame) from the contact sensor, flattened for policy obs.

    Uses the current timestep net forces (no history). Body selection is via sensor_cfg.body_ids
    if set by the manager, or sensor_cfg.body_names matched against the sensor's body_names.

    Returns:
        Tensor of shape (num_envs, num_bodies * 3) in world frame (x,y,z per body).
    """
    contact_sensor = env.scene.sensors[sensor_cfg.name]
    if not isinstance(contact_sensor, ContactSensor):
        raise TypeError(f"Sensor '{sensor_cfg.name}' is not a ContactSensor.")
    net = contact_sensor.data.net_forces_w  # (N, B, 3)
    if net is None:
        return torch.zeros(env.num_envs, 3, device=env.device)
    body_ids = sensor_cfg.body_ids
    selected_net = net
    if body_ids is None or body_ids == slice(None):
        body_names = getattr(sensor_cfg, "body_names", None)
        if body_names is not None:
            names = [body_names] if isinstance(body_names, str) else list(body_names)
            pattern = re.compile(names[0] if len(names) == 1 else "|".join(names))
            matched_body_ids = [
                i for i, b in enumerate(contact_sensor.body_names) if pattern.search(b)
            ]
            if matched_body_ids:
                selected_net = net[:, matched_body_ids, :]
    else:
        selected_net = net[:, body_ids, :]
    return selected_net.reshape(env.num_envs, -1)


def base_policy_action(
    env: ManagerBasedRLEnv,
    action_name: str,
) -> torch.Tensor:
    """Return cached ACT base action from the named action term.

    Falls back to zeros when the selected action term does not expose
    ``base_actions``.
    """
    term = env.action_manager.get_term(action_name)
    base_actions = getattr(term, "base_actions", None)
    if base_actions is None:
        return torch.zeros(env.num_envs, term.action_dim, device=env.device)
    return base_actions
