"""LeRobot policy backends for ResiP ZMQ server.

Supports ACT, Diffusion, and auto-detection of policy type from checkpoint config.
Each backend wraps a LeRobot policy and converts ResiP observations to LeRobot batch format.

Usage:
    export LEROBOT_CHECKPOINT=/path/to/checkpoint  (parent of pretrained_model/)
    export RESIP_POLICY_BACKEND=resip_lerobot_backends:ACTBackend
    python resip_zmq_server.py
"""

from __future__ import annotations

import json
import logging
import os
from pathlib import Path
from typing import Any, MutableMapping

import numpy as np
import torch

from lerobot.policies.factory import get_policy_class
from lerobot.configs.policies import PreTrainedConfig, PolicyFeature
from lerobot.configs.types import FeatureType

LOGGER = logging.getLogger("resip_lerobot_backends")


class LeRobotBackendBase:
    """Base class for LeRobot-based policy backends.

    Loads the policy and normalizer stats from the checkpoint directory.
    The directory structure is expected to be:
        <checkpoint_path>/
            pretrained_model/
                config.json
                model.safetensors
                policy_preprocessor_step_3_normalizer_processor.safetensors
                policy_postprocessor_step_0_unnormalizer_processor.safetensors
    """

    def __init__(self, checkpoint_path: str | None = None):
        self.checkpoint_path = checkpoint_path or os.getenv("LEROBOT_CHECKPOINT")
        if not self.checkpoint_path:
            raise ValueError(
                "LEROBOT_CHECKPOINT environment variable or checkpoint_path argument required"
            )

        self.checkpoint_path = Path(self.checkpoint_path)
        if not self.checkpoint_path.exists():
            raise FileNotFoundError(f"Checkpoint not found: {self.checkpoint_path}")

        # Resolve pretrained_model directory
        self._pretrained_dir = self.checkpoint_path / "pretrained_model"
        if not self._pretrained_dir.exists():
            # Maybe the user pointed directly at the pretrained_model dir
            if (self.checkpoint_path / "config.json").exists():
                self._pretrained_dir = self.checkpoint_path
            else:
                raise FileNotFoundError(
                    f"Cannot find pretrained_model/ in {self.checkpoint_path}"
                )

        config_path = self._pretrained_dir / "config.json"
        with open(config_path) as f:
            self.config = json.load(f)

        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.policy = self._load_policy()
        self.policy.eval()
        self.policy.to(self.device)

        # Load normalizer stats (matching CableACT.py approach)
        self._load_normalizer_stats()

        LOGGER.info(
            "Loaded policy from %s (type=%s, device=%s)",
            self.checkpoint_path,
            self.config.get("type", "unknown"),
            self.device,
        )

    def _load_policy(self):
        """Load policy model with weights from the pretrained_model directory."""
        cfg_dict = dict(self.config)
        policy_type = cfg_dict.pop("type")
        if not policy_type:
            raise ValueError(f"Policy type not found in config")

        if "input_features" in cfg_dict and isinstance(cfg_dict["input_features"], dict):
            for v in cfg_dict["input_features"].values():
                if "type" in v:
                    v["type"] = FeatureType(v["type"])
                if "shape" in v:
                    v["shape"] = tuple(v["shape"])
            cfg_dict["input_features"] = {
                k: PolicyFeature(**v) for k, v in cfg_dict["input_features"].items()
            }
        if "output_features" in cfg_dict and isinstance(cfg_dict["output_features"], dict):
            for v in cfg_dict["output_features"].values():
                if "type" in v:
                    v["type"] = FeatureType(v["type"])
                if "shape" in v:
                    v["shape"] = tuple(v["shape"])
            cfg_dict["output_features"] = {
                k: PolicyFeature(**v) for k, v in cfg_dict["output_features"].items()
            }

        config_cls = self._get_config_class(policy_type)
        cfg = config_cls(**cfg_dict)

        policy_cls = get_policy_class(policy_type)
        policy = policy_cls(cfg)

        # Load model weights from the CORRECT path (pretrained_model/)
        model_weights_path = self._pretrained_dir / "model.safetensors"
        if model_weights_path.exists():
            from safetensors.torch import load_file
            state_dict = load_file(str(model_weights_path))
            policy.load_state_dict(state_dict, strict=False)
            LOGGER.info("Loaded model weights from %s", model_weights_path)
        else:
            raise FileNotFoundError(
                f"Model weights not found at {model_weights_path}. "
                f"The ACT policy will have random weights without this file!"
            )

        return policy

    def _load_normalizer_stats(self):
        """Load normalizer stats for observation normalization and action denormalization.

        This matches the approach used in CableACT.py — manual normalization instead
        of relying on LeRobot's preprocessor pipeline (which isn't loaded during
        manual policy construction).
        """
        from safetensors.torch import load_file

        stats_path = self._pretrained_dir / "policy_preprocessor_step_3_normalizer_processor.safetensors"
        if not stats_path.exists():
            LOGGER.warning("Normalizer stats not found at %s — skipping normalization", stats_path)
            self._has_normalizer = False
            return

        stats = load_file(str(stats_path))
        self._has_normalizer = True

        def get_stat(key, shape):
            return stats[key].to(self.device).view(*shape)

        # Image normalization stats
        self.img_stats = {}
        for cam_name in ["left_camera", "center_camera", "right_camera"]:
            key_prefix = f"observation.images.{cam_name}"
            if f"{key_prefix}.mean" in stats:
                self.img_stats[cam_name] = {
                    "mean": get_stat(f"{key_prefix}.mean", (1, 3, 1, 1)),
                    "std": get_stat(f"{key_prefix}.std", (1, 3, 1, 1)),
                }

        # State normalization stats
        self.state_mean = get_stat("observation.state.mean", (1, -1))
        state_std = get_stat("observation.state.std", (1, -1))
        self.state_min = get_stat("observation.state.min", (1, -1))
        self.state_max = get_stat("observation.state.max", (1, -1))
        # Clamp std to avoid division by zero (matching CableACT.py)
        self.state_std = torch.where(
            state_std.abs() < 1e-6, torch.ones_like(state_std), state_std
        )

        # Action denormalization stats
        action_stats_path = self._pretrained_dir / "policy_postprocessor_step_0_unnormalizer_processor.safetensors"
        if action_stats_path.exists():
            action_stats = load_file(str(action_stats_path))
            self.action_mean = action_stats["action.mean"].to(self.device).view(1, -1)
            action_std = action_stats["action.std"].to(self.device).view(1, -1)
            self.action_std = torch.where(
                action_std.abs() < 1e-6, torch.ones_like(action_std), action_std
            )
            self.action_min = action_stats["action.min"].to(self.device).view(1, -1)
            self.action_max = action_stats["action.max"].to(self.device).view(1, -1)
            self._has_action_stats = True
            LOGGER.info("Action stats: mean=%s, std=%s", self.action_mean, self.action_std)
        else:
            LOGGER.warning("Action denormalization stats not found — actions returned as-is")
            self._has_action_stats = False

        LOGGER.info("State stats: mean=%s, std=%s", self.state_mean, self.state_std)
        LOGGER.info("Normalizer stats loaded successfully")

    @staticmethod
    def _get_config_class(policy_type: str):
        """Get config class for a given policy type."""
        if policy_type == "act":
            from lerobot.policies.act.configuration_act import ACTConfig
            return ACTConfig
        elif policy_type == "diffusion":
            from lerobot.policies.diffusion.configuration_diffusion import DiffusionConfig
            return DiffusionConfig
        else:
            raise ValueError(f"Unsupported policy type: {policy_type}")

    def _observations_to_batch(self, request: dict[str, Any]) -> dict[str, torch.Tensor]:
        """Convert ResiP observations to normalized LeRobot batch format.

        Applies the same normalization as CableACT.py:
        - Images: (tensor - mean) / std
        - State: clip to [min, max], then (tensor - mean) / std
        """
        batch = {}
        obs = request["observation"]

        # Normalize state
        if "observation.state" in self.config.get("input_features", {}):
            state = np.asarray(obs["state"], dtype=np.float32)
            state_tensor = torch.from_numpy(state).to(self.device)
            if state_tensor.ndim == 1:
                state_tensor = state_tensor.unsqueeze(0)

            if self._has_normalizer:
                # Clip to training range, then normalize (matching CableACT.py)
                state_tensor = torch.minimum(
                    torch.maximum(state_tensor, self.state_min), self.state_max
                )
                state_tensor = (state_tensor - self.state_mean) / self.state_std

            batch["observation.state"] = state_tensor

        # Normalize images
        for key_name, img_key in [
            ("observation.images.center_camera", "center_camera"),
            ("observation.images.left_camera", "left_camera"),
            ("observation.images.right_camera", "right_camera"),
        ]:
            if key_name in self.config.get("input_features", {}):
                img = np.asarray(obs["images"][img_key], dtype=np.float32)
                img_tensor = torch.from_numpy(img).to(self.device)

                if self._has_normalizer and img_key in self.img_stats:
                    img_tensor = (img_tensor - self.img_stats[img_key]["mean"]) / self.img_stats[img_key]["std"]

                batch[key_name] = img_tensor

        return batch

    def _denormalize_actions(self, actions: torch.Tensor) -> torch.Tensor:
        """Denormalize model output to absolute joint positions.

        Matches CableACT.py: raw_action = normalized_action * std + mean, then clip.
        """
        if not self._has_action_stats:
            return actions

        denorm = actions * self.action_std + self.action_mean
        denorm = torch.minimum(torch.maximum(denorm, self.action_min), self.action_max)
        return denorm

    def __call__(
        self, request: dict[str, Any], server_state: MutableMapping[int, Any]
    ) -> np.ndarray:
        """Run inference and return action (single step from chunk queue)."""
        batch = self._observations_to_batch(request)

        with torch.inference_mode():
            # select_action() handles chunk buffering internally:
            # - Runs model only when _action_queue is empty
            # - Returns one action per call from the internal queue
            action_out = self.policy.select_action(batch)

        # Denormalize from model's normalized output to absolute joint positions
        action_out = self._denormalize_actions(action_out)

        actions_np = action_out.detach().cpu().numpy().astype(np.float32)

        env_ids = np.asarray(request["env_ids"], dtype=np.int32)

        if actions_np.ndim == 1:
            actions_np = actions_np.reshape(1, -1)

        if actions_np.ndim == 2:
            if actions_np.shape[0] == len(env_ids):
                return actions_np

            if actions_np.shape[0] == 1:
                return np.repeat(actions_np, len(env_ids), axis=0)

            raise ValueError(f"Unexpected action shape: {actions_np.shape}")

        if actions_np.ndim == 3:
            if actions_np.shape[0] == 1:
                return np.repeat(actions_np, len(env_ids), axis=0)
            if actions_np.shape[0] == len(env_ids):
                return actions_np

            raise ValueError(f"Unexpected action shape: {actions_np.shape}")

        raise ValueError(f"Unexpected action ndim: {actions_np.ndim}")


class LeRobotACTBackend(LeRobotBackendBase):
    """LeRobot ACT policy backend."""

    pass


class LeRobotDiffusionBackend(LeRobotBackendBase):
    """LeRobot Diffusion policy backend."""

    pass


class LeRobotAutoBackend(LeRobotBackendBase):
    """Auto-detect policy type and use appropriate backend."""

    pass


ACTBackend = LeRobotACTBackend
DiffusionBackend = LeRobotDiffusionBackend
AutoBackend = LeRobotAutoBackend
