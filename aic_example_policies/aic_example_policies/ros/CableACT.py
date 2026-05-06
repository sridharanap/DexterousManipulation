from __future__ import annotations

from pathlib import Path
from typing import Dict
from rclpy.node import Node

from aic_model.policy import (
    GetObservationCallback,
    MoveRobotCallback,
    Policy,
    SendFeedbackCallback,
)
from aic_model_interfaces.msg import Observation
from aic_task_interfaces.msg import Task

from aic_control_interfaces.msg import (
    JointMotionUpdate,
    TrajectoryGenerationMode,
)


class CableACT(Policy):
    def __init__(self, parent_node: Node):
        super().__init__(parent_node)
        import json
        import os

        os.environ.setdefault("HF_HUB_OFFLINE", "1")
        os.environ.setdefault("HF_DATASETS_OFFLINE", "1")
        os.environ.setdefault("TRANSFORMERS_OFFLINE", "1")
        os.environ.setdefault("HF_HUB_DISABLE_TELEMETRY", "1")

        import cv2
        import draccus
        import numpy as np
        import torch
        from lerobot.policies.act.configuration_act import ACTConfig
        from lerobot.policies.act.modeling_act import ACTPolicy
        from safetensors.torch import load_file

        self._cv2 = cv2
        self._np = np
        self._torch = torch

        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

        # -------------------------------------------------------------------------
        # 1. Configuration & Weights Loading (local checkpoints)
        # -------------------------------------------------------------------------
        default_policy_path = Path(
            "/ws_aic/pretrained_model"
        )
        policy_path = Path(os.environ.get("AIC_ACT_POLICY_PATH", str(default_policy_path)))

        self.get_logger().info(f"Loading local ACT checkpoints from {policy_path}")

        if not policy_path.exists():
            raise FileNotFoundError(
                f"Local ACT checkpoint directory not found: {policy_path}"
            )

        with open(policy_path / "config.json", "r") as f:
            config_dict = json.load(f)
            if "type" in config_dict:
                del config_dict["type"]
            if config_dict.get("pretrained_backbone_weights"):
                config_dict["pretrained_backbone_weights"] = None

        config = draccus.decode(ACTConfig, config_dict)

        self.policy = ACTPolicy(config)
        model_weights_path = policy_path / "model.safetensors"
        self.policy.load_state_dict(load_file(model_weights_path))
        self.policy.eval()
        self.policy.to(self.device)

        self.get_logger().info(f"ACT Policy loaded on {self.device} from {policy_path}")

        # -------------------------------------------------------------------------
        # 2. Normalization Stats Loading
        # -------------------------------------------------------------------------
        stats_path = (
            policy_path
            / "policy_preprocessor_step_3_normalizer_processor.safetensors"
        )
        stats = load_file(stats_path)

        def get_stat(key, shape):
            return stats[key].to(self.device).view(*shape)

        self.img_stats = {
            "left": {
                "mean": get_stat("observation.images.left_camera.mean", (1, 3, 1, 1)),
                "std": get_stat("observation.images.left_camera.std", (1, 3, 1, 1)),
            },
            "center": {
                "mean": get_stat("observation.images.center_camera.mean", (1, 3, 1, 1)),
                "std": get_stat("observation.images.center_camera.std", (1, 3, 1, 1)),
            },
            "right": {
                "mean": get_stat("observation.images.right_camera.mean", (1, 3, 1, 1)),
                "std": get_stat("observation.images.right_camera.std", (1, 3, 1, 1)),
            },
        }
        print(f"Image stats: {self.img_stats}")

        self.state_mean = get_stat("observation.state.mean", (1, -1))
        state_std = get_stat("observation.state.std", (1, -1))
        self.state_min = get_stat("observation.state.min", (1, -1))
        self.state_max = get_stat("observation.state.max", (1, -1))
        self.state_std = torch.where(
            state_std.abs() < 1e-6, torch.ones_like(state_std), state_std
        )
        print(f"Robot state mean: {self.state_mean}")
        print(f"Robot state std: {self.state_std}")
        print(f"Robot state min: {self.state_min}")
        print(f"Robot state max: {self.state_max}")

        self.action_mean = get_stat("action.mean", (1, -1))
        self.action_std = get_stat("action.std", (1, -1))
        self.action_min = get_stat("action.min", (1, -1))
        self.action_max = get_stat("action.max", (1, -1))
        print(f"Action mean: {self.action_mean}")
        print(f"Action std: {self.action_std}")
        print(f"Action min: {self.action_min}")
        print(f"Action max: {self.action_max}")

        self.image_scaling = 0.25  # Must match AICRobotAICControllerConfig

        self.get_logger().info("Normalization statistics loaded successfully.")

    def _img_to_tensor(
        self,
        raw_img,
        scale: float,
        mean,
        std,
    ):
        """Converts ROS Image -> Resized -> Permuted -> Normalized Tensor."""
        np = self._np
        cv2 = self._cv2
        torch = self._torch

        img_np = np.frombuffer(raw_img.data, dtype=np.uint8).reshape(
            raw_img.height, raw_img.width, 3
        )

        if scale != 1.0:
            img_np = cv2.resize(
                img_np, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA
            )

        tensor = (
            torch.from_numpy(img_np)
            .permute(2, 0, 1)
            .float()
            .div(255.0)
            .unsqueeze(0)
            .to(self.device)
        )

        return (tensor - mean) / std

    def prepare_observations(self, obs_msg: Observation) -> Dict[str, torch.Tensor]:
        np = self._np
        torch = self._torch

        obs = {
            "observation.images.left_camera": self._img_to_tensor(
                obs_msg.left_image,
                self.image_scaling,
                self.img_stats["left"]["mean"],
                self.img_stats["left"]["std"],
            ),
            "observation.images.center_camera": self._img_to_tensor(
                obs_msg.center_image,
                self.image_scaling,
                self.img_stats["center"]["mean"],
                self.img_stats["center"]["std"],
            ),
            "observation.images.right_camera": self._img_to_tensor(
                obs_msg.right_image,
                self.image_scaling,
                self.img_stats["right"]["mean"],
                self.img_stats["right"]["std"],
            ),
        }

        joint_positions = np.zeros(6, dtype=np.float32)
        if len(obs_msg.joint_states.position) >= 6:
            joint_positions = np.array(obs_msg.joint_states.position[:6], dtype=np.float32)
        elif len(obs_msg.joint_states.position) > 0:
            joint_positions[: len(obs_msg.joint_states.position)] = np.array(
                obs_msg.joint_states.position, dtype=np.float32
            )

        joint_velocities = np.zeros(6, dtype=np.float32)
        if len(obs_msg.joint_states.velocity) >= 6:
            joint_velocities = np.array(obs_msg.joint_states.velocity[:6], dtype=np.float32)
        elif len(obs_msg.joint_states.velocity) > 0:
            joint_velocities[: len(obs_msg.joint_states.velocity)] = np.array(
                obs_msg.joint_states.velocity, dtype=np.float32
            )

        wrist_wrench = obs_msg.wrist_wrench.wrench
        wrench = np.array(
            [
                wrist_wrench.force.x,
                wrist_wrench.force.y,
                wrist_wrench.force.z,
                wrist_wrench.torque.x,
                wrist_wrench.torque.y,
                wrist_wrench.torque.z,
            ],
            dtype=np.float32,
        )

        state_np = np.concatenate([joint_positions, joint_velocities, wrench], axis=0)

        raw_state_tensor = (
            torch.from_numpy(state_np).float().unsqueeze(0).to(self.device)
        )
        raw_state_tensor = torch.minimum(
            torch.maximum(raw_state_tensor, self.state_min), self.state_max
        )
        obs["observation.state"] = (raw_state_tensor - self.state_mean) / self.state_std

        return obs

    def insert_cable(
        self,
        task: Task,
        get_observation: GetObservationCallback,
        move_robot: MoveRobotCallback,
        send_feedback: SendFeedbackCallback,
        **kwargs,
    ):
        self.policy.reset()
        self.get_logger().info(f"CableACT.insert_cable() enter. Task: {task}")

        joint_motion_update = JointMotionUpdate(
            target_stiffness=[200.0, 200.0, 200.0, 50.0, 50.0, 50.0],
            target_damping=[40.0, 40.0, 40.0, 15.0, 15.0, 15.0],
            trajectory_generation_mode=TrajectoryGenerationMode(
                mode=TrajectoryGenerationMode.MODE_POSITION
            ),
        )

        torch = self._torch
        np = self._np

        start_time = self.time_now()

        # Determine time limit (seconds) from the Task message, falling back to 30s
        time_limit = 30.0
        try:
            if hasattr(task, "time_limit") and task.time_limit:
                time_limit = float(task.time_limit)
        except Exception as e:
            self.get_logger().warning(
                f"Invalid task.time_limit value ({getattr(task, 'time_limit', None)}): {e}; using default {time_limit}s"
            )

        self.get_logger().info(f"Using time_limit={time_limit}s for insert_cable()")

        while (self.time_now() - start_time).nanoseconds < time_limit * 1e9:
            loop_start = self.time_now()
            observation_msg = get_observation()

            if observation_msg is None:
                self.get_logger().info("No observation received.")
                continue

            obs_tensors = self.prepare_observations(observation_msg)

            with torch.inference_mode():
                normalized_action = self.policy.select_action(obs_tensors)

            raw_action_tensor = (normalized_action * self.action_std) + self.action_mean
            raw_action_tensor = torch.minimum(
                torch.maximum(raw_action_tensor, self.action_min), self.action_max
            )
            action = raw_action_tensor[0].cpu().numpy()
            if not np.isfinite(action).all():
                self.get_logger().warning(
                    f"Invalid ACT action detected: {action}. Replacing non-finite values with 0.0."
                )
                action = np.nan_to_num(action, nan=0.0, posinf=0.0, neginf=0.0)

            self.get_logger().info(f"Action: {action}")

            joint_motion_update.target_state.positions = action.tolist()
            move_robot(joint_motion_update=joint_motion_update)
            send_feedback("in progress...")

            elapsed = (self.time_now() - loop_start).nanoseconds / 1e9
            self.sleep_for(max(0.0, 0.25 - elapsed))

        self.get_logger().info("CableACT.insert_cable() exiting...")
        return True
