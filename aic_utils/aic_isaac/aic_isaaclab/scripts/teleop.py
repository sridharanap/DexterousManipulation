# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Teleoperation script for Isaac Lab environments (with aic_task support)."""

"""Launch Isaac Sim Simulator first."""

import argparse
from collections.abc import Callable

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(
    description="Teleoperation for Isaac Lab environments."
)
parser.add_argument(
    "--num_envs", type=int, default=1, help="Number of environments to simulate."
)
parser.add_argument(
    "--teleop_device",
    type=str,
    default="keyboard",
    help="Teleop device. Built-ins: keyboard, spacemouse, gamepad.",
)
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument(
    "--sensitivity", type=float, default=1.0, help="Sensitivity factor."
)
parser.add_argument(
    "--disable_fabric",
    action="store_true",
    default=False,
    help="Disable fabric and use USD I/O operations.",
)
parser.add_argument(
    "--enable_pinocchio",
    action="store_true",
    default=False,
    help="Enable Pinocchio.",
)
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher_args = vars(args_cli)

if args_cli.enable_pinocchio:
    import pinocchio  # noqa: F401
if (
    "handtracking" in args_cli.teleop_device.lower()
    or "vive" in args_cli.teleop_device.lower()
):
    app_launcher_args["xr"] = True
    args_cli.xr = True

app_launcher = AppLauncher(app_launcher_args)
simulation_app = app_launcher.app

"""Rest everything follows."""

import logging

import gymnasium as gym
import numpy as np
import torch
import isaaclab.utils.math as math_utils

from isaaclab.devices import (
    Se3Gamepad,
    Se3GamepadCfg,
    Se3Keyboard,
    Se3KeyboardCfg,
    Se3SpaceMouse,
    Se3SpaceMouseCfg,
)
from isaaclab.devices.openxr import remove_camera_configs
from isaaclab.devices.teleop_device_factory import create_teleop_device
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm

import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.manager_based.manipulation.lift import mdp
from isaaclab_tasks.utils import parse_env_cfg

import aic_task.tasks  # noqa: F401

if args_cli.enable_pinocchio:
    import isaaclab_tasks.manager_based.locomanipulation.pick_place  # noqa: F401
    import isaaclab_tasks.manager_based.manipulation.pick_place  # noqa: F401

logger = logging.getLogger(__name__)


def _get_end_effector_pose_in_robot_frame(
    env, body_name: str = "wrist_3_link"
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]] | None:
    """Read end-effector pose in robot-base frame for env-0."""
    try:
        robot = env.scene["robot"]
        body_idx = robot.find_bodies(body_name)[0][0]

        ee_pos_w = robot.data.body_pos_w[0, body_idx].unsqueeze(0)
        ee_quat_w = robot.data.body_quat_w[0, body_idx].unsqueeze(0)
        root_pos_w = robot.data.root_pos_w[0].unsqueeze(0)
        root_quat_w = robot.data.root_quat_w[0].unsqueeze(0)

        ee_pos_b, ee_quat_b = math_utils.subtract_frame_transforms(
            root_pos_w, root_quat_w, ee_pos_w, ee_quat_w
        )
        pos_values = ee_pos_b[0].detach().cpu().tolist()
        quat_values = ee_quat_b[0].detach().cpu().tolist()
        return (
            (float(pos_values[0]), float(pos_values[1]), float(pos_values[2])),
            (
                float(quat_values[0]),
                float(quat_values[1]),
                float(quat_values[2]),
                float(quat_values[3]),
            ),
        )
    except Exception as error:
        logger.warning(f"Failed to read end-effector pose for '{body_name}': {error}")
        return None


def _set_teleop_robot_pose_reference(
    teleop_interface,
    center_pos: tuple[float, float, float],
    center_quat: tuple[float, float, float, float],
) -> bool:
    """Set teleop robot workspace center/orientation and clutch references when supported."""
    updated = False

    cfg_obj = getattr(teleop_interface, "cfg", None)
    if cfg_obj is not None and hasattr(cfg_obj, "robot_workspace_center"):
        cfg_obj.robot_workspace_center = center_pos
        if hasattr(cfg_obj, "robot_workspace_orientation"):
            cfg_obj.robot_workspace_orientation = center_quat
        updated = True

    private_cfg_obj = getattr(teleop_interface, "_cfg", None)
    if private_cfg_obj is not None and hasattr(
        private_cfg_obj, "robot_workspace_center"
    ):
        private_cfg_obj.robot_workspace_center = center_pos
        if hasattr(private_cfg_obj, "robot_workspace_orientation"):
            private_cfg_obj.robot_workspace_orientation = center_quat
        updated = True

    if hasattr(teleop_interface, "_robot_workspace_center"):
        teleop_interface._robot_workspace_center = np.array(center_pos, dtype=float)
        updated = True

    if hasattr(teleop_interface, "_robot_workspace_orientation"):
        teleop_interface._robot_workspace_orientation = np.array(
            center_quat, dtype=float
        )
        updated = True

    if updated:
        if hasattr(teleop_interface, "_clutch_reference_robot_pos"):
            teleop_interface._clutch_reference_robot_pos = np.array(
                center_pos, dtype=float
            )
        if hasattr(teleop_interface, "_clutch_reference_robot_quat"):
            teleop_interface._clutch_reference_robot_quat = np.array(
                center_quat, dtype=float
            )
        if hasattr(teleop_interface, "_clutch_reference_pose"):
            teleop_interface._clutch_reference_pose = None
        if hasattr(teleop_interface, "_clutch_reference_ctrl_quat"):
            teleop_interface._clutch_reference_ctrl_quat = None
        logger.info(
            "Teleop robot reference initialized from EE pose in robot frame: "
            f"pos={center_pos}, quat={center_quat}"
        )
    return updated


def main() -> None:
    env_cfg = parse_env_cfg(
        args_cli.task,
        device=args_cli.device,
        num_envs=args_cli.num_envs,
        use_fabric=not args_cli.disable_fabric,
    )
    env_cfg.env_name = args_cli.task
    if not isinstance(env_cfg, ManagerBasedRLEnvCfg):
        raise ValueError(
            "Teleoperation is only supported for ManagerBasedRLEnv environments. "
            f"Received environment config type: {type(env_cfg).__name__}"
        )
    # env_cfg.terminations.time_out = None  # disabled: causes simulation view crash with some robots
    if "Lift" in args_cli.task:
        env_cfg.commands.object_pose.resampling_time_range = (1.0e9, 1.0e9)
        env_cfg.terminations.object_reached_goal = DoneTerm(
            func=mdp.object_reached_goal
        )

    # Let task/env config use own IK profile policy when it provides a hook.
    use_abs_ik_profile = bool(args_cli.xr or "vive" in args_cli.teleop_device.lower())
    if hasattr(env_cfg, "set_teleop_ik_profile") and callable(
        env_cfg.set_teleop_ik_profile
    ):
        env_cfg.set_teleop_ik_profile(use_abs_ik_profile)

    if args_cli.xr:
        if not args_cli.enable_cameras:
            env_cfg = remove_camera_configs(env_cfg)
        env_cfg.sim.render.antialiasing_mode = "DLSS"

    try:
        env = gym.make(args_cli.task, cfg=env_cfg).unwrapped
        if "Reach" in args_cli.task:
            logger.warning(
                f"The environment '{args_cli.task}' does not support gripper control. The device command will be"
                " ignored."
            )
    except Exception as e:
        logger.error(f"Failed to create environment: {e}")
        simulation_app.close()
        return

    should_reset = False
    teleoperation_active = True

    def reset_recording_instance() -> None:
        nonlocal should_reset
        should_reset = True
        print("Reset triggered - Environment will reset on next step")

    def start_teleoperation() -> None:
        nonlocal teleoperation_active
        teleoperation_active = True
        print("Teleoperation activated")

    def stop_teleoperation() -> None:
        nonlocal teleoperation_active
        teleoperation_active = False
        print("Teleoperation deactivated")

    teleoperation_callbacks: dict[str, Callable[[], None]] = {
        "R": reset_recording_instance,
        "START": start_teleoperation,
        "STOP": stop_teleoperation,
        "RESET": reset_recording_instance,
    }

    if args_cli.xr:
        teleoperation_active = False
    else:
        teleoperation_active = True

    teleop_interface = None
    try:
        if (
            hasattr(env_cfg, "teleop_devices")
            and args_cli.teleop_device in env_cfg.teleop_devices.devices
        ):
            teleop_interface = create_teleop_device(
                args_cli.teleop_device,
                env_cfg.teleop_devices.devices,
                teleoperation_callbacks,
            )
        else:
            logger.warning(
                f"No teleop device '{args_cli.teleop_device}' found in environment config. Creating default."
            )
            sensitivity = args_cli.sensitivity
            if args_cli.teleop_device.lower() == "keyboard":
                teleop_interface = Se3Keyboard(
                    Se3KeyboardCfg(
                        pos_sensitivity=0.025 * sensitivity,
                        rot_sensitivity=0.025 * sensitivity,
                    )
                )
            elif args_cli.teleop_device.lower() == "spacemouse":
                teleop_interface = Se3SpaceMouse(
                    Se3SpaceMouseCfg(
                        pos_sensitivity=0.025 * sensitivity,
                        rot_sensitivity=0.025 * sensitivity,
                    )
                )
            elif args_cli.teleop_device.lower() == "gamepad":
                teleop_interface = Se3Gamepad(
                    Se3GamepadCfg(
                        pos_sensitivity=0.05 * sensitivity,
                        rot_sensitivity=0.05 * sensitivity,
                    )
                )
            else:
                logger.error(f"Unsupported teleop device: {args_cli.teleop_device}")
                env.close()
                simulation_app.close()
                return

            for key, callback in teleoperation_callbacks.items():
                try:
                    teleop_interface.add_callback(key, callback)
                except (ValueError, TypeError) as e:
                    logger.warning(f"Failed to add callback for key {key}: {e}")
    except Exception as e:
        logger.error(f"Failed to create teleop device: {e}")
        env.close()
        simulation_app.close()
        return

    if teleop_interface is None:
        logger.error("Failed to create teleop interface")
        env.close()
        simulation_app.close()
        return

    print(f"Using teleop device: {teleop_interface}")

    env.reset()
    teleop_interface.reset()

    ee_pose_b = _get_end_effector_pose_in_robot_frame(env, body_name="wrist_3_link")
    if ee_pose_b is not None:
        ee_pos_b, ee_quat_b = ee_pose_b
        reference_applied = _set_teleop_robot_pose_reference(
            teleop_interface, ee_pos_b, ee_quat_b
        )
        if reference_applied:
            print(
                "Teleop robot reference set from end-effector pose in robot frame: "
                f"pos={ee_pos_b}, quat={ee_quat_b}"
            )
        else:
            logger.info(
                "Teleop interface does not expose robot workspace reference fields; startup reference update skipped."
            )

    print("Teleoperation started. Press 'R' to reset the environment.")

    step_count = 0
    while simulation_app.is_running():
        try:
            with torch.inference_mode():
                action = teleop_interface.advance()

                if teleoperation_active:
                    if (
                        args_cli.teleop_device.lower() == "vive"
                        and hasattr(teleop_interface, "_clutch_engaged")
                        and not teleop_interface._clutch_engaged
                    ):
                        actions = action.repeat(env.num_envs, 1)
                    else:
                        actions = action.repeat(env.num_envs, 1)
                    env.step(actions)
                    # #########Debug prints for sensors
                    # step_count += 1
                    # if step_count % 120 == 0:
                    #     joint_pos = env.scene["robot"].data.joint_pos[0]
                    #     joint_names = env.scene["robot"].joint_names
                    #     print(f"\n[step {step_count}] Joint positions:")
                    #     for name, pos in zip(joint_names, joint_pos):
                    #         print(f"  {name}: {pos.item():.5f}")
                    # ###################################################################
                else:
                    env.sim.render()

                if should_reset:
                    env.reset()
                    teleop_interface.reset()

                    ee_pose_b = _get_end_effector_pose_in_robot_frame(
                        env, body_name="wrist_3_link"
                    )
                    if ee_pose_b is not None:
                        ee_pos_b, ee_quat_b = ee_pose_b
                        _set_teleop_robot_pose_reference(
                            teleop_interface, ee_pos_b, ee_quat_b
                        )

                    should_reset = False
                    print("Environment reset complete")
        except Exception as e:
            logger.error(f"Error during simulation step: {e}")
            break

    env.close()
    print("Environment closed")


if __name__ == "__main__":
    main()
    simulation_app.close()
