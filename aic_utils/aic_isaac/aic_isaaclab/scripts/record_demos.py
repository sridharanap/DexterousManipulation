# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Script to record demonstrations via human teleoperation.

Recorded demonstrations are stored as episodes in an HDF5 file.

required arguments:
    --task                    Name of the task.

optional arguments:
    -h, --help                Show this help message and exit
    --teleop_device           Device for interacting with environment. (default: keyboard)
    --dataset_file            File path to export recorded demos. (default: ./datasets/dataset.hdf5)
    --step_hz                 Environment stepping rate in Hz. (default: 30)
    --num_demos               Number of demonstrations to record. 0 = infinite. (default: 0)
    --num_success_steps       Consecutive success steps to conclude a demo. (default: 10)
"""

"""Launch Isaac Sim Simulator first."""

import argparse
import contextlib

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(
    description="Record demonstrations for Isaac Lab environments."
)
parser.add_argument("--task", type=str, required=True, help="Name of the task.")
parser.add_argument(
    "--teleop_device",
    type=str,
    default="keyboard",
    help=(
        "Teleop device. Set here (legacy) or via the environment config. If using the environment config, pass "
        "the device key/name defined under 'teleop_devices'. Built-ins: keyboard, spacemouse, gamepad, vive."
    ),
)
parser.add_argument(
    "--dataset_file",
    type=str,
    default="./datasets/dataset.hdf5",
    help="File path to export recorded demos.",
)
parser.add_argument(
    "--step_hz", type=int, default=30, help="Environment stepping rate in Hz."
)
parser.add_argument(
    "--num_demos",
    type=int,
    default=0,
    help="Number of demonstrations to record. Set to 0 for infinite.",
)
parser.add_argument(
    "--num_success_steps",
    type=int,
    default=10,
    help="Consecutive steps with task success to conclude a demo as successful.",
)
parser.add_argument(
    "--disable_fabric",
    action="store_true",
    default=False,
    help="Disable fabric and use USD I/O operations.",
)

AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

if (
    "handtracking" in args_cli.teleop_device.lower()
    or "vive" in args_cli.teleop_device.lower()
):
    args_cli.xr = True

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import logging
import os
import time
from collections.abc import Callable

import gymnasium as gym
import torch
import omni.ui as ui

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
from isaaclab.envs import DirectRLEnvCfg, ManagerBasedRLEnvCfg
from isaaclab.envs.mdp.recorders.recorders_cfg import ActionStateRecorderManagerCfg
from isaaclab.envs.ui import EmptyWindow
from isaaclab.managers import DatasetExportMode

try:
    from isaaclab.devices import Se3ViveController, Se3ViveControllerCfg
except ImportError:
    from aic_task.vive_device import Se3ViveController, Se3ViveControllerCfg

import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils.parse_cfg import parse_env_cfg

import aic_task.tasks  # noqa: F401

logger = logging.getLogger(__name__)


def _match_action_dim(action: torch.Tensor, env: gym.Env) -> torch.Tensor:
    """Align teleop command vector size to the environment action dimension."""
    expected_dim = int(env.action_manager.total_action_dim)
    received_dim = int(action.shape[0])

    if received_dim == expected_dim:
        return action

    if received_dim > expected_dim:
        logger.warning(
            "Teleop action dim mismatch (received=%s, expected=%s). Truncating %s dims.",
            received_dim,
            expected_dim,
            received_dim - expected_dim,
        )
        return action[:expected_dim]

    logger.warning(
        "Teleop action dim mismatch (received=%s, expected=%s). Padding %s dims with zeros.",
        received_dim,
        expected_dim,
        expected_dim - received_dim,
    )
    padding = torch.zeros(
        expected_dim - received_dim, dtype=action.dtype, device=action.device
    )
    return torch.cat((action, padding), dim=0)


class RateLimiter:
    """Convenience class for enforcing rates in loops."""

    def __init__(self, hz: int):
        self.hz = hz
        self.last_time = time.time()
        self.sleep_duration = 1.0 / hz
        self.render_period = min(0.033, self.sleep_duration)

    def sleep(self, env: gym.Env):
        next_wakeup_time = self.last_time + self.sleep_duration
        while time.time() < next_wakeup_time:
            time.sleep(self.render_period)
            env.sim.render()

        self.last_time = self.last_time + self.sleep_duration
        if self.last_time < time.time():
            while self.last_time < time.time():
                self.last_time += self.sleep_duration


def setup_output_directories() -> tuple[str, str]:
    output_dir = os.path.dirname(args_cli.dataset_file)
    output_file_name = os.path.splitext(os.path.basename(args_cli.dataset_file))[0]

    if output_dir and not os.path.exists(output_dir):
        os.makedirs(output_dir)
        print(f"Created output directory: {output_dir}")

    return output_dir, output_file_name


def create_environment_config(
    output_dir: str, output_file_name: str
) -> tuple[ManagerBasedRLEnvCfg | DirectRLEnvCfg, object | None]:
    try:
        env_cfg = parse_env_cfg(
            args_cli.task,
            device=args_cli.device,
            num_envs=1,
            use_fabric=not args_cli.disable_fabric,
        )
        env_cfg.env_name = args_cli.task.split(":")[-1]
    except Exception as e:
        logger.error(f"Failed to parse environment configuration: {e}")
        raise

    # Extract success termination (used to mark demos, not to end episodes)
    success_term = None
    if hasattr(env_cfg.terminations, "success"):
        success_term = env_cfg.terminations.success
        env_cfg.terminations.success = None
    else:
        logger.warning(
            "No success termination term found. Cannot mark demos as successful."
        )

    # Let task/env config own IK profile policy when available.
    # XR/Vive: absolute pose IK profile. Non-XR: relative pose IK profile.
    use_abs_ik_profile = bool(args_cli.xr or "vive" in args_cli.teleop_device.lower())
    if hasattr(env_cfg, "set_teleop_ik_profile") and callable(env_cfg.set_teleop_ik_profile):
        env_cfg.set_teleop_ik_profile(use_abs_ik_profile)

    if args_cli.xr:
        if not args_cli.enable_cameras:
            env_cfg = remove_camera_configs(env_cfg)
        env_cfg.sim.render.antialiasing_mode = "DLSS"

    env_cfg.terminations.time_out = None
    env_cfg.observations.policy.concatenate_terms = False

    # Configure recorder
    env_cfg.recorders = ActionStateRecorderManagerCfg()
    env_cfg.recorders.dataset_export_dir_path = output_dir
    env_cfg.recorders.dataset_filename = output_file_name
    env_cfg.recorders.dataset_export_mode = DatasetExportMode.EXPORT_SUCCEEDED_ONLY

    return env_cfg, success_term


def create_environment(env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg) -> gym.Env:
    try:
        return gym.make(args_cli.task, cfg=env_cfg).unwrapped
    except Exception as e:
        logger.error(f"Failed to create environment: {e}")
        raise


def setup_teleop_device(
    env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg,
    callbacks: dict[str, Callable],
) -> object:
    teleop_interface = None
    try:
        if (
            hasattr(env_cfg, "teleop_devices")
            and args_cli.teleop_device in env_cfg.teleop_devices.devices
        ):
            teleop_interface = create_teleop_device(
                args_cli.teleop_device, env_cfg.teleop_devices.devices, callbacks
            )
        else:
            logger.warning(
                f"No teleop device '{args_cli.teleop_device}' in env config. Creating default."
            )
            if args_cli.teleop_device.lower() == "keyboard":
                teleop_interface = Se3Keyboard(
                    Se3KeyboardCfg(pos_sensitivity=0.2, rot_sensitivity=0.5)
                )
            elif args_cli.teleop_device.lower() == "spacemouse":
                teleop_interface = Se3SpaceMouse(
                    Se3SpaceMouseCfg(pos_sensitivity=0.2, rot_sensitivity=0.5)
                )
            elif args_cli.teleop_device.lower() == "gamepad":
                teleop_interface = Se3Gamepad(
                    Se3GamepadCfg(pos_sensitivity=0.1, rot_sensitivity=0.1)
                )
            elif args_cli.teleop_device.lower() == "vive":
                teleop_interface = Se3ViveController(
                    Se3ViveControllerCfg(
                        hand="right",
                        pos_sensitivity=0.2,
                        rot_sensitivity=0.5,
                        clutch_threshold=0.5,
                        sim_device=args_cli.device,
                    )
                )
            else:
                logger.error(f"Unsupported teleop device: {args_cli.teleop_device}")
                logger.error(
                    "Supported devices: keyboard, spacemouse, gamepad, handtracking, vive"
                )
                return None

            for key, cb in callbacks.items():
                try:
                    teleop_interface.add_callback(key, cb)
                except (ValueError, TypeError):
                    pass
    except Exception as e:
        logger.error(f"Failed to create teleop device: {e}")
        return None

    if teleop_interface is None:
        logger.error("Failed to create teleop interface")
        return None

    return teleop_interface


def setup_ui(label_text: str, env: gym.Env) -> ui.Label | None:
    if args_cli.xr:
        return None

    window = EmptyWindow(env, "Instruction")
    with window.ui_window_elements["main_vstack"]:
        demo_label = ui.Label(label_text)
    return demo_label


def process_success_condition(
    env: gym.Env, success_term: object | None, success_step_count: int
) -> tuple[int, bool]:
    if success_term is None:
        return success_step_count, False

    if bool(success_term.func(env, **success_term.params)[0]):
        success_step_count += 1
        if success_step_count >= args_cli.num_success_steps:
            env.recorder_manager.record_pre_reset([0], force_export_or_skip=False)
            env.recorder_manager.set_success_to_episodes(
                [0], torch.tensor([[True]], dtype=torch.bool, device=env.device)
            )
            env.recorder_manager.export_episodes([0])
            print("Success condition met! Episode recorded.")
            return success_step_count, True
    else:
        success_step_count = 0

    return success_step_count, False


def handle_reset(env: gym.Env, success_step_count: int, demo_label: ui.Label | None, label_text: str) -> int:
    print("Resetting environment...")
    env.sim.reset()
    env.recorder_manager.reset()
    env.reset()
    success_step_count = 0
    if demo_label is not None:
        demo_label.text = label_text
    return success_step_count


def run_simulation_loop(
    env: gym.Env,
    env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg,
    success_term: object | None,
    rate_limiter: RateLimiter | None,
) -> int:
    current_recorded_demo_count = 0
    success_step_count = 0
    should_reset = False
    running = not args_cli.xr

    def reset_recording():
        nonlocal should_reset
        should_reset = True
        print("Recording reset requested")

    def start_recording():
        nonlocal running
        running = True
        print("Recording started")

    def stop_recording():
        nonlocal running
        running = False
        print("Recording paused")

    callbacks: dict[str, Callable] = {
        "R": reset_recording,
        "START": start_recording,
        "STOP": stop_recording,
        "RESET": reset_recording,
    }

    teleop_interface = setup_teleop_device(env_cfg, callbacks)
    if teleop_interface is None:
        return 0

    teleop_interface.add_callback("R", reset_recording)

    # Reset before starting
    env.sim.reset()
    env.reset()
    teleop_interface.reset()

    print(f"Using teleop device: {teleop_interface}")
    print("Recording demonstrations. Press 'R' to reset/discard current episode.")
    print("Recorded 0 successful demonstrations so far.")

    label_text = f"Recorded {current_recorded_demo_count} successful demonstrations."
    demo_label = setup_ui(label_text, env)

    with contextlib.suppress(KeyboardInterrupt) and torch.inference_mode():
        while simulation_app.is_running():
            action = teleop_interface.advance()
            action = _match_action_dim(action, env)
            actions = action.repeat(env.num_envs, 1)

            if running:
                env.step(actions)
            else:
                env.sim.render()

            success_step_count, success_reset_needed = process_success_condition(
                env, success_term, success_step_count
            )
            if success_reset_needed:
                should_reset = True

            if (
                env.recorder_manager.exported_successful_episode_count
                > current_recorded_demo_count
            ):
                current_recorded_demo_count = (
                    env.recorder_manager.exported_successful_episode_count
                )
                label_text = (
                    f"Recorded {current_recorded_demo_count} successful demonstrations."
                )
                print(label_text)
                if demo_label is not None:
                    demo_label.text = label_text

            # Check if target reached
            if (
                args_cli.num_demos > 0
                and current_recorded_demo_count >= args_cli.num_demos
            ):
                print(
                    f"All {current_recorded_demo_count} demonstrations recorded. Exiting."
                )
                target_time = time.time() + 0.8
                while time.time() < target_time:
                    if rate_limiter:
                        rate_limiter.sleep(env)
                    else:
                        env.sim.render()
                break

            if should_reset:
                success_step_count = handle_reset(
                    env, success_step_count, demo_label, label_text
                )
                should_reset = False

            if env.sim.is_stopped():
                break

            if rate_limiter:
                rate_limiter.sleep(env)

    return current_recorded_demo_count


def main() -> None:
    """Collect demonstrations from the environment using teleop interfaces."""

    if args_cli.xr:
        rate_limiter = None
        from isaaclab.ui.xr_widgets import TeleopVisualizationManager, XRVisualization

        XRVisualization.assign_manager(TeleopVisualizationManager)
    else:
        rate_limiter = RateLimiter(args_cli.step_hz)

    output_dir, output_file_name = setup_output_directories()
    env_cfg, success_term = create_environment_config(output_dir, output_file_name)
    env = create_environment(env_cfg)

    current_recorded_demo_count = run_simulation_loop(
        env, env_cfg, success_term, rate_limiter
    )

    env.close()
    print(
        f"Recording session completed with {current_recorded_demo_count} successful demonstrations"
    )
    print(f"Demonstrations saved to: {args_cli.dataset_file}")


if __name__ == "__main__":
    main()
    simulation_app.close()
