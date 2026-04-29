# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""Cheat-insertion ResiP runner script.

Runs the AIC-Task environment with the cheat-insertion base policy embedded
directly inside the MDP action term (no external server required).  The
cheat base policy drives the robot through the ground-truth three-phase
trajectory (approach → spiral descent → settle) while the ResiP framework
allows an optional residual PPO policy to be fused on top.

Two modes
---------
* **Cheat mode** (default, ``--task AIC-Task-Cheat-ResiP-v0``):
    The base policy is the geometry-driven cheat insertion. No LeRobot
    server is needed.  Set ``RESIP_RESIDUAL_WEIGHT=1.0`` to enable residual
    PPO training on top.

* **LeRobot mode** (``--task AIC-Task-ResiP-v0`` / ``--lerobot``):
    The base policy queries the ZMQ LeRobot server at
    ``RESIP_POLICY_SERVER_HOST:RESIP_POLICY_SERVER_PORT``.

Usage
-----
    # Cheat base policy (no server)
    python scripts/cheat_insertion_resip.py --task AIC-Task-Cheat-ResiP-v0

    # LeRobot base policy (server must be running first)
    python scripts/cheat_insertion_resip.py --task AIC-Task-ResiP-v0
    # or shorthand:
    python scripts/cheat_insertion_resip.py --lerobot

Environment variables
---------------------
Motion parameters (only apply to cheat mode):

    CHEAT_APPROACH_HEIGHT       Z offset above port (default 0.05 m)
    CHEAT_PORT_SURFACE_OFFSET   Port surface offset above depth link (default 0.0458 m)
    CHEAT_APPROACH_STEPS        Approach interpolation steps (default 200)
    CHEAT_APPROACH_HOLD_STEPS   Hold steps before descent (default 50)
    CHEAT_INSERTION_DEPTH       Depth below port surface (default 0.005 m)
    CHEAT_DESCENT_STEP_SIZE     Z decrement per step (default 0.0005 m)
    CHEAT_SPIRAL_GROWTH_RATE    Spiral radius growth (default 1.5e-5 m/step)
    CHEAT_SPIRAL_MAX_RADIUS     Maximum spiral radius (default 0.004 m)
    CHEAT_SPIRAL_OMEGA          Spiral angular velocity (default 0.2 rad/step)

LeRobot server (only apply to LeRobot mode):

    RESIP_POLICY_SERVER_HOST    Host (default 127.0.0.1)
    RESIP_POLICY_SERVER_PORT    Port (default 5555)
    RESIP_POLICY_SERVER_TIMEOUT_MS  Timeout (default 5000 ms)

Both modes:

    RESIP_RESIDUAL_WEIGHT       PPO residual weight, 0 = base only (default 0.0)
"""

"""Launch Isaac Sim Simulator first."""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(
    description="Cheat-insertion ResiP runner (cheat base policy or LeRobot)."
)
parser.add_argument(
    "--num_envs", type=int, default=1, help="Number of environments to simulate."
)
parser.add_argument(
    "--task",
    type=str,
    default="AIC-Task-Cheat-ResiP-v0",
    help="Gym task ID. Use 'AIC-Task-Cheat-ResiP-v0' for cheat base policy or "
         "'AIC-Task-ResiP-v0' for LeRobot ZMQ server.",
)
parser.add_argument(
    "--lerobot",
    action="store_true",
    default=False,
    help="Shorthand: override --task to 'AIC-Task-ResiP-v0' (LeRobot ZMQ mode).",
)
parser.add_argument(
    "--disable_fabric",
    action="store_true",
    default=False,
    help="Disable fabric and use USD I/O operations.",
)
parser.add_argument(
    "--disable_randomization",
    action="store_true",
    default=False,
    help="Disable board/parts randomization events.",
)

AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

# --lerobot shorthand
if args_cli.lerobot:
    args_cli.task = "AIC-Task-ResiP-v0"

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import torch
import gymnasium as gym

import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils import parse_env_cfg

import aic_task.tasks  # noqa: F401


def main():
    # -- Parse env config -------------------------------------------------------
    env_cfg = parse_env_cfg(
        args_cli.task,
        device=args_cli.device,
        num_envs=args_cli.num_envs,
        use_fabric=not args_cli.disable_fabric,
    )

    # Disable randomization for deterministic cheat testing
    if args_cli.disable_randomization:
        env_cfg.events.randomize_board_and_parts = None
        env_cfg.events.randomize_light = None

    env = gym.make(args_cli.task, cfg=env_cfg).unwrapped
    num_envs = env.num_envs
    device = env.device

    print(f"\n[cheat_insertion_resip] Task:     {args_cli.task}")
    print(f"[cheat_insertion_resip] Num envs: {num_envs}, device: {device}")
    print(f"[cheat_insertion_resip] Action space: {env.action_space}")

    # Keyboard reset callback
    should_reset = False

    def reset_callback():
        nonlocal should_reset
        should_reset = True
        print("[cheat_insertion_resip] Reset triggered by keyboard.")

    from isaaclab.devices import Se3Keyboard, Se3KeyboardCfg
    teleop_interface = Se3Keyboard(Se3KeyboardCfg(pos_sensitivity=0.0, rot_sensitivity=0.0))
    teleop_interface.add_callback("R", reset_callback)
    teleop_interface.add_callback("RESET", reset_callback)

    print("\n[cheat_insertion_resip] Running — press 'R' to reset, close window to exit.\n")

    # Action dim: how many joints
    action_dim = env.action_space.shape[-1]

    while simulation_app.is_running():
        # -- Reset ----------------------------------------------------------------
        with torch.inference_mode():
            obs, _ = env.reset()
        teleop_interface.reset()
        should_reset = False

        step = 0
        while simulation_app.is_running() and not should_reset:
            teleop_interface.advance()

            # The base policy (cheat or LeRobot) is embedded in the action term.
            # PPO residual = zeros (no trained policy attached yet).
            zero_actions = torch.zeros(num_envs, action_dim, device=device)

            with torch.inference_mode():
                obs, reward, terminated, truncated, info = env.step(zero_actions)

            step += 1
            if step % 100 == 0:
                # Report insertion phase if available
                arm_term = getattr(env.action_manager, "_terms", {}).get("arm_action", None)
                if arm_term is not None and hasattr(arm_term, "_phase"):
                    phases = arm_term._phase.tolist()
                    z_offsets = arm_term._z_offset.tolist()
                    print(
                        f"  step {step:5d}  phases={phases}  z_offsets={[f'{z:.4f}' for z in z_offsets]}"
                    )
                else:
                    print(f"  step {step:5d}")

            if terminated.any() or truncated.any():
                print(f"[cheat_insertion_resip] Episode done at step {step}. Resetting...")
                break

    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
