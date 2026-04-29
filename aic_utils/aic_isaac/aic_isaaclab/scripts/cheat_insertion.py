# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""Cheat-code insertion script for the AIC Task environment.

This script reads the ground-truth poses of the SC port (socket) and the NIC
card (plug/module) from the scene, then drives the UR5e end-effector through a
simple two-phase linear motion to insert the plug into the port:

    Phase 1 – Approach:  Linearly interpolate the EE from its current pose
                         to a waypoint directly above the port (Z offset).
    Phase 2 – Insert:    Descend straight down into the port until the desired
                         insertion depth is reached.

Usage:
    python scripts/cheat_insertion.py --task AIC-Task-v0
    --port_surface_offset 0.0458

Command-line parameters:
    --approach_height           Z offset above the port surface (default 0.05 m)
    --port_surface_offset       Offset from port link to surface (default 0.0458 m)
    --insertion_depth           Depth below port surface (default 0.005 m)
    --approach_steps            Steps for approach phase (default 200)
    --descent_step_size         Z decrement per step (default 0.0005 m)
    --settle_seconds            Hold time after insertion (default 3.0 s)

The script uses the Differential IK action space already configured in the
AICTaskEnvCfg (absolute-pose mode).  No ROS, no learned policy — just
ground-truth poses and linear interpolation.
"""

"""Launch Isaac Sim Simulator first."""

import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(
    description="Cheat-code insertion: ground-truth linear motion to insert plug into port."
)
parser.add_argument(
    "--num_envs", type=int, default=1, help="Number of environments to simulate."
)
parser.add_argument(
    "--task", type=str, default="AIC-Task-v0", help="Name of the task."
)
parser.add_argument(
    "--disable_fabric",
    action="store_true",
    default=False,
    help="Disable fabric and use USD I/O operations.",
)
parser.add_argument(
    "--approach_height",
    type=float,
    default=0.05,
    help="Z offset above the port for the approach waypoint (metres).",
)
parser.add_argument(
    "--port_surface_offset",
    type=float,
    default=0.0458,
    help="Offset from port depth link to port surface along +Z (metres).",
)
parser.add_argument(
    "--insertion_depth",
    type=float,
    default=0.005,
    help="How far below the port surface to push (metres).",
)
parser.add_argument(
    "--approach_steps",
    type=int,
    default=200,
    help="Number of env steps for the approach phase.",
)
parser.add_argument(
    "--descent_step_size",
    type=float,
    default=0.0005,
    help="Z decrement per step during the insertion descent (metres).",
)
parser.add_argument(
    "--settle_seconds",
    type=float,
    default=3.0,
    help="Seconds to hold after full insertion for stabilization.",
)

AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import torch
import gymnasium as gym

import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils import parse_env_cfg
import isaaclab.utils.math as math_utils

import aic_task.tasks  # noqa: F401


# ---------------------------------------------------------------------------
# Helper: quaternion spherical linear interpolation (torch, (w,x,y,z) format)
# ---------------------------------------------------------------------------

def quat_slerp(q0: torch.Tensor, q1: torch.Tensor, t: float) -> torch.Tensor:
    """Spherical linear interpolation between two unit quaternions.

    Both quaternions are expected in (w, x, y, z) order, shape (..., 4).
    """
    dot = (q0 * q1).sum(dim=-1, keepdim=True)
    # Ensure shortest path
    q1 = torch.where(dot < 0, -q1, q1)
    dot = dot.abs().clamp(max=1.0)

    # Fall back to linear interpolation for very close quaternions
    theta = torch.acos(dot)
    sin_theta = torch.sin(theta).clamp(min=1e-8)

    w0 = torch.sin((1.0 - t) * theta) / sin_theta
    w1 = torch.sin(t * theta) / sin_theta

    # When quaternions are nearly identical, use linear interpolation
    close_mask = (dot > 0.9995)
    w0 = torch.where(close_mask, torch.tensor(1.0 - t, device=q0.device), w0)
    w1 = torch.where(close_mask, torch.tensor(t, device=q0.device), w1)

    return w0 * q0 + w1 * q1


# ---------------------------------------------------------------------------
# Helper: build the IK action tensor (absolute pose command)
# ---------------------------------------------------------------------------

def make_ik_action(
    pos: torch.Tensor, quat_wxyz: torch.Tensor, num_envs: int, device: torch.device
) -> torch.Tensor:
    """Create an absolute-pose IK action tensor.

    The DifferentialIKAction expects [x, y, z, qw, qx, qy, qz] in the
    robot-base frame (7-dim per env).
    """
    # IK action: (pos_x, pos_y, pos_z, quat_w, quat_x, quat_y, quat_z)
    action = torch.zeros(num_envs, 7, device=device)
    action[:, 0:3] = pos
    action[:, 3] = quat_wxyz[..., 0]  # w
    action[:, 4] = quat_wxyz[..., 1]  # x
    action[:, 5] = quat_wxyz[..., 2]  # y
    action[:, 6] = quat_wxyz[..., 3]  # z
    return action


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    # -- Create the environment ------------------------------------------------
    env_cfg = parse_env_cfg(
        args_cli.task,
        device=args_cli.device,
        num_envs=args_cli.num_envs,
        use_fabric=not args_cli.disable_fabric,
    )

    # Make sure we're using absolute IK (not relative)
    if hasattr(env_cfg, "set_teleop_ik_profile"):
        env_cfg.set_teleop_ik_profile(use_absolute_profile=True)

    # Disable randomization events so the board doesn't move
    env_cfg.events.randomize_board_and_parts = None
    env_cfg.events.randomize_light = None

    env = gym.make(args_cli.task, cfg=env_cfg).unwrapped
    num_envs = env.num_envs
    device = env.device

    print(f"[cheat_insertion] Environment created: {args_cli.task}")
    print(f"[cheat_insertion] Num envs: {num_envs}, device: {device}")
    print(f"[cheat_insertion] Action space: {env.action_space}")

    should_reset = False
    def reset_callback():
        nonlocal should_reset
        should_reset = True
        print("[cheat_insertion] Reset triggered by keyboard ('R' pressed).")

    from isaaclab.devices import Se3Keyboard, Se3KeyboardCfg
    teleop_interface = Se3Keyboard(
        Se3KeyboardCfg(pos_sensitivity=0.0, rot_sensitivity=0.0)
    )
    teleop_interface.add_callback("R", reset_callback)
    teleop_interface.add_callback("RESET", reset_callback)

    print("\n[cheat_insertion] Simulation started — press 'R' to reset the setup, close the window to exit.")

    while simulation_app.is_running():
        # -- Reset -----------------------------------------------------------------
        with torch.inference_mode():
            env.reset()
        teleop_interface.reset()
        should_reset = False

        # -- Read ground-truth poses -----------------------------------------------
        robot = env.scene["robot"]
        nic_card = env.scene["nic_card"]

        # Robot root (base) pose in world frame
        root_pos_w = robot.data.root_pos_w  # (N, 3)
        root_quat_w = robot.data.root_quat_w  # (N, 4) wxyz

        # nic_card port pose in world frame
        import isaaclab.sim as sim_utils
        
        stage = sim_utils.get_current_stage()
        port_pos_w_list = []
        port_quat_w_list = []
        for i in range(num_envs):
            prim_path = f"/World/envs/env_{i}/nic_card/sfp_port_0_link"
            prim = stage.GetPrimAtPath(prim_path)
            pos, quat = sim_utils.resolve_prim_pose(prim)
            port_pos_w_list.append(pos)
            port_quat_w_list.append(quat)
            
        port_pos_w = torch.tensor(port_pos_w_list, dtype=torch.float32, device=device)
        port_quat_w = torch.tensor(port_quat_w_list, dtype=torch.float32, device=device)

        # wrist_3_link current pose in world frame (for IK action target)
        wrist_body_ids, _ = robot.find_bodies("wrist_3_link")
        wrist_body_id = wrist_body_ids[0]
        wrist_pos_w = robot.data.body_pos_w[:, wrist_body_id]  # (N, 3)
        wrist_quat_w = robot.data.body_quat_w[:, wrist_body_id]  # (N, 4) wxyz
        
        # sfp_tip_link current pose in world frame (what we actually want to insert)
        tip_body_ids, _ = robot.find_bodies("sfp_tip_link")
        tip_body_id = tip_body_ids[0]
        tip_pos_w = robot.data.body_pos_w[:, tip_body_id]  # (N, 3)
        tip_quat_w = robot.data.body_quat_w[:, tip_body_id]  # (N, 4) wxyz

        # Convert everything to robot-base frame for the IK controller
        wrist_pos_b, wrist_quat_b = math_utils.subtract_frame_transforms(
            root_pos_w, root_quat_w, wrist_pos_w, wrist_quat_w
        )
        tip_pos_b, tip_quat_b = math_utils.subtract_frame_transforms(
            root_pos_w, root_quat_w, tip_pos_w, tip_quat_w
        )
        port_pos_b, port_quat_b = math_utils.subtract_frame_transforms(
            root_pos_w, root_quat_w, port_pos_w, port_quat_w
        )

        # Calculate relative pose: wrist in tip frame
        # T_tip_to_wrist = T_base_to_tip^-1 * T_base_to_wrist
        wrist_in_tip_pos, wrist_in_tip_quat = math_utils.subtract_frame_transforms(
            tip_pos_b, tip_quat_b, wrist_pos_b, wrist_quat_b
        )

        print(f"\n[cheat_insertion] Tip pose (robot frame):  pos={tip_pos_b[0].tolist()}")
        print(f"[cheat_insertion] Port pose (robot frame): pos={port_pos_b[0].tolist()}")
        print(f"[cheat_insertion] Port quat (robot frame): quat={port_quat_b[0].tolist()}")

        # -- Phase 1: Approach – move above the port --------------------------------
        # Target: XY of the port, Z = port_z + approach_height + port_surface_offset
        approach_tip_pos_b = port_pos_b.clone()
        approach_tip_pos_b[:, 2] += args_cli.port_surface_offset  # at surface of the port
        approach_tip_pos_b[:, 2] += args_cli.approach_height  # additional height for approach waypoint

        # Align the tip orientation with the port orientation, but invert Z
        # Rotate 180 degrees around local X axis: quat_x180 = [0, 1, 0, 0] (w, x, y, z)
        # (If the SFP module ends up upside-down, change this to [0, 0, 1, 0] to rotate around Y instead)
        flip_quat = torch.tensor([[0.0, 1.0, 0.0, 0.0]], device=device).repeat(num_envs, 1)
        target_tip_quat_b = math_utils.quat_mul(port_quat_b, flip_quat)

        print(f"\n[cheat_insertion] === Phase 1: Approach ({args_cli.approach_steps} steps) ===")
        print(f"[cheat_insertion] Target approach tip pos: {approach_tip_pos_b[0].tolist()}")

        for step in range(args_cli.approach_steps):
            if not simulation_app.is_running() or should_reset:
                break
            
            teleop_interface.advance()

            with torch.inference_mode():
                frac = (step + 1) / args_cli.approach_steps

                # Linear position interpolation for tip
                interp_tip_pos = (1.0 - frac) * tip_pos_b + frac * approach_tip_pos_b
                # Spherical quaternion interpolation for tip
                interp_tip_quat = quat_slerp(tip_quat_b, target_tip_quat_b, frac)

                # Convert interpolated tip pose back to required wrist pose
                interp_wrist_pos, interp_wrist_quat = math_utils.combine_frame_transforms(
                    interp_tip_pos, interp_tip_quat, wrist_in_tip_pos, wrist_in_tip_quat
                )

                action = make_ik_action(interp_wrist_pos, interp_wrist_quat, num_envs, device)
                env.step(action)

            if step % 50 == 0:
                curr_tip_pos_w = robot.data.body_pos_w[:, tip_body_id]
                curr_tip_pos_b, _ = math_utils.subtract_frame_transforms(
                    robot.data.root_pos_w, robot.data.root_quat_w, curr_tip_pos_w, robot.data.body_quat_w[:, tip_body_id]
                )
                print(f"  step {step:4d}/{args_cli.approach_steps}  frac={frac:.3f}  "
                      f"tip_pos_b={curr_tip_pos_b[0].tolist()}")

        if should_reset:
            continue

        # Small stabilization pause at the approach waypoint
        print("[cheat_insertion] Stabilizing at approach waypoint...")
        
        # Target wrist pose for the approach waypoint
        approach_wrist_pos_b, approach_wrist_quat_b = math_utils.combine_frame_transforms(
            approach_tip_pos_b, target_tip_quat_b, wrist_in_tip_pos, wrist_in_tip_quat
        )

        for _ in range(50):
            if not simulation_app.is_running() or should_reset:
                break
            teleop_interface.advance()
            with torch.inference_mode():
                action = make_ik_action(approach_wrist_pos_b, approach_wrist_quat_b, num_envs, device)
                env.step(action)

        if should_reset:
            continue

        # -- Phase 2: Descend / Insert (with Spiral Search Wiggle) ------------------
        print(f"\n[cheat_insertion] === Phase 2: Descent & Insertion (Spiral Search) ===")
        print(f"[cheat_insertion] Descending from z_offset={args_cli.approach_height+args_cli.port_surface_offset:.4f} "
              f"to z_offset={-args_cli.insertion_depth:.4f}")

        z_offset = args_cli.approach_height + args_cli.port_surface_offset
        insert_tip_pos_b = approach_tip_pos_b.clone()
        step = 0
        import math

        # Wiggle parameters
        spiral_growth_rate = 0.000015  # Radius growth per step (m/step)
        spiral_max_radius = 0.004      # Maximum search radius (4 mm)
        spiral_omega = 0.2             # Angular velocity (rad/step)

        while z_offset > -args_cli.insertion_depth:
            if not simulation_app.is_running() or should_reset:
                break

            teleop_interface.advance()

            # Measure current tip position
            curr_tip_pos_w = robot.data.body_pos_w[:, tip_body_id]
            curr_tip_pos_b, _ = math_utils.subtract_frame_transforms(
                robot.data.root_pos_w, robot.data.root_quat_w, curr_tip_pos_w, robot.data.body_quat_w[:, tip_body_id]
            )
            
            # Check if stuck (Z error > max_z_error)
            target_z = port_pos_b[:, 2] + z_offset
            current_z = curr_tip_pos_b[:, 2]
            
            # Only descend if we are not stuck! (Simulates compliant downward force)
            max_z_error = 0.005
            if (current_z - target_z).item() < max_z_error:
                z_offset -= args_cli.descent_step_size
            
            # XY Spiral Wiggle
            current_radius = min(spiral_max_radius, spiral_growth_rate * step)
            current_angle = spiral_omega * step
            
            x_wiggle = current_radius * math.cos(current_angle)
            y_wiggle = current_radius * math.sin(current_angle)

            insert_tip_pos_b[:, 0] = approach_tip_pos_b[:, 0] + x_wiggle
            insert_tip_pos_b[:, 1] = approach_tip_pos_b[:, 1] + y_wiggle
            insert_tip_pos_b[:, 2] = port_pos_b[:, 2] + z_offset
            
            insert_wrist_pos_b, insert_wrist_quat_b = math_utils.combine_frame_transforms(
                insert_tip_pos_b, target_tip_quat_b, wrist_in_tip_pos, wrist_in_tip_quat
            )

            with torch.inference_mode():
                action = make_ik_action(insert_wrist_pos_b, insert_wrist_quat_b, num_envs, device)
                env.step(action)

            step += 1
            if step % 50 == 0:
                print(f"  step {step:4d}  z_offset={z_offset:.5f}  tip_z={current_z[0].item():.5f}  "
                      f"tip_pos_b={curr_tip_pos_b[0].tolist()}")

        if should_reset:
            continue

        print(f"[cheat_insertion] Insertion complete (z_offset={z_offset:.5f})")

        # -- Phase 3: Settle ---------------------------------------------------------
        settle_steps = int(args_cli.settle_seconds / (env_cfg.sim.dt * env_cfg.decimation))
        print(f"\n[cheat_insertion] === Phase 3: Settling ({settle_steps} steps / "
              f"{args_cli.settle_seconds}s) ===")

        for s in range(settle_steps):
            if not simulation_app.is_running() or should_reset:
                break
            teleop_interface.advance()
            with torch.inference_mode():
                action = make_ik_action(insert_wrist_pos_b, insert_wrist_quat_b, num_envs, device)
                env.step(action)

        if should_reset:
            continue

        # -- Report final state ------------------------------------------------------
        final_tip_pos_w = robot.data.body_pos_w[:, tip_body_id]
        final_port_pos_w = port_pos_w.clone()
        final_distance = torch.norm(final_tip_pos_w - final_port_pos_w, dim=-1)

        print(f"\n[cheat_insertion] === Done ===")
        print(f"  Final Tip pos (world):   {final_tip_pos_w[0].tolist()}")
        print(f"  Final Port pos (world): {final_port_pos_w[0].tolist()}")
        print(f"  Final Tip-Port distance: {final_distance[0].item():.5f} m")

        # Keep the simulation running for visual inspection
        print("\n[cheat_insertion] Simulation running — press 'R' to reset or close the window to exit.")
        while simulation_app.is_running() and not should_reset:
            teleop_interface.advance()
            with torch.inference_mode():
                action = make_ik_action(insert_wrist_pos_b, insert_wrist_quat_b, num_envs, device)
                env.step(action)

    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
