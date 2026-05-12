# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

import math
import os
from dataclasses import MISSING

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.envs.mdp import JointPositionActionCfg
from isaaclab.envs.mdp import DifferentialInverseKinematicsActionCfg
from isaaclab.envs.mdp.actions.actions_cfg import OperationalSpaceControllerActionCfg
from isaaclab.controllers.differential_ik_cfg import DifferentialIKControllerCfg
from isaaclab.controllers.operational_space_cfg import OperationalSpaceControllerCfg
from isaaclab.managers import ActionTermCfg as ActionTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise
from isaaclab.devices.openxr import XrCfg
from isaaclab.sensors import TiledCameraCfg
from isaaclab.devices import DevicesCfg
from isaaclab.devices.keyboard import Se3KeyboardCfg
from isaaclab.devices.spacemouse import Se3SpaceMouseCfg
from isaaclab.devices.gamepad import Se3GamepadCfg
from aic_task.vive_device import Se3ViveControllerCfg

from . import mdp
from .mdp.events import randomize_dome_light, randomize_board_and_parts

# Resolve asset directory relative to this file (portable across machines)
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
AIC_ASSET_DIR = os.path.join(_THIS_DIR, "Intrinsic_assets")
AIC_SCENE_DIR = AIC_ASSET_DIR
AIC_PARTS_DIR = os.path.join(AIC_ASSET_DIR, "assets")

EXTENSION_PATH = os.path.dirname(os.path.abspath(__file__))

##
# Scene definition
##


## TODO: later add the end effector velocites, position etc back to the observation and train base policy with the same.

@configclass
class AICTaskSceneCfg(InteractiveSceneCfg):
    """Scene for aic task: UR5e robot, aic_scene, task_board."""

    # UR5e + gripper (fully defined here using local asset)
    robot: ArticulationCfg = ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim_utils.UsdFileCfg(
            usd_path=os.path.join(AIC_ASSET_DIR, "aic_unified_robot_cable_sdf_wo_rope_cable.usd"),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                # disable_gravity=True,
                max_depenetration_velocity=5.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=True,
                solver_position_iteration_count=16,
                solver_velocity_iteration_count=8,
            ),
            activate_contact_sensors=True,
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(-0.18, -0.122, 0),
            rot=(0.0, 0.0, 0.0, 1.0),
            joint_pos={
                "shoulder_pan_joint": math.radians(60.0),
                "shoulder_lift_joint": math.radians(-90.0),
                "elbow_joint": math.radians(-90.0),
                "wrist_1_joint": math.radians(-90.0),
                "wrist_2_joint": math.radians(90.0),
                "wrist_3_joint": math.radians(180.0),
            },
        ),
        actuators={
            "arm": ImplicitActuatorCfg(
                joint_names_expr=[
                    "shoulder_pan_joint",
                    "shoulder_lift_joint",
                    "elbow_joint",
                    "wrist_1_joint",
                    "wrist_2_joint",
                    "wrist_3_joint",
                ],
                effort_limit_sim=87.0,
                stiffness=2000.0,
                damping=100.0,
            ),
            # "gripper": ImplicitActuatorCfg(
            #     joint_names_expr=[
            #         "gripper_left_finger_joint",
            #         "gripper_right_finger_joint",
            #     ],
            #     effort_limit_sim=20.0,
            #     stiffness=800.0,
            #     damping=40.0,
            # ),
        },
    )

    # cable = ArticulationCfg(
    #     prim_path="{ENV_REGEX_NS}/Robot/cable",
    #     spawn=None,
    #     init_state=ArticulationCfg.InitialStateCfg(),
    #     actuators={},
    #     articulation_props=sim_utils.ArticulationRootPropertiesCfg(
    #         solver_position_iteration_count=64,
    #         solver_velocity_iteration_count=32,
    #     ),
    # )

    # lights
    light = AssetBaseCfg(
        prim_path="/World/light",
        spawn=sim_utils.DomeLightCfg(color=(0.75, 0.75, 0.75), intensity=2500.0),
    )

    # world
    ground = AssetBaseCfg(
        prim_path="/World/ground",
        spawn=sim_utils.GroundPlaneCfg(),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.0, -1.05)),
    )

    aic_scene = AssetBaseCfg(
        prim_path="{ENV_REGEX_NS}/aic_scene",
        spawn=sim_utils.UsdFileCfg(
            usd_path=os.path.join(AIC_SCENE_DIR, "scene", "aic.usd"),
            # usd_path=f"/home/nvidia/Downloads/aic_world.usd",
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=True,
                solver_position_iteration_count=16,
                solver_velocity_iteration_count=8,
            ),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(
            pos=(0.0, 0.0, -1.15),
            rot=(1.0, 0.0, 0.0, 0.0),
        ),
    )

    task_board = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/task_board",
        spawn=sim_utils.UsdFileCfg(
            usd_path=os.path.join(
                AIC_PARTS_DIR, "Task Board Base", "task_board_rigid.usd"
            ),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                kinematic_enabled=True,
            ),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=(0.2837, 0.229, 0.0),
            # rot=(0.70686, -0.01851, 0.70686, 0.01851),
        ),
    )

    sc_port = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/sc_port",
        spawn=sim_utils.UsdFileCfg(
            usd_path=os.path.join(AIC_PARTS_DIR, "SC Port", "sc_port.usd"),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                kinematic_enabled=True,
            ),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=(0.2904, 0.1928, 0.005),
            rot=(0.73136, 0.0, 0.0, -0.682),
        ),
    )

    sc_port_2 = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/sc_port_2",
        spawn=sim_utils.UsdFileCfg(
            usd_path=os.path.join(AIC_PARTS_DIR, "SC Port", "sc_port.usd"),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                kinematic_enabled=True,
            ),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=(0.2913, 0.1507, 0.005),
            rot=(0.73136, 0.0, 0.0, -0.682),
        ),
    )

    nic_card = RigidObjectCfg(
        prim_path="{ENV_REGEX_NS}/nic_card",
        spawn=sim_utils.UsdFileCfg(
            usd_path=os.path.join(AIC_PARTS_DIR, "NIC Card", "nic_card.usd"),
            # scale=(0.009, 0.009, 0.009),
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                kinematic_enabled=True,
            ),
            activate_contact_sensors=True,
        ),
        init_state=RigidObjectCfg.InitialStateCfg(
            pos=(0.25135, 0.25229, 0.0743),
            rot=(0.0, 0.0, -0.7068252, 0.7073883),
        ),
    )

    # nic_card_mount = AssetBaseCfg(
    #     prim_path="{ENV_REGEX_NS}/nic_card_mount",
    #     spawn=sim_utils.UsdFileCfg(
    #         usd_path=os.path.join(AIC_PARTS_DIR, "NIC Card Mount", "nic_card_mount_visual.usd"),
    #         scale=(0.00001, 0.00001, 0.00001),
    #     ),
    #     init_state=AssetBaseCfg.InitialStateCfg(
    #         pos=(1.02, -0.010, 0.080),
    #         rot=(0.7073, 0.7073, 0.7073, -0.7073),
    #     ),
    # )

    def __post_init__(self):
        super().__post_init__()

        self._setup_cameras()

    def _setup_cameras(self) -> None:
        _cam_spawn = sim_utils.PinholeCameraCfg(
            focal_length=22.48,
            focus_distance=0.0,
            horizontal_aperture=20.955,
            vertical_aperture=18.627,
            clipping_range=(0.07, 20.0),
        )

        self.center_camera = TiledCameraCfg(
            prim_path="{ENV_REGEX_NS}/Robot/aic_unified_robot/center_camera_optical/center_camera",
            spawn=_cam_spawn,
            height=224,
            width=224,
            data_types=["rgb"],
            offset=TiledCameraCfg.OffsetCfg(
                pos=(0.0, 0.0, 0.0),
                rot=(1.0, 0.0, 0.0, 0.0),
                convention="ros",
            ),
        )
        self.left_camera = TiledCameraCfg(
            prim_path="{ENV_REGEX_NS}/Robot/aic_unified_robot/left_camera_optical/left_camera",
            spawn=_cam_spawn,
            height=224,
            width=224,
            data_types=["rgb"],
            offset=TiledCameraCfg.OffsetCfg(
                pos=(0.0, 0.0, 0.0),
                rot=(1.0, 0.0, 0.0, 0.0),
                convention="ros",
            ),
        )
        self.right_camera = TiledCameraCfg(
            prim_path="{ENV_REGEX_NS}/Robot/aic_unified_robot/right_camera_optical/right_camera",
            spawn=_cam_spawn,
            height=224,
            width=224,
            data_types=["rgb"],
            offset=TiledCameraCfg.OffsetCfg(
                pos=(0.0, 0.0, 0.0),
                rot=(1.0, 0.0, 0.0, 0.0),
                convention="ros",
            ),
        )


##
# MDP settings
##


@configclass
class CommandsCfg:
    """Command terms for the MDP."""

    ee_pose = mdp.UniformPoseCommandCfg(
        asset_name="robot",
        body_name=MISSING,
        resampling_time_range=(4.0, 4.0),
        debug_vis=True,
        ranges=mdp.UniformPoseCommandCfg.Ranges(
            pos_x=(0.55, 0.75),
            pos_y=(-0.10, 0.02),
            pos_z=(0.01, 0.15),
            roll=(0.0, 0.0),
            pitch=MISSING,  # depends on end-effector axis
            yaw=(-3.14, 3.14),
        ),
    )


@configclass
class ActionsCfg:
    """Action specifications for the MDP."""

    arm_action: ActionTerm = MISSING
    gripper_action: ActionTerm | None = None


@configclass
class EventCfg:
    """Configuration for events."""

    reset_robot_joints = EventTerm(
        func=mdp.reset_joints_by_offset,
        mode="reset",
        params={
            "position_range": (-0.05, 0.05),
            "velocity_range": (0.0, 0.0),
        },
    )

    # randomize_robot_pose = EventTerm(
    #     func=mdp.reset_root_state_uniform,
    #     mode="reset",
    #     params={
    #         "asset_cfg": SceneEntityCfg("robot"),
    #         "pose_range": {
    #             "x": (-0.1, 0.1),   # random offset around init_state
    #             "y": (-0.1, 0.1),
    #             "z": (0.0, 0.0),
    #         },
    #         "velocity_range": {},
    #     },
    # )

    randomize_light = EventTerm(
        func=randomize_dome_light,
        mode="reset",
        params={
            "intensity_range": (1500.0, 3500.0),
            "color_range": ((0.5, 0.5, 0.5), (1.0, 1.0, 1.0)),
        },
    )

    randomize_board_and_parts = EventTerm(
        func=randomize_board_and_parts,
        mode="reset",
        params={
            "board_scene_name": "task_board",
            "board_default_pos": (0.2837, 0.229, 0.0),
            "board_range": {"x": (-0.005, 0.005), "y": (-0.005, 0.005)},
            "parts": [
                {
                    "scene_name": "sc_port",
                    "offset": (0.0067, -0.0362, 0.005),
                    "pose_range": {"x": (-0.005, 0.02)},
                },
                {
                    "scene_name": "sc_port_2",
                    "offset": (0.0076, -0.0783, 0.005),
                    "pose_range": {"x": (-0.005, 0.02)},
                },
                {
                    "scene_name": "nic_card",
                    "offset": (-0.03235, 0.02329, 0.0743),
                    "pose_range": {"y": (0.0, 0.12)},
                    "snap_step": {"y": 0.04},
                },
            ],
        },
    )


@configclass
class TerminationsCfg:
    """Termination terms for the MDP."""

    time_out = DoneTerm(func=mdp.time_out, time_out=True)


@configclass
class ObservationsCfg:
    """Observation specifications for the MDP: robot state, ee pose, pose command."""

    @configclass
    class PolicyCfg(ObsGroup):
        """Observations for policy: joint state, ee pose, pose command."""

        # Robot state (joint space)
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel, noise=Unoise(n_min=-0.01, n_max=0.01)
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel, noise=Unoise(n_min=-0.01, n_max=0.01)
        )
        # End-effector pose in env frame (pos xyz + quat wxyz = 7 dims)
        eef_pose = ObsTerm(
            func=mdp.body_pose_w,
            params={"asset_cfg": SceneEntityCfg("robot", body_names="wrist_3_link")},
            noise=Unoise(n_min=-0.001, n_max=0.001),
        )
        # Command (target ee pose)
        pose_command = ObsTerm(
            func=mdp.generated_commands, params={"command_name": "ee_pose"}
        )
        # Body forces
        body_forces = ObsTerm(
            func=mdp.body_incoming_wrench,
            scale=0.1,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot",
                    body_names=["ati_tool_link"],
                )
            },
        )

        center_rgb = ObsTerm(
            func=mdp.image_features,
            params={
                "sensor_cfg": SceneEntityCfg("center_camera"),
                "data_type": "rgb",
                "model_name": "resnet18",
            },
        )
        left_rgb = ObsTerm(
            func=mdp.image_features,
            params={
                "sensor_cfg": SceneEntityCfg("left_camera"),
                "data_type": "rgb",
                "model_name": "resnet18",
            },
        )
        right_rgb = ObsTerm(
            func=mdp.image_features,
            params={
                "sensor_cfg": SceneEntityCfg("right_camera"),
                "data_type": "rgb",
                "model_name": "resnet18",
            },
        )

        # Last action
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    # observation groups
    policy: PolicyCfg = PolicyCfg()


@configclass
class RewardsCfg:
    """Reward terms for the MDP."""

    # -- Position tracking (coarse): L2 penalty drives the EE toward the target --
    end_effector_position_tracking = RewTerm(
        func=mdp.position_command_error,
        weight=-0.2,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=MISSING),
            "command_name": "ee_pose",
        },
    )
    # -- Position tracking (fine): tanh kernel provides dense signal near target --
    end_effector_position_tracking_fine_grained = RewTerm(
        func=mdp.position_command_error_tanh,
        weight=0.1,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=MISSING),
            "std": 0.1,
            "command_name": "ee_pose",
        },
    )
    # -- Position tracking (exponential): sharp bonus at very close range for insertion --
    end_effector_position_tracking_exp = RewTerm(
        func=mdp.position_command_error_exp,
        weight=0.3,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=MISSING),
            "sigma": 0.05,
            "command_name": "ee_pose",
        },
    )

    # -- Orientation tracking (coarse): angular-distance penalty --
    end_effector_orientation_tracking = RewTerm(
        func=mdp.orientation_command_error,
        weight=-0.1,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=MISSING),
            "command_name": "ee_pose",
        },
    )
    # -- Orientation tracking (fine): tanh kernel for precise alignment --
    end_effector_orientation_tracking_fine_grained = RewTerm(
        func=mdp.orientation_command_error_tanh,
        weight=0.05,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=MISSING),
            "std": 0.25,
            "command_name": "ee_pose",
        },
    )

    # -- Sparse reaching bonus: +1 when EE is within 2 cm of the target --
    reaching_bonus = RewTerm(
        func=mdp.ee_reaching_bonus,
        weight=1.0,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=MISSING),
            "threshold": 0.02,
            "command_name": "ee_pose",
        },
    )

    # -- Smoothness penalties --
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-0.0001)
    joint_vel = RewTerm(
        func=mdp.joint_vel_l2,
        weight=-0.0001,
        params={"asset_cfg": SceneEntityCfg("robot")},
    )
    joint_acc = RewTerm(
        func=mdp.joint_acc_l2,
        weight=-1.0e-7,
        params={"asset_cfg": SceneEntityCfg("robot")},
    )
    joint_torques = RewTerm(
        func=mdp.joint_torques_l2,
        weight=-1.0e-6,
        params={"asset_cfg": SceneEntityCfg("robot")},
    )

    # -- Safety: penalize joints approaching their limits --
    joint_pos_limits = RewTerm(
        func=mdp.joint_pos_limits,
        weight=-0.1,
        params={"asset_cfg": SceneEntityCfg("robot")},
    )


##
# Environment configuration
##


@configclass
class AICTaskEnvCfg(ManagerBasedRLEnvCfg):
    """AIC task env: UR5e robot and custom scene."""

    # Scene settings
    scene: AICTaskSceneCfg = AICTaskSceneCfg(num_envs=1, env_spacing=4.0)
    # Basic settings
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    # MDP settings
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()
    xr: XrCfg = XrCfg(
        anchor_pos=(0.0, 0.0, -0.75),
        anchor_rot=(1.0, 0.0, 0.0, 0.0),
    )

    def __post_init__(self) -> None:
        super().__post_init__()

        # General settings
        self.decimation = 4
        self.sim.render_interval = self.decimation
        self.episode_length_s = 200.0
        self.sim.dt = 1.0 / 120.0
        # self.sim.gravity = (0.0, 0.0, 3)
        self.viewer.eye = (8.0, 0.0, 5.0)

        # Override reward/command body to UR end-effector
        # (guarded: subclasses may use a different reward config without these terms)
        ee_body = ["wrist_3_link"]
        if hasattr(self.rewards, "end_effector_position_tracking"):
            self.rewards.end_effector_position_tracking.params["asset_cfg"].body_names = (
                ee_body
            )
        if hasattr(self.rewards, "end_effector_position_tracking_fine_grained"):
            self.rewards.end_effector_position_tracking_fine_grained.params[
                "asset_cfg"
            ].body_names = ee_body
        if hasattr(self.rewards, "end_effector_position_tracking_exp"):
            self.rewards.end_effector_position_tracking_exp.params[
                "asset_cfg"
            ].body_names = ee_body
        if hasattr(self.rewards, "end_effector_orientation_tracking"):
            self.rewards.end_effector_orientation_tracking.params[
                "asset_cfg"
            ].body_names = ee_body
        if hasattr(self.rewards, "end_effector_orientation_tracking_fine_grained"):
            self.rewards.end_effector_orientation_tracking_fine_grained.params[
                "asset_cfg"
            ].body_names = ee_body
        if hasattr(self.rewards, "reaching_bonus"):
            self.rewards.reaching_bonus.params["asset_cfg"].body_names = ee_body

        # # Arm action: joint position control
        # self.actions.arm_action = JointPositionActionCfg(
        #     asset_name="robot", joint_names=[".*"], scale=0.5, use_default_offset=True
        # )

        # Arm action: differential IK (for teleoperation)
        self.actions.arm_action = DifferentialInverseKinematicsActionCfg(
            asset_name="robot",
            joint_names=[
                "shoulder_pan_joint",
                "shoulder_lift_joint",
                "elbow_joint",
                "wrist_1_joint",
                "wrist_2_joint",
                "wrist_3_joint",
            ],
            body_name="wrist_3_link",
            controller=DifferentialIKControllerCfg(
                command_type="pose",
                use_relative_mode=False,
                ik_method="dls",
                ik_params={"lambda_val": 0.05},
            ),
            scale=1.0,
        )

        # Command generator: end-effector body and pitch (wrist_3_link, EE along x)
        if self.commands is not None:
            self.commands.ee_pose.body_name = "wrist_3_link"
            self.commands.ee_pose.ranges.pitch = (math.pi / 2, math.pi / 2)

        # Teleop device configuration
        self.teleop_devices = DevicesCfg(
            devices={
                "keyboard": Se3KeyboardCfg(
                    pos_sensitivity=0.08,
                    rot_sensitivity=0.05,
                    gripper_term=False,
                    sim_device=self.sim.device,
                ),
                "gamepad": Se3GamepadCfg(
                    gripper_term=False,
                    sim_device=self.sim.device,
                ),
                "spacemouse": Se3SpaceMouseCfg(
                    gripper_term=False,
                    sim_device=self.sim.device,
                ),
                "vive": Se3ViveControllerCfg(
                    gripper_term=False,
                    hand="right",
                    pos_sensitivity=1.0,
                    rot_sensitivity=0.5,
                    clutch_threshold=0.3,
                    sim_device=self.sim.device,
                    xr_cfg=self.xr,
                    robot_workspace_center=(
                        0.15063044428825378,
                        0.2211986482143402,
                        0.419951856136322,
                    ),
                    robot_workspace_orientation=(0.0, 0.0, 1.0, 0.0),
                    # TODO: tune workspace size
                    robot_workspace_size=(1.80, 1.80, 1.80),
                    axis_map=(0, 1, 2),
                    axis_sign=(-1.0, -1.0, 1.0),
                    enable_rotation=True,
                ),
            },
        )

    def set_teleop_ik_profile(self, use_absolute_profile: bool) -> None:
        """Set IK controller profile for teleoperation.

        Args:
            use_absolute_profile: If True, use absolute pose IK profile (XR/Vive).
                If False, use relative pose IK profile (keyboard/spacemouse/gamepad).
        """
        arm_action = getattr(self.actions, "arm_action", None)
        controller = getattr(arm_action, "controller", None)
        if arm_action is None or controller is None:
            return

        controller.command_type = "pose"
        if use_absolute_profile:
            controller.use_relative_mode = False
            controller.ik_method = "dls"
            controller.ik_params = {"lambda_val": 0.05}
            arm_action.scale = 1.0
        else:
            controller.use_relative_mode = True
            controller.ik_method = "svd"
            controller.ik_params = {"k_val": 1.0, "min_singular_value": 1e-5}
            arm_action.scale = 0.05


@configclass
class AICTaskResiPSceneCfg(AICTaskSceneCfg):
    """ResiP scene variant with contact sensors enabled for insertion learning."""

    # Optional safety sensor. Disabled by default because this robot USD does not
    # expose stable contact reporter APIs on the expected arm links.
    robot_contact = None

    insertion_contact = None


@configclass
class AICTaskCheatResiPSceneCfg(AICTaskResiPSceneCfg):
    """Cheat ResiP scene variant without camera sensors."""

    center_camera = None
    left_camera = None
    right_camera = None

    def _setup_cameras(self) -> None:
        self.center_camera = None
        self.left_camera = None
        self.right_camera = None


@configclass
class ResiPObservationsCfg(ObservationsCfg):
    """Observations for residual PPO. ACT consumes raw camera sensors directly."""

    @configclass
    class PolicyCfg(ObsGroup):
        joint_pos = ObsTerm(
            func=mdp.joint_pos_rel, noise=Unoise(n_min=-0.01, n_max=0.01)
        )
        joint_vel = ObsTerm(
            func=mdp.joint_vel_rel, noise=Unoise(n_min=-0.01, n_max=0.01)
        )
        body_forces = ObsTerm(
            func=mdp.body_incoming_wrench,
            scale=0.1,
            params={
                "asset_cfg": SceneEntityCfg(
                    "robot",
                    body_names=["ati_tool_link"],
                )
            },
        )
        insertion_contact = None
        base_action = ObsTerm(
            func=mdp.base_policy_action,
            params={"action_name": "arm_action"},
        )
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class ResiPRewardsCfg(RewardsCfg):
    """ResiP rewards add insertion progress/success and residual regularization."""

    insertion_depth_progress = RewTerm(
        func=mdp.insertion_depth_progress,
        weight=2.0,
        params={
            "plug_cfg": SceneEntityCfg("nic_card"),
            "socket_cfg": SceneEntityCfg("sc_port"),
            "target_depth": 0.02,
            "axis_index": 0,
        },
    )

    insertion_success_bonus = RewTerm(
        func=mdp.insertion_success_bonus,
        weight=10.0,
        params={
            "plug_cfg": SceneEntityCfg("nic_card"),
            "socket_cfg": SceneEntityCfg("sc_port"),
            "position_tolerance": 0.01,
            "orientation_tolerance": 0.2,
        },
    )

    residual_magnitude_penalty = RewTerm(
        func=mdp.residual_action_l2,
        weight=-0.02,
        params={"action_name": "arm_action"},
    )

    insertion_contact_force = None

    # Use ATI wrench-based shaping instead of contact sensors.
    ati_force_target = RewTerm(
        func=mdp.body_incoming_wrench_force_tanh,
        weight=0.05,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="ati_tool_link"),
            "target_force": 6.0,
            "std": 8.0,
        },
    )

    # Remove torque penalty to avoid overlap with other smoothness/safety terms.
    joint_torques = None

    time_penalty = RewTerm(func=mdp.step_penalty, weight=-0.001)


@configclass
class ResiPTerminationsCfg(TerminationsCfg):
    """ResiP-specific termination terms."""

    insertion_success = DoneTerm(
        func=mdp.insertion_success_condition,
        params={
            "plug_cfg": SceneEntityCfg("nic_card"),
            "socket_cfg": SceneEntityCfg("sc_port"),
            "position_tolerance": 0.01,
            "orientation_tolerance": 0.2,
        },
    )

    unsafe_robot_contact = None


@configclass
class AICTaskResiPEnvCfg(AICTaskEnvCfg):
    """AIC task variant for ResiP ACT + residual PPO learning."""

    scene: AICTaskResiPSceneCfg = AICTaskResiPSceneCfg(num_envs=1, env_spacing=4.0)
    observations: ResiPObservationsCfg = ResiPObservationsCfg()
    rewards: ResiPRewardsCfg = ResiPRewardsCfg()
    terminations: ResiPTerminationsCfg = ResiPTerminationsCfg()

    def __post_init__(self) -> None:
        super().__post_init__()

        joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]

        self.actions.arm_action = mdp.ResiPActResidualActionCfg(
            asset_name="robot",
            joint_names=joint_names,
            low_level_actions=JointPositionActionCfg(
                asset_name="robot",
                joint_names=joint_names,
                scale=1.0,
                use_default_offset=False,
            ),
            policy_server_host=os.getenv("RESIP_POLICY_SERVER_HOST", "127.0.0.1"),
            policy_server_port=int(os.getenv("RESIP_POLICY_SERVER_PORT", "5555")),
            policy_server_timeout_ms=int(os.getenv("RESIP_POLICY_SERVER_TIMEOUT_MS", "5000")),
            chunk_size=30,
            alpha=0.1,
            residual_clip=0.2,
            base_weight=1.0,       # 1.0 = full ACT base policy
            residual_weight=0.5,   # 0.0 = no RL residual (debug mode); set to 1.0 for training
            state_dim=18,
            state_joint_dim=6,
            image_scale=float(os.getenv("RESIP_POLICY_IMAGE_SCALE", "1.0")),
            ft_sensor_body_name="ati_tool_link",
            command_name="ee_pose",
        )

        self.teleop_devices = DevicesCfg(devices={})



@configclass
class CheatResiPRewardsCfg:
    """Rewards for the ResiP pipeline (residual RL) with the cheat-insertion base policy.

    Active rewards:
    - tip_port_tracking_tanh: dense signal toward port
    - tip_to_port_z_progress: rewards vertical descent (with XY alignment factor)
    - Smoothness: action_rate, joint_vel, joint_acc, joint_jerk, ee_acc, ee_jerk
    - Safety: joint_pos_limits, ati_force_target
    - residual_magnitude_penalty: keeps PPO corrections small
    - tip_port_success_bonus: sparse completion reward
    - time_penalty: encourages faster insertion
    """

    tip_port_tracking_tanh = RewTerm(
        func=mdp.tip_to_port_distance_tanh,
        weight=1.0,
        params={
            "std": 0.05,
            "asset_cfg": SceneEntityCfg("robot", body_names="sfp_tip_link"),
            "port_prim_template": "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
        },
    )

    # Optional curriculum hook: keep disabled by default and increase via curriculum later. Sharp bonus at close range to encourage precise alignment.
    tip_port_tracking_exp = RewTerm(
        func=mdp.tip_to_port_distance_exp,
        weight=0.0,
        params={
            "sigma": 0.02,
            "asset_cfg": SceneEntityCfg("robot", body_names="sfp_tip_link"),
            "port_prim_template": "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
        },
    )

    tip_z_progress = RewTerm(
        func=mdp.tip_to_port_z_progress,
        weight=2.0,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="sfp_tip_link"),
            "approach_height": 0.05,
            "xy_tolerance": 0.005,
            "port_prim_template": "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
            "port_surface_offset": 0.0458,
        },
    )

    # -- Smoothness penalties --
    ee_jerk = RewTerm(
        func=mdp.body_lin_jerk_l2,
        weight=-1e-7,
        params={"asset_cfg": SceneEntityCfg("robot", body_names="wrist_3_link")},
    )
    # -- Safety penalties --

    ati_force_target = RewTerm(
        func=mdp.body_incoming_wrench_force_tanh,
        weight=0.0005,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="ati_tool_link"),
            "target_force": 2.0,
            "std": 4.0,
        },
    )

    # -- Residual regularization --
    residual_magnitude_penalty = RewTerm(
        func=mdp.residual_action_l2,
        weight=-0.02,
        params={"action_name": "arm_action"},
    )

    # -- Success bonus --
    tip_port_success_bonus = RewTerm(
        func=mdp.tip_to_port_success_condition,
        weight=10.0,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="sfp_tip_link"),
            "position_tolerance": 0.005,
            "xy_tolerance": 0.004,
            "z_min_offset": -0.020,
            "z_max_offset": 0.004,
            "port_prim_template": "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
        },
    )

    time_penalty = RewTerm(func=mdp.step_penalty, weight=-0.08)


@configclass
class CurriculumCfg:
    """Curriculum terms for the MDP."""
    
    # TODO: Add the curriculum terms properly, with correct step counts.

    # Wean off smoothness rewards over time
    # joint_jerk_weaning = CurrTerm(
    #     func=mdp.modify_reward_weight,
    #     params={"term_name": "joint_jerk", "weight": -1.0e-10, "num_steps": 50000},
    # )
    ee_jerk_weaning = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "ee_jerk", "weight": -1.0e-10, "num_steps": 50000},
    )
    # ee_acc_weaning = CurrTerm(
    #     func=mdp.modify_reward_weight,
    #     params={"term_name": "ee_acc", "weight": -1.0e-9, "num_steps": 50000},
    # )

    # Gradually introduce sharper close-range shaping after coarse alignment stabilizes.
    exp_distance_curriculum = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "tip_port_tracking_exp", "weight": 0.2, "num_steps": 80000},
    )

    # Slowly ramp force-target shaping to reduce hovering behavior early in training.
    ati_force_curriculum = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "ati_force_target", "weight": 0.005, "num_steps": 100},
    )
    
    time_penalty_curriculum = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "time_penalty", "weight": -0.008, "num_steps": 100},
    )

    # TODO: Add a partial-insertion success curriculum (XY aligned + relaxed Z)
    # once a tolerance-scheduling utility is available for termination/reward params.


@configclass
class AICTaskImpedanceControlCurriculumCfg(CurriculumCfg):
    """Curriculum terms tuned for the impedance-control variant.

    This keeps the inherited ResiP/cheat reward schedule and only adjusts the
    impedance-specific pacing of the dense close-range shaping and residual
    regularization.
    """

    ee_jerk_weaning = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "ee_jerk", "weight": -1.0e-10, "num_steps": 30000},
    )

    exp_distance_curriculum = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "tip_port_tracking_exp", "weight": 0.2, "num_steps": 50000},
    )

    residual_magnitude_curriculum = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "residual_magnitude_penalty", "weight": -0.1, "num_steps": 40000},
    )

    ati_force_curriculum = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "ati_force_target", "weight": 0.01, "num_steps": 9600},
    )

    time_penalty_curriculum = CurrTerm(
        func=mdp.modify_reward_weight,
        params={"term_name": "time_penalty", "weight": -0.2, "num_steps": 6400},
    )


@configclass
class CheatResiPTerminationsCfg:
    """Termination terms for the cheat-insertion ResiP pipeline.

    Uses the tip body ↔ port distance (not the static kinematic objects).
    """

    time_out = DoneTerm(func=mdp.time_out, time_out=True)

    tip_insertion_success = DoneTerm(
        func=mdp.tip_to_port_success_condition,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="sfp_tip_link"),
            "position_tolerance": 0.005,
            "xy_tolerance": 0.004,
            "z_min_offset": -0.020,
            "z_max_offset": 0.004,
            "port_prim_template": "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
        },
    )


@configclass
class AICTaskCheatResiPEnvCfg(AICTaskEnvCfg):
    """AIC task variant for ResiP training with a cheat-insertion base policy.

    This environment is **fully self-contained** — it requires no external
    policy server (no ZMQ, no LeRobot process).  The frozen base policy is the
    same ground-truth IK trajectory used by ``scripts/cheat_insertion.py``,
    packaged inside ``CheatInsertionAction``.

    Training workflow
    -----------------
    1. The cheat base policy drives the robot through the approach → spiral-
       descent → settle trajectory automatically.
    2. PPO learns a *residual* correction (``residual_weight * alpha * delta``)
       on top of the base joint targets.
    3. After training, set ``residual_weight=0.0`` (eval) to run pure-cheat,
       or keep it at 1.0 to evaluate the full ResiP policy.

    Run training::

        python scripts/rsl_rl/train.py --task AIC-Task-Cheat-ResiP-v0 --num_envs 16
    """

    # Scene (same contact sensors as ResiP, but without camera sensors)
    scene: AICTaskCheatResiPSceneCfg = AICTaskCheatResiPSceneCfg(num_envs=1, env_spacing=4.0)
    # Observations (includes base_action obs from the cheat term)
    observations: ResiPObservationsCfg = ResiPObservationsCfg()
    # Commands not needed for cheat insertion tasks
    commands: CommandsCfg | None = None
    # Rewards: tip-to-port body-link tracking (NOT kinematic objects)
    rewards: CheatResiPRewardsCfg = CheatResiPRewardsCfg()
    # Curriculum
    curriculum: CurriculumCfg = CurriculumCfg()
    # Terminations: tip-to-port success + timeout
    terminations: CheatResiPTerminationsCfg = CheatResiPTerminationsCfg()

    def __post_init__(self) -> None:
        super().__post_init__()

        # ---- Shorter episode length ----
        # The cheat insertion completes in ~600 steps (~20s at 30Hz effective).
        # 30s gives enough margin for the residual to improve things.
        # (Was 200s = 6000 steps — way too long, episodes just idled.)
        self.episode_length_s = 30.0

        _joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]

        self.actions.arm_action = mdp.CheatInsertionActionCfg(
            asset_name="robot",
            joint_names=_joint_names,
            low_level_actions=DifferentialInverseKinematicsActionCfg(
                asset_name="robot",
                joint_names=_joint_names,
                body_name="wrist_3_link",
                controller=DifferentialIKControllerCfg(
                    command_type="pose",
                    use_relative_mode=False,
                    ik_method="dls",
                    ik_params={"lambda_val": 0.05},
                ),
                scale=1.0,
            ),
            tip_body_name="sfp_tip_link",
            wrist_body_name="wrist_3_link",
            port_prim_path="/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
            port_surface_offset=float(os.getenv("CHEAT_PORT_SURFACE_OFFSET", "0.0458")),
            approach_height=float(os.getenv("CHEAT_APPROACH_HEIGHT", "0.05")),
            approach_steps=int(os.getenv("CHEAT_APPROACH_STEPS", "200")),
            approach_hold_steps=int(os.getenv("CHEAT_APPROACH_HOLD_STEPS", "50")),
            insertion_depth=float(os.getenv("CHEAT_INSERTION_DEPTH", "0.001")),
            descent_step_size=float(os.getenv("CHEAT_DESCENT_STEP_SIZE", "0.0005")),
            descent_max_z_error=float(os.getenv("CHEAT_DESCENT_MAX_Z_ERROR", "0.005")),
            spiral_growth_rate=float(os.getenv("CHEAT_SPIRAL_GROWTH_RATE", "0.000015")),
            spiral_max_radius=float(os.getenv("CHEAT_SPIRAL_MAX_RADIUS", "0.004")),
            spiral_omega=float(os.getenv("CHEAT_SPIRAL_OMEGA", "0.2")),
            alpha=0.1,
            residual_clip=0.2,
            base_weight=1.0,
            residual_weight=float(os.getenv("RESIP_RESIDUAL_WEIGHT", "1.0")),
        )

        # Disable teleop devices — training is fully automated
        self.teleop_devices = DevicesCfg(devices={})


@configclass
class CheatResiPTaskSpaceRewardsCfg(CheatResiPRewardsCfg):
    """Rewards for the ResiP pipeline (residual RL) with the cheat-insertion base policy.

    Active rewards:
    - tip_port_tracking_tanh: dense signal toward port
    - tip_to_port_z_progress: rewards vertical descent (with XY alignment factor)
    - Smoothness: action_rate, joint_vel, joint_acc, joint_jerk, ee_acc, ee_jerk
    - Safety: joint_pos_limits, ati_force_target
    - residual_magnitude_penalty: keeps PPO corrections small
    - tip_port_success_bonus: sparse completion reward
    - time_penalty: encourages faster insertion
    """
    
    # -- Residual regularization -- increase penalty weight to match reward scale changes from task-space actions
    residual_magnitude_penalty = RewTerm(
        func=mdp.residual_action_l2,
        weight=-0.2,
        params={"action_name": "arm_action"},
    )
            

class AICTaskCheatResiPTaskSpaceEnvCfg(AICTaskCheatResiPEnvCfg):
    """Variant of the cheat ResiP env with task-space residual actions instead of joint-space.

    This is an ablation to test whether learning in task space (instead of joint space)
    makes the problem easier for PPO.  The residual action is a Cartesian offset on the
    end-effector pose, converted to joint targets by a built-in IK solver inside the
    environment step (instead of relying on an external policy server).

    Note: this is NOT the same as using task-space observations with a joint-space action
    — that would still require the policy to learn the IK mapping, which is quite complex.
    """
    
    rewards: CheatResiPTaskSpaceRewardsCfg = CheatResiPTaskSpaceRewardsCfg()

    def __post_init__(self) -> None:
        super().__post_init__()
        
        self.sim.physx.min_position_iteration_count = 64
        self.sim.physx.min_velocity_iteration_count = 16
        self.sim.physx.enable_ccd = True
        
        _joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]

        self.actions.arm_action = mdp.CheatInsertionActionCfg(
            asset_name="robot",
            joint_names=_joint_names,
            low_level_actions=DifferentialInverseKinematicsActionCfg(
                asset_name="robot",
                joint_names=_joint_names,
                body_name="wrist_3_link",
                controller=DifferentialIKControllerCfg(
                    command_type="pose",
                    use_relative_mode=False,
                    ik_method="dls",
                    ik_params={"lambda_val": 0.05},
                ),
                scale=1.0,
            ),
            tip_body_name="sfp_tip_link",
            wrist_body_name="wrist_3_link",
            port_prim_path="/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
            port_surface_offset=float(os.getenv("CHEAT_PORT_SURFACE_OFFSET", "0.0458")),
            approach_height=float(os.getenv("CHEAT_APPROACH_HEIGHT", "0.05")),
            approach_steps=int(os.getenv("CHEAT_APPROACH_STEPS", "200")),
            approach_hold_steps=int(os.getenv("CHEAT_APPROACH_HOLD_STEPS", "50")),
            insertion_depth=float(os.getenv("CHEAT_INSERTION_DEPTH", "-0.001")),
            descent_step_size=float(os.getenv("CHEAT_DESCENT_STEP_SIZE", "0.0005")),
            descent_max_z_error=float(os.getenv("CHEAT_DESCENT_MAX_Z_ERROR", "0.005")),
            spiral_growth_rate=float(os.getenv("CHEAT_SPIRAL_GROWTH_RATE", "0.000015")),
            spiral_max_radius=float(os.getenv("CHEAT_SPIRAL_MAX_RADIUS", "0.004")),
            spiral_omega=float(os.getenv("CHEAT_SPIRAL_OMEGA", "0.2")),
            alpha=0.1,
            residual_clip=0.2,
            base_weight=1.0,
            residual_weight=float(os.getenv("RESIP_RESIDUAL_WEIGHT", "1.0")),
            residual_in_task_space=True,
            task_pos_clip=0.004,
            task_rot_clip=0.2
        )


##
# OSC (Operational Space Controller) Variants
##


@configclass
class AICTaskSceneImpedanceControlCfg(AICTaskCheatResiPSceneCfg):
    """Scene variant configured for Operational Space Control (OSC/Impedance Control).
    
    Key differences from base scene:
    - Actuator stiffness and damping set to 0 (pure torque control, no implicit position PD)
    - Gravity disabled on robot links (handled externally for gravity compensation)
    
    This configuration ensures the robot actuators don't fight OSC torque commands.
    """
    
    def __post_init__(self):
        super().__post_init__()
        
        # Modify actuator properties for OSC control
        # OSC needs pure torque commands without implicit position PD control
        if "arm" in self.robot.actuators:
            self.robot.actuators["arm"].stiffness = 0.0
            self.robot.actuators["arm"].damping = 0.0
        
        # Disable gravity on robot for external gravity compensation
        # This prevents the simulator from applying gravity forces that would interfere with OSC
        if self.robot.spawn.rigid_props is not None:
            self.robot.spawn.rigid_props.disable_gravity = True
            

@configclass
class CheatResiPImpedanceControlRewardsCfg(CheatResiPRewardsCfg):
    """Rewards for the ResiP pipeline (residual RL) with the cheat-insertion base policy.

    Active rewards:
    - tip_port_tracking_tanh: dense signal toward port
    - tip_to_port_z_progress: rewards vertical descent (with XY alignment factor)
    - Smoothness: action_rate, joint_vel, joint_acc, joint_jerk, ee_acc, ee_jerk
    - Safety: joint_pos_limits, ati_force_target
    - residual_magnitude_penalty: keeps PPO corrections small
    - tip_port_success_bonus: sparse completion reward
    - time_penalty: encourages faster insertion
    """
    
    # -- Success bonus --
    tip_port_success_bonus = RewTerm(
        func=mdp.tip_to_port_success_condition,
        weight=10000.0,
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names="sfp_tip_link"),
            "position_tolerance": 0.005,
            "xy_tolerance": 0.004,
            "z_min_offset": -0.020,
            "z_max_offset": 0.004,
            "port_prim_template": "/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
        },
    )


@configclass
class AICTaskCheatResiPImpedanceControlEnvCfg(AICTaskCheatResiPTaskSpaceEnvCfg):
    """ResiP environment with OSC (Operational Space Controller) for torque-based control.
    
    This variant replaces DifferentialInverseKinematicsActionCfg with OperationalSpaceControllerActionCfg,
    enabling direct torque control for achieving task-space targets.
    
    Key features:
    - Uses OperationalSpaceControllerActionCfg instead of DifferentialIKControllerCfg
    - Accepts 7D task-space pose targets (position + orientation)
    - Applies torques directly to track desired poses with impedance control
    - Uses 0 stiffness/damping on actuators (torque control only)
    - Gravity is disabled on robot links
    """
    
    scene: AICTaskSceneImpedanceControlCfg = AICTaskSceneImpedanceControlCfg(num_envs=1, env_spacing=4.0)
    rewards: CheatResiPImpedanceControlRewardsCfg = CheatResiPImpedanceControlRewardsCfg()
    curriculum: AICTaskImpedanceControlCurriculumCfg = AICTaskImpedanceControlCurriculumCfg()
    
    def __post_init__(self) -> None:
        """Configure OSC-based action control."""
        super().__post_init__()

        self.episode_length_s = 30.0
        self.sim.physx.min_position_iteration_count = 64
        self.sim.physx.min_velocity_iteration_count = 16
        self.sim.physx.enable_ccd = True
        
        # Override the action config to use OSC instead of DifferentialIK
        _joint_names = [
            "shoulder_pan_joint",
            "shoulder_lift_joint",
            "elbow_joint",
            "wrist_1_joint",
            "wrist_2_joint",
            "wrist_3_joint",
        ]
        
        # Import the OSC cheat action module
        from .mdp.cheat_action_osc import CheatInsertionActionOSCCfg
        
        # Replace the arm action with OSC-based cheat insertion
        self.actions.arm_action = CheatInsertionActionOSCCfg(
            asset_name="robot",
            joint_names=_joint_names,
            low_level_actions=OperationalSpaceControllerActionCfg(
                asset_name="robot",
                joint_names=_joint_names,
                body_name="wrist_3_link",
                controller_cfg=OperationalSpaceControllerCfg(
                    target_types=["pose_abs"],
                    impedance_mode="fixed",
                    inertial_dynamics_decoupling=True,
                    partial_inertial_dynamics_decoupling=False,
                    gravity_compensation=False,  # Gravity is disabled in the scene for OSC
                    # contact_wrench_stiffness_task=[0.0, 0.0, 0.1, 0.0, 0.0, 0.0],  # Only Z-axis wrench control for insertion
                    motion_control_axes_task=[1, 1, 1, 1, 1, 1],  # Position (XYZ), Orientation (roll, pitch, yaw);
                    # contact_wrench_control_axes_task=[0, 0, 1, 0, 0, 0],  # Only Z-axis wrench
                    motion_stiffness_task=[150.0, 150.0, 150.0, 150.0, 150.0, 150.0],  # Stiffness for position and orientation control
                    motion_damping_ratio_task=1.0,
                    # nullspace_control="position",
                ),
            ),
            tip_body_name="sfp_tip_link",
            wrist_body_name="wrist_3_link",
            port_prim_path="/World/envs/env_{env_i}/nic_card/sfp_port_0_link",
            port_surface_offset=float(os.getenv("CHEAT_PORT_SURFACE_OFFSET", "0.0458")),
            approach_height=float(os.getenv("CHEAT_APPROACH_HEIGHT", "0.05")),
            approach_steps=int(os.getenv("CHEAT_APPROACH_STEPS", "200")),
            approach_hold_steps=int(os.getenv("CHEAT_APPROACH_HOLD_STEPS", "50")),
            insertion_depth=float(os.getenv("CHEAT_INSERTION_DEPTH", "-0.001")),
            descent_step_size=float(os.getenv("CHEAT_DESCENT_STEP_SIZE", "0.0005")),
            descent_max_z_error=float(os.getenv("CHEAT_DESCENT_MAX_Z_ERROR", "0.005")),
            spiral_growth_rate=float(os.getenv("CHEAT_SPIRAL_GROWTH_RATE", "0.000015")),
            spiral_max_radius=float(os.getenv("CHEAT_SPIRAL_MAX_RADIUS", "0.004")),
            spiral_omega=float(os.getenv("CHEAT_SPIRAL_OMEGA", "0.2")),
            alpha=0.1,
            residual_clip=0.2,
            base_weight=1.0,
            residual_weight=float(os.getenv("RESIP_RESIDUAL_WEIGHT", "1.0")),
            task_pos_clip=0.004,
            task_rot_clip=0.2
        )

        self.teleop_devices = DevicesCfg(devices={})


