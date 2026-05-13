# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

import gymnasium as gym

from . import agents

##
# Register Gym environments.
##


gym.register(
    id="AIC-Task-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.aic_task_env_cfg:AICTaskEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:PPORunnerCfg",
    },
)


gym.register(
    id="AIC-Task-ResiP-v0",
    entry_point="aic_task.tasks.manager_based.aic_task.aic_task_env:AICManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.aic_task_env_cfg:AICTaskResiPEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:ResiPPPORunnerCfg",
    },
)


gym.register(
    id="AIC-Task-Cheat-ResiP-v0",
    entry_point="aic_task.tasks.manager_based.aic_task.aic_task_env:AICManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.aic_task_env_cfg:AICTaskCheatResiPEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:CheatResiPPPORunnerCfg",
    },
)


gym.register(
    id="AIC-Task-Cheat-ResiP-Task-Space-v0",
    entry_point="aic_task.tasks.manager_based.aic_task.aic_task_env:AICManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.aic_task_env_cfg:AICTaskCheatResiPTaskSpaceEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg:CheatResiPPPORunnerCfg",
    },
)


gym.register(
    id="AIC-Task-Cheat-ResiP-SC-v0",
    entry_point="aic_task.tasks.manager_based.aic_task.aic_task_env_sc:AICManagerBasedRLEnvSC",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.aic_task_env_cfg_sc:AICTaskCheatResiPEnvCfgSC",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg_sc:CheatResiPPPORunnerCfgSC",
    },
)


gym.register(
    id="AIC-Task-Cheat-ResiP-Task-Space-SC-v0",
    entry_point="aic_task.tasks.manager_based.aic_task.aic_task_env_sc:AICManagerBasedRLEnvSC",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.aic_task_env_cfg_sc:AICTaskCheatResiPTaskSpaceEnvCfgSC",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_cfg_sc:CheatResiPTaskSpacePPORunnerCfgSC",
    },
)
