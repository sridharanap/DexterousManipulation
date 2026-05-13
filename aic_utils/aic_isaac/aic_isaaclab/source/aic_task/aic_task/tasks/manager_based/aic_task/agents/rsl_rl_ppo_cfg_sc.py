# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

from isaaclab.utils import configclass

from isaaclab_rl.rsl_rl import (
    RslRlOnPolicyRunnerCfg,
    RslRlPpoActorCriticCfg,
    RslRlPpoAlgorithmCfg,
)


@configclass
class PPORunnerCfgSC(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 1500
    save_interval = 50
    experiment_name = "aic_task_sc"
    empirical_normalization = False
    policy = RslRlPpoActorCriticCfg(
        init_noise_std=1.0,
        actor_obs_normalization=False,
        critic_obs_normalization=False,
        actor_hidden_dims=[512, 256, 128],
        critic_hidden_dims=[512, 256, 128],
        activation="elu",
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.006,
        num_learning_epochs=8,
        num_mini_batches=4,
        learning_rate=1.0e-3,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )


@configclass
class ResiPPPORunnerCfgSC(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 32
    max_iterations = 2000
    save_interval = 50
    experiment_name = "aic_task_sc_resip"
    empirical_normalization = True
    obs_groups = {"policy": ["policy"], "critic": ["policy"]}
    policy = RslRlPpoActorCriticCfg(
        init_noise_std=0.25,
        actor_obs_normalization=True,
        critic_obs_normalization=True,
        actor_hidden_dims=[512, 256, 128],
        critic_hidden_dims=[512, 256, 128],
        activation="elu",
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.003,
        num_learning_epochs=8,
        num_mini_batches=4,
        learning_rate=5.0e-4,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.008,
        max_grad_norm=1.0,
    )


@configclass
class CheatResiPPPORunnerCfgSC(ResiPPPORunnerCfgSC):
    """RSL-RL runner config for ResiP training with the cheat-insertion base policy.

    Inherits all hyperparameters from ``ResiPPPORunnerCfgSC`` but uses a distinct
    ``experiment_name`` so that training logs and checkpoints are kept separate
    from the LeRobot-based ResiP runs.

    Usage::

        python scripts/rsl_rl/train.py --task AIC-Task-Cheat-ResiP-SC-v0 --num_envs 16
    """

    experiment_name = "aic_task_sc_cheat_resip"


@configclass
class CheatResiPTaskSpacePPORunnerCfgSC(ResiPPPORunnerCfgSC):
    """RSL-RL runner config for ResiP training with the cheat-insertion base policy.

    Inherits all hyperparameters from ``ResiPPPORunnerCfgSC`` but uses a distinct
    ``experiment_name`` so that training logs and checkpoints are kept separate
    from the other runs.

    Usage::

        python source/DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/rsl_rl/train.py --task AIC-Task-Cheat-ResiP-Task-Space-SC-v0 --num_envs 16
    """

    experiment_name = "aic_task_sc_cheat_resip_task_space"
