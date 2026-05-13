# SC Plug ResiP Training

This note records the commands used for the SC plug ResiP training branch.

## Branch

```bash
git switch -c devadas_rl_sc_plug
```

If the branch already exists locally:

```bash
git switch devadas_rl_sc_plug
```

## Training

Start from the IsaacLab repo root:

```bash
cd ~/IsaacLab
conda activate env_isaaclab
```

Run SC plug ResiP training:

```bash
python DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/rsl_rl/train.py --task AIC-Task-Cheat-ResiP-SC-v0 --num_envs 16
```

Task-space residual variant:

```bash
python DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/rsl_rl/train.py --task AIC-Task-Cheat-ResiP-Task-Space-SC-v0 --num_envs 16
```

Current task-space training command:

```bash
RESIP_RESIDUAL_WEIGHT=1.0 ./isaaclab.sh -p DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/rsl_rl/train.py \
  --task AIC-Task-Cheat-ResiP-Task-Space-SC-v0 \
  --num_envs 64 \
  --max_iterations 100
```

What this command does:

- `RESIP_RESIDUAL_WEIGHT=1.0` enables the learned PPO residual correction at full weight on top of the cheat base policy.
- `./isaaclab.sh -p` runs the script through the IsaacLab launcher Python environment.
- `DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/rsl_rl/train.py` is the RSL-RL training script.
- `--task AIC-Task-Cheat-ResiP-Task-Space-SC-v0` selects the SC plug task-space residual training environment.
- `--num_envs 64` runs 64 parallel simulation environments.
- `--max_iterations 100` stops training after 100 PPO iterations.

## Visualize Cheat Action

Use this command to run one environment with the cheat action visible and the learned residual disabled:

```bash
CHEAT_APPROACH_STEPS=50 CHEAT_APPROACH_HOLD_STEPS=10 CHEAT_APPROACH_HEIGHT=0.005 CHEAT_PORT_SURFACE_OFFSET=0.0 CHEAT_DESCENT_STEP_SIZE=0.0005 RESIP_RESIDUAL_WEIGHT=0.0 ./isaaclab.sh -p DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/rsl_rl/train.py \
  --task AIC-Task-Cheat-ResiP-Task-Space-SC-v0 \
  --num_envs 1 \
  --max_iterations 30
```

What this debug command changes:

- `CHEAT_APPROACH_STEPS=50` makes the approach motion faster than the default.
- `CHEAT_APPROACH_HOLD_STEPS=10` keeps the hold at the approach pose short.
- `CHEAT_APPROACH_HEIGHT=0.005` starts closer to the socket before descent.
- `CHEAT_PORT_SURFACE_OFFSET=0.0` removes the extra surface offset for this visualization run.
- `CHEAT_DESCENT_STEP_SIZE=0.0005` sets the descent step size per environment step.
- `RESIP_RESIDUAL_WEIGHT=0.0` disables the PPO residual so the motion is only the cheat base policy.
- `--num_envs 1` runs one scene, which is easier to watch.
- `--max_iterations 30` keeps the run short.

Optional useful overrides:

```bash
CHEAT_DEBUG_APPROACH_POSE=1 python DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/rsl_rl/train.py --task AIC-Task-Cheat-ResiP-SC-v0 --num_envs 16
```

```bash
RESIP_RESIDUAL_WEIGHT=1.0 python DexterousManipulation/aic_utils/aic_isaac/aic_isaaclab/scripts/rsl_rl/train.py --task AIC-Task-Cheat-ResiP-SC-v0 --num_envs 16
```

## Commit And Push

To include all project changes from `DexterousManipulation/` onward:

```bash
git status
git add DexterousManipulation/
git status
git commit -m "Update SC plug ResiP training setup"
git push -u origin devadas_rl_sc_plug
```

Before committing, check `git status` carefully. Do not commit large training outputs, logs, videos, or checkpoints unless they are intentionally part of the branch.
