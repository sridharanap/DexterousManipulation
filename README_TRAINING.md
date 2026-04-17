# Training Policies (ACT)

Run training from the package root:

```bash
cd ~/coding/ws_aic/src/DexterousManipulation
```

## ACT

```bash
pixi run lerobot-train --config_path train_aic_act.yaml
```

Useful ACT overrides:

```bash
pixi run lerobot-train --config_path train_aic_act.yaml --policy.device=cuda
pixi run lerobot-train --config_path train_aic_act.yaml --steps=150000 --batch_size=16
```

## Checkpoint Layout for ROS Policies

`CableACT.py` expects a LeRobot pretrained-model folder containing:

- `config.json`
- `model.safetensors`
- `policy_preprocessor_step_*_normalizer_processor.safetensors`

For `CableACT.py`, point to the selected checkpoint with:

```bash
export AIC_ACT_POLICY_PATH=/absolute/path/to/checkpoints/<step>/pretrained_model
```

## Practical Notes

- Validate converted dataset feature keys and shapes in `meta/info.json` before long runs.
- Start with short jobs (`steps=5k-10k`) to verify normalization and loss behavior.
