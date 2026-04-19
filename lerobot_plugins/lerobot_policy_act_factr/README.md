# lerobot_policy_act_factr

FACTR: Force-Attending Curriculum Training plugin for lerobot (minimal scaffold).

This package implements a plugin named `act_factr` exposing `ACTFACTRPolicy`.

Install into the pixi environment by adding this package to `pixi.toml` as a
local editable path and running `pixi install` from the workspace root.


# Usage

Quick usage and smoke-test for the `lerobot_policy_act_factr` plugin

1. Install/update the pixi environment from the workspace root (where `pixi.toml` lives):

```bash
# From /home/ashwin/coding/ws_aic/src/DexterousManipulation
pixi install
```

2. Verify the plugin is importable inside the pixi environment:

```bash
pixi run python -c "from lerobot_policy_act_factr import ACTFACTRConfig; print('Config class loaded')"
pixi run python -c "from lerobot_policy_act_factr import ACTFACTRPolicy; print('Policy class loaded')"
```

3. Run training with the plugin:

```bash
pixi run lerobot-train --policy.type act_factr --policy.factr_enabled true ...
```

Notes:
- The package is registered in `pixi.toml` as an editable local dependency so changes to `src/` are live after a restart.
- For development, `lerobot_plugins/COLCON_IGNORE` prevents colcon from treating the `lerobot_plugins` tree as ROS packages.
