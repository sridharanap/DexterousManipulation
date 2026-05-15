# integrated_vision_motion_policy

Self-contained ROS 2 package that starts the integrated simulator, bundled
motion policy runner, YOLO, CAD pose, and port identifier commands in order.

## Execution

Enter the `aic_eval` container first:

```bash
export DBX_CONTAINER_MANAGER=docker
distrobox enter --root aic_eval
```

From the ROS 2 workspace that contains this package, install/update the Pixi
environment once so the package is available:

```bash
pixi install
```

Terminal 1, start the simulator and AIC engine:

```bash
/entrypoint.sh ground_truth:=true start_aic_engine:=true
```

Terminal 2, start the integrated policy/perception stack without starting the
simulator again:

```bash
pixi run ros2 launch ./integrated_vision_motion_policy/launch/integrated_vision_motion_policy.launch.py \
  start_simulator:=false
```

If Gazebo exits with `gz-4 ... exit code -9`, clean up old simulator/launch
processes and start again with only one `/entrypoint.sh` terminal and one
integrated launch terminal.

## Run

From the ROS 2 workspace that contains this package:

```bash
pixi run ros2 launch integrated_vision_motion_policy integrated_vision_motion_policy.launch.py
```

If `/entrypoint.sh` is already running in another terminal:

```bash
pixi run ros2 launch integrated_vision_motion_policy integrated_vision_motion_policy.launch.py \
  start_simulator:=false
```

## Command Order

```bash
/entrypoint.sh ground_truth:=true start_aic_engine:=true aic_engine_config_file:=/home/dbz/generated_nic_card_mount_trials.yaml

pixi run ros2 run integrated_vision_motion_policy aic_model --ros-args \
  -p use_sim_time:=true \
  -p policy:=integrated_vision_motion_policy.ros.merged_policy

pixi run ros2 launch yolo_bringup yolo.launch.py \
  input_image_topic:=/center_camera/image \
  model:="$(pixi run ros2 pkg prefix integrated_vision_motion_policy)/share/integrated_vision_motion_policy/yolo_model/best.pt" \
  use_tracking:=False

pixi run ros2 run integrated_vision_motion_policy cad_pose_camera_mux

pixi run ros2 run integrated_vision_motion_policy ros_cad_match_pose_node -- \
  --obj "$(pixi run ros2 pkg prefix integrated_vision_motion_policy)/share/integrated_vision_motion_policy/obj/task.obj" \
  --image-topic /cad_pose_mux/image \
  --camera-info-topic /cad_pose_mux/camera_info

pixi run ros2 run integrated_vision_motion_policy port_identifier_node --ros-args \
  -r __node:=port_identifier_node \
  -p fixed_x_offsets:="[-0.1925,-0.1525,-0.1125,-0.0725,-0.0325,0.02935,0.07065]" \
  -p base_frame:=base_link \
  -p camera_frame:=center_camera/optical
```

## Arguments

- `start_simulator`: `true` or `false`; defaults to `true`
- `entrypoint_path`: defaults to `/entrypoint.sh`
- `ground_truth`: `true` or `false`; defaults to `true`
- `start_aic_engine`: `true` or `false`; defaults to `true`
- `aic_engine_config_file`: defaults to `/home/dbz/generated_nic_card_mount_trials.yaml`
- `startup_delay`: defaults to `2.0`

## Portal Troubleshooting

If a policy passes local verification but fails silently on the portal with no
error or stdout logs, check these two common causes.

### Use ROS Time

`task.time_limit` is enforced on simulation time from the ROS clock, not wall
clock time. A policy that uses `time.time()` or `time.sleep()` may work locally
when simulation time closely tracks wall time, but fail on the portal if sim time
and wall time diverge.

Use the ROS clock for time-based policy logic.

### Avoid Heavy Top-Level Imports

Policy module discovery has a 30-second budget
(`model_discovery_timeout_seconds`). All top-level code runs during discovery,
including imports. Large imports such as `torch` at module scope can exceed this
budget and cause the policy to be killed before it reports an error.

Move heavy imports into the policy class `insert_cable` callback. Keep policy
module imports and the policy `__init__` lightweight. The AIC engine periodically
queries the lifecycle state of `aic_model`; a slow policy `__init__` can block
those responses and make the engine assume the policy node failed.
