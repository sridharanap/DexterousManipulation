# integrated_vision_motion_policy

Launch-only ROS package that starts the integrated simulator, motion policy, YOLO,
CAD pose, and port identifier commands in order.

## Execution

Enter the `aic_eval` container first:

```bash
export DBX_CONTAINER_MANAGER=docker
distrobox enter --root aic_eval
```

From `~/ws_aic/src/DexterousManipulation` inside the container, install/update the
Pixi environment once so the package is available:

```bash
cd ~/ws_aic/src/DexterousManipulation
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

From `src/DexterousManipulation`:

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

pixi run ros2 run aic_model aic_model --ros-args \
  -p use_sim_time:=true \
  -p policy:=aic_example_policies.ros.merged_policy

pixi run ros2 launch yolo_bringup yolo.launch.py \
  input_image_topic:=/center_camera/image \
  model:=aic_example_policies/aic_example_policies/ros/yolo_model/best.pt \
  use_tracking:=False

pixi run ros2 run aic_example_policies cad_pose_camera_mux

pixi run ros2 run aic_example_policies ros_cad_match_pose_node -- \
  --obj visp/obj/task.obj \
  --image-topic /cad_pose_mux/image \
  --camera-info-topic /cad_pose_mux/camera_info

pixi run ros2 run aic_example_policies port_identifier_node --ros-args \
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
