from pathlib import Path


OUTPUT_FILE = "generated_nic_card_mount_trials.yaml"

# Number of trials to generate (set to None to generate all)
NUM_TRIALS = 100

X_MIN = 0.0
X_MAX = 0.3
Y_MIN = -0.25
Y_MAX = 0.20

GRID_X_COUNT = 3
GRID_Y_COUNT = 3

YAW_VALUES = [
    3.1415,
    3.05,
    3.23,
    2.95,
    3.33,
    2.75,
    3.53,
    2.55,
    3.73,
    2.35,
    3.9444,
]

# NIC Rail configurations: defines which rails are present and their entity names
NIC_RAIL_CONFIGS = [
    # Single rail configurations
    {0: ("nic_card_0", 0.036)},
    {1: ("nic_card_1", 0.036)},
    {2: ("nic_card_2", 0.036)},
    {3: ("nic_card_3", 0.036)},
    {4: ("nic_card_4", 0.036)},
    # Multi-rail configurations
    {0: ("nic_card_0", 0.036), 1: ("nic_card_1", 0.036)},
    {1: ("nic_card_1", 0.036), 2: ("nic_card_2", 0.036)},
    {2: ("nic_card_2", 0.036), 3: ("nic_card_3", 0.036)},
    {3: ("nic_card_3", 0.036), 4: ("nic_card_4", 0.036)},
]

# SFP port IDs to vary
SFP_PORT_IDS = ["sfp_port_0", "sfp_port_1"]


def linspace(min_value, max_value, count):
    if count <= 1:
        return [round(min_value, 6)]

    step = (max_value - min_value) / (count - 1)

    return [
        round(min_value + (step * i), 6)
        for i in range(count)
    ]


def generate_grid_positions():
    x_values = linspace(X_MIN, X_MAX, GRID_X_COUNT)
    y_values = linspace(Y_MIN, Y_MAX, GRID_Y_COUNT)

    positions = []

    for x in x_values:
        for y in y_values:
            if x < 0.15 and y > -0.2:
                continue

            positions.append((x, y))

    return positions


def build_trial_block(trial_num, x, y, yaw, nic_rail_config, sfp_port_id, target_module_name):
    # Build NIC rail configuration entries
    nic_rail_entries = []
    for rail_num in range(5):
        if rail_num in nic_rail_config:
            entity_name, translation = nic_rail_config[rail_num]
            nic_rail_entries.append(f"""          nic_rail_{rail_num}:
            entity_present: True
            entity_name: "{entity_name}"
            entity_pose:
              translation: {translation}
              roll: 0.0
              pitch: 0.0
              yaw: 0.0""")
        else:
            nic_rail_entries.append(f"""          nic_rail_{rail_num}:
            entity_present: False""")
    
    nic_rail_yaml = "\n".join(nic_rail_entries)
    
    return f"""  trial_{trial_num}:
    scene:
        task_board:
          pose:
            x: {x}
            y: {y}
            z: 1.14
            roll: 0.0
            pitch: 0.0
            yaw: {yaw}
{nic_rail_yaml}
          sc_rail_0:
            entity_present: True
            entity_name: "sc_mount_0"
            entity_pose:
              translation: 0.042
              roll: 0.0
              pitch: 0.0
              yaw: 0.1
          sc_rail_1:
            entity_present: False
          lc_mount_rail_0:
            entity_present: True
            entity_name: "lc_mount_0"
            entity_pose:
              translation: 0.02
              roll: 0.0
              pitch: 0.0
              yaw: 0.0
          sfp_mount_rail_0:
            entity_present: True
            entity_name: "sfp_mount_0"
            entity_pose:
              translation: 0.03
              roll: 0.0
              pitch: 0.0
              yaw: 0.0
          sc_mount_rail_0:
            entity_present: True
            entity_name: "sc_mount_0"
            entity_pose:
              translation: -0.02
              roll: 0.0
              pitch: 0.0
              yaw: 0.0
          lc_mount_rail_1:
            entity_present: True
            entity_name: "lc_mount_1"
            entity_pose:
              translation: -0.01
              roll: 0.0
              pitch: 0.0
              yaw: 0.0
          sfp_mount_rail_1:
            entity_present: False
          sc_mount_rail_1:
            entity_present: False
        cables:
          cable_0:
            pose:
              gripper_offset:
                x: 0.0
                y: 0.015385
                z: 0.04245
              roll: 0.4432
              pitch: -0.4838
              yaw: 1.3303
            attach_cable_to_gripper: True
            cable_type: "sfp_sc_cable"
    tasks:
      task_1:
        cable_type: "sfp_sc"
        cable_name: "cable_0"
        plug_type: "sfp"
        plug_name: "sfp_tip"
        port_type: "sfp"
        port_name: "{sfp_port_id}"
        target_module_name: "{target_module_name}"
        time_limit: 180
"""


def build_trials(start_trial=1):
    """Generate all possible trial combinations."""
    all_configs = []

    for x, y in generate_grid_positions():
        for yaw in YAW_VALUES:
            for nic_rail_config in NIC_RAIL_CONFIGS:
                for sfp_port_id in SFP_PORT_IDS:
                    target_module_names = [
                        nic_rail_config[rail_num][0].replace("nic_card_", "nic_card_mount_")
                        for rail_num in sorted(nic_rail_config)
                    ]

                    for target_module_name in target_module_names:
                        all_configs.append(
                            (x, y, yaw, nic_rail_config, sfp_port_id, target_module_name)
                        )
    
    # Sample trials if NUM_TRIALS is set
    if NUM_TRIALS is not None and NUM_TRIALS < len(all_configs):
        step = len(all_configs) // NUM_TRIALS
        sampled_configs = all_configs[::step][:NUM_TRIALS]
    else:
        sampled_configs = all_configs

    blocks = []
    for trial_num, (x, y, yaw, nic_rail_config, sfp_port_id, target_module_name) in enumerate(sampled_configs, start=start_trial):
        blocks.append(
            build_trial_block(
                trial_num,
                x,
                y,
                yaw,
                nic_rail_config,
                sfp_port_id,
                target_module_name,
            )
        )

    return "\n".join(blocks), len(sampled_configs)


def main():
    yaml_text, trial_count = build_trials(start_trial=1)
    # Build header with scoring, task_board_limits, and robot sections
    header = """
scoring:
  topics:
    # Joint states for the robot arm
    - topic:
        name: "/joint_states"
        type: "sensor_msgs/msg/JointState"
    - topic:
      # TF that contains the robot and gripper poses
        name: "/tf"
        type: "tf2_msgs/msg/TFMessage"
    - topic:
      # TF that contains the robot and gripper static poses
        name: "/tf_static"
        type: "tf2_msgs/msg/TFMessage"
        latched: true
    - topic:
      # TF that contains the cable link poses
        name: "/scoring/tf"
        type: "tf2_msgs/msg/TFMessage"
    - topic:
      # Contains the contacts with off limit items
        name: "/aic/gazebo/contacts/off_limit"
        type: "ros_gz_interfaces/msg/Contacts"
    - topic:
      # Insertion force sensed by the force torque sensor
        name: "/fts_broadcaster/wrench"
        type: "geometry_msgs/msg/WrenchStamped"
    - topic:
      # Joint commands sent from the model to the robot controller
        name: "/aic_controller/joint_commands"
        type: "aic_control_interfaces/msg/JointMotionUpdate"
    - topic:
      # Pose commands sent from the model to the robot controller
        name: "/aic_controller/pose_commands"
        type: "aic_control_interfaces/msg/MotionUpdate"
    - topic:
      # Cable plug-port insertion task completion event
        name: "/scoring/insertion_event"
        type: "std_msgs/msg/String"
    - topic:
      # Controller state for force torque tare
        name: "/aic_controller/controller_state"
        type: "aic_control_interfaces/msg/ControllerState"

task_board_limits:
  nic_rail:
    min_translation: -0.0215  # Minimum translation from center along the rail (in meters)
    max_translation: 0.0234   # Maximum translation from center along the rail (in meters)
  sc_rail:
    min_translation: -0.06  # Minimum translation from center along the rail (in meters)
    max_translation: 0.055   # Maximum translation from center along the rail (in meters)
  mount_rail:
    min_translation: -0.09425  # Minimum translation from center along the rail (in meters)
    max_translation: 0.09425   # Maximum translation from center along the rail (in meters)

robot:
  home_joint_positions:
    shoulder_pan_joint: -0.1597
    shoulder_lift_joint: -1.3542
    elbow_joint: -1.6648
    wrist_1_joint: -1.6933
    wrist_2_joint: 1.5710
    wrist_3_joint: 1.4110
"""

    # Write header + trials so the engine finds required top-level keys
    Path(OUTPUT_FILE).write_text(header + "\ntrials:\n" + yaml_text, encoding="utf-8")

    valid_grid_positions = len(generate_grid_positions())
    total_possible = valid_grid_positions * len(YAW_VALUES) * len(NIC_RAIL_CONFIGS) * len(SFP_PORT_IDS)

    print("=== MFS TRIAL GENERATOR ===")
    print(f"Grid:              {GRID_X_COUNT} x {GRID_Y_COUNT}")
    print(f"Valid Positions:   {valid_grid_positions}")
    print(f"Yaw Trials:        {len(YAW_VALUES)} per grid space")
    print(f"NIC Rail Configs:  {len(NIC_RAIL_CONFIGS)}")
    print(f"SFP Port IDs:      {len(SFP_PORT_IDS)}")
    print(f"Total Possible:    {total_possible}")
    print(f"Trials Generated:  {trial_count}")
    if NUM_TRIALS is not None:
        print(f"Sampling Rate:     1 in {total_possible // trial_count}")
    print(f"Output File:       {OUTPUT_FILE}")
    print(f"X Values:          {linspace(X_MIN, X_MAX, GRID_X_COUNT)}")
    print(f"Y Values:          {linspace(Y_MIN, Y_MAX, GRID_Y_COUNT)}")


if __name__ == "__main__":
    main()