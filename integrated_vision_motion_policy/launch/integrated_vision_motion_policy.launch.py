from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration


def _process(cmd, *, condition=None):
    return ExecuteProcess(cmd=cmd, output="screen", condition=condition)


def generate_launch_description():
    start_simulator = LaunchConfiguration("start_simulator")
    entrypoint_path = LaunchConfiguration("entrypoint_path")
    ground_truth = LaunchConfiguration("ground_truth")
    start_aic_engine = LaunchConfiguration("start_aic_engine")
    aic_engine_config_file = LaunchConfiguration("aic_engine_config_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    policy = LaunchConfiguration("policy")
    input_image_topic = LaunchConfiguration("input_image_topic")
    model = LaunchConfiguration("model")
    use_tracking = LaunchConfiguration("use_tracking")
    cad_obj = LaunchConfiguration("cad_obj")
    cad_image_topic = LaunchConfiguration("cad_image_topic")
    cad_camera_info_topic = LaunchConfiguration("cad_camera_info_topic")
    fixed_x_offsets = LaunchConfiguration("fixed_x_offsets")
    base_frame = LaunchConfiguration("base_frame")
    camera_frame = LaunchConfiguration("camera_frame")
    startup_delay = LaunchConfiguration("startup_delay")

    simulator_cmd = [
        entrypoint_path,
        ["ground_truth:=", ground_truth],
        ["start_aic_engine:=", start_aic_engine],
        ["aic_engine_config_file:=", aic_engine_config_file],
    ]
    motion_policy_cmd = [
        "pixi",
        "run",
        "ros2",
        "run",
        "aic_model",
        "aic_model",
        "--ros-args",
        "-p",
        ["use_sim_time:=", use_sim_time],
        "-p",
        ["policy:=", policy],
    ]
    yolo_cmd = [
        "pixi",
        "run",
        "ros2",
        "launch",
        "yolo_bringup",
        "yolo.launch.py",
        ["input_image_topic:=", input_image_topic],
        ["model:=", model],
        ["use_tracking:=", use_tracking],
    ]
    mux_cmd = [
        "pixi",
        "run",
        "ros2",
        "run",
        "aic_example_policies",
        "cad_pose_camera_mux",
    ]
    cad_pose_cmd = [
        "pixi",
        "run",
        "ros2",
        "run",
        "aic_example_policies",
        "ros_cad_match_pose_node",
        "--",
        "--obj",
        cad_obj,
        "--image-topic",
        cad_image_topic,
        "--camera-info-topic",
        cad_camera_info_topic,
    ]
    port_identifier_cmd = [
        "pixi",
        "run",
        "ros2",
        "run",
        "aic_example_policies",
        "port_identifier_node",
        "--ros-args",
        "-r",
        "__node:=port_identifier_node",
        "-p",
        ["fixed_x_offsets:=", fixed_x_offsets],
        "-p",
        ["base_frame:=", base_frame],
        "-p",
        ["camera_frame:=", camera_frame],
    ]

    simulator = _process(simulator_cmd, condition=IfCondition(start_simulator))
    motion_policy = _process(motion_policy_cmd)
    motion_policy_no_sim = _process(motion_policy_cmd, condition=UnlessCondition(start_simulator))
    yolo = _process(yolo_cmd)
    yolo_no_sim = _process(yolo_cmd, condition=UnlessCondition(start_simulator))
    mux = _process(mux_cmd)
    mux_no_sim = _process(mux_cmd, condition=UnlessCondition(start_simulator))
    cad_pose = _process(cad_pose_cmd)
    cad_pose_no_sim = _process(cad_pose_cmd, condition=UnlessCondition(start_simulator))
    port_identifier = _process(port_identifier_cmd)
    port_identifier_no_sim = _process(
        port_identifier_cmd, condition=UnlessCondition(start_simulator)
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "start_simulator",
                default_value="true",
                choices=["true", "false"],
                description="Start entrypoint_path before the policy/perception stack.",
            ),
            DeclareLaunchArgument("entrypoint_path", default_value="/entrypoint.sh"),
            DeclareLaunchArgument("ground_truth", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument(
                "start_aic_engine", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "aic_engine_config_file",
                default_value="/home/dbz/generated_nic_card_mount_trials.yaml",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument(
                "policy",
                default_value="aic_example_policies.ros.merged_policy",
            ),
            DeclareLaunchArgument("input_image_topic", default_value="/center_camera/image"),
            DeclareLaunchArgument(
                "model",
                default_value="aic_example_policies/aic_example_policies/ros/yolo_model/best.pt",
            ),
            DeclareLaunchArgument(
                "use_tracking",
                default_value="False",
                choices=["True", "False", "true", "false"],
            ),
            DeclareLaunchArgument("cad_obj", default_value="visp/obj/task.obj"),
            DeclareLaunchArgument("cad_image_topic", default_value="/cad_pose_mux/image"),
            DeclareLaunchArgument(
                "cad_camera_info_topic", default_value="/cad_pose_mux/camera_info"
            ),
            DeclareLaunchArgument(
                "fixed_x_offsets",
                default_value="[-0.1925,-0.1525,-0.1125,-0.0725,-0.0325,0.02935,0.07065]",
            ),
            DeclareLaunchArgument("base_frame", default_value="base_link"),
            DeclareLaunchArgument("camera_frame", default_value="center_camera/optical"),
            DeclareLaunchArgument("startup_delay", default_value="2.0"),
            simulator,
            TimerAction(
                period=0.0,
                actions=[motion_policy_no_sim],
                condition=UnlessCondition(start_simulator),
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=simulator,
                    on_start=[TimerAction(period=startup_delay, actions=[motion_policy])],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=motion_policy,
                    on_start=[TimerAction(period=startup_delay, actions=[yolo])],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=motion_policy_no_sim,
                    on_start=[TimerAction(period=startup_delay, actions=[yolo_no_sim])],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=yolo,
                    on_start=[TimerAction(period=startup_delay, actions=[mux])],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=yolo_no_sim,
                    on_start=[TimerAction(period=startup_delay, actions=[mux_no_sim])],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=mux,
                    on_start=[TimerAction(period=startup_delay, actions=[cad_pose])],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=mux_no_sim,
                    on_start=[TimerAction(period=startup_delay, actions=[cad_pose_no_sim])],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=cad_pose,
                    on_start=[TimerAction(period=startup_delay, actions=[port_identifier])],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=cad_pose_no_sim,
                    on_start=[
                        TimerAction(period=startup_delay, actions=[port_identifier_no_sim])
                    ],
                )
            ),
        ]
    )
