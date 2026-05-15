from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _simulator_process():
    entrypoint_path = LaunchConfiguration("entrypoint_path")
    ground_truth = LaunchConfiguration("ground_truth")
    start_aic_engine = LaunchConfiguration("start_aic_engine")
    aic_engine_config_file = LaunchConfiguration("aic_engine_config_file")

    return ExecuteProcess(
        cmd=[
            entrypoint_path,
            ["ground_truth:=", ground_truth],
            ["start_aic_engine:=", start_aic_engine],
            ["aic_engine_config_file:=", aic_engine_config_file],
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_simulator")),
    )


def _motion_policy_node(*, condition=None):
    return Node(
        package="integrated_vision_motion_policy",
        executable="aic_model",
        name="aic_model",
        output="screen",
        arguments=[
            "--ros-args",
            "-p",
            ["use_sim_time:=", LaunchConfiguration("use_sim_time")],
            "-p",
            ["policy:=", LaunchConfiguration("policy")],
        ],
        condition=condition,
    )


def _yolo_launch():
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("yolo_bringup"), "launch", "yolo.launch.py"]
            )
        ),
        launch_arguments={
            "input_image_topic": LaunchConfiguration("input_image_topic"),
            "model": LaunchConfiguration("model"),
            "use_tracking": LaunchConfiguration("use_tracking"),
        }.items(),
    )


def _cad_pose_mux_node():
    return Node(
        package="integrated_vision_motion_policy",
        executable="cad_pose_camera_mux",
        name="cad_pose_camera_mux",
        output="screen",
    )


def _cad_pose_node():
    return Node(
        package="integrated_vision_motion_policy",
        executable="ros_cad_match_pose_node",
        name="ros_cad_match_pose_node",
        output="screen",
        arguments=[
            "--obj",
            LaunchConfiguration("cad_obj"),
            "--image-topic",
            LaunchConfiguration("cad_image_topic"),
            "--camera-info-topic",
            LaunchConfiguration("cad_camera_info_topic"),
        ],
    )


def _port_identifier_node():
    return Node(
        package="integrated_vision_motion_policy",
        executable="port_identifier_node",
        name="port_identifier_node",
        output="screen",
        arguments=[
            "--ros-args",
            "-p",
            ["fixed_x_offsets:=", LaunchConfiguration("fixed_x_offsets")],
            "-p",
            ["base_frame:=", LaunchConfiguration("base_frame")],
            "-p",
            ["camera_frame:=", LaunchConfiguration("camera_frame")],
        ],
    )


def _perception_stack():
    startup_delay = LaunchConfiguration("startup_delay")

    return TimerAction(
        period=startup_delay,
        actions=[
            _yolo_launch(),
            TimerAction(
                period=startup_delay,
                actions=[
                    _cad_pose_mux_node(),
                    TimerAction(
                        period=startup_delay,
                        actions=[
                            _cad_pose_node(),
                            TimerAction(
                                period=startup_delay,
                                actions=[_port_identifier_node()],
                            ),
                        ],
                    ),
                ],
            ),
        ],
    )


def generate_launch_description():
    simulator = _simulator_process()
    motion_policy = _motion_policy_node()
    motion_policy_no_sim = _motion_policy_node(
        condition=UnlessCondition(LaunchConfiguration("start_simulator"))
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
                default_value="integrated_vision_motion_policy.ros.merged_policy",
            ),
            DeclareLaunchArgument("input_image_topic", default_value="/center_camera/image"),
            DeclareLaunchArgument(
                "model",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("integrated_vision_motion_policy"),
                        "yolo_model",
                        "best.pt",
                    ]
                ),
            ),
            DeclareLaunchArgument(
                "use_tracking",
                default_value="False",
                choices=["True", "False", "true", "false"],
            ),
            DeclareLaunchArgument(
                "cad_obj",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("integrated_vision_motion_policy"), "obj", "task.obj"]
                ),
            ),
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
                condition=UnlessCondition(LaunchConfiguration("start_simulator")),
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=simulator,
                    on_start=[
                        TimerAction(
                            period=LaunchConfiguration("startup_delay"),
                            actions=[motion_policy],
                        )
                    ],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=motion_policy,
                    on_start=[_perception_stack()],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=motion_policy_no_sim,
                    on_start=[_perception_stack()],
                )
            ),
        ]
    )
