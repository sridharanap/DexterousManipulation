#
#  Copyright (C) 2026 Intrinsic Innovation LLC
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.
#

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    workspace_root = LaunchConfiguration("workspace_root")
    obj = LaunchConfiguration("obj")
    mux_image_topic = LaunchConfiguration("mux_image_topic")
    mux_camera_info_topic = LaunchConfiguration("mux_camera_info_topic")
    output_pose_topic = LaunchConfiguration("output_pose_topic")
    switch_rate_hz = LaunchConfiguration("switch_rate_hz")
    magenta_pixel_threshold = LaunchConfiguration("magenta_pixel_threshold")

    camera_mux = Node(
        package="aic_example_policies",
        executable="cad_pose_camera_mux",
        name="cad_pose_camera_mux",
        output="screen",
        parameters=[
            {
                "switch_rate_hz": ParameterValue(switch_rate_hz, value_type=float),
                "output_image_topic": mux_image_topic,
                "output_camera_info_topic": mux_camera_info_topic,
                "target_visible_topic": "/cad_pose/target_visible",
            }
        ],
    )

    cad_pose = ExecuteProcess(
        cmd=[
            "pixi",
            "run",
            "python",
            "visp/script/ros_cad_pose_node.py",
            "--obj",
            obj,
            "--image-topic",
            mux_image_topic,
            "--camera-info-topic",
            mux_camera_info_topic,
            "--output-pose-topic",
            output_pose_topic,
        ],
        cwd=workspace_root,
        output="screen",
    )

    cad_pose_search_signal = Node(
        package="aic_example_policies",
        executable="cad_pose_search_signal",
        name="cad_pose_search_signal",
        output="screen",
        parameters=[
            {
                "pose_topic": output_pose_topic,
                "target_visible_topic": "/cad_pose/target_visible",
                "magenta_pixel_threshold": ParameterValue(
                    magenta_pixel_threshold, value_type=int
                ),
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "workspace_root",
                default_value=os.getcwd(),
                description="Path to the Pixi workspace root.",
            ),
            DeclareLaunchArgument(
                "obj",
                default_value=PathJoinSubstitution(
                    [workspace_root, "visp", "obj", "task.obj"]
                ),
                description="Path to the CAD object file.",
            ),
            DeclareLaunchArgument(
                "mux_image_topic",
                default_value="/cad_pose_mux/image",
                description="Image topic produced by the camera mux.",
            ),
            DeclareLaunchArgument(
                "mux_camera_info_topic",
                default_value="/cad_pose_mux/camera_info",
                description="Camera info topic produced by the camera mux.",
            ),
            DeclareLaunchArgument(
                "output_pose_topic",
                default_value="/cad_pose/pose",
                description="CAD pose output topic.",
            ),
            DeclareLaunchArgument(
                "switch_rate_hz",
                default_value="60.0",
                description="Camera mux switch/publish rate while searching.",
            ),
            DeclareLaunchArgument(
                "magenta_pixel_threshold",
                default_value="13000",
                description="Minimum magenta pixels required before locking a camera.",
            ),
            camera_mux,
            cad_pose,
            cad_pose_search_signal,
        ]
    )
