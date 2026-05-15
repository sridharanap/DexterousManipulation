#!/usr/bin/env python3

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

import argparse
import sys
from importlib.resources import files
from pathlib import Path

import rclpy


def add_visp_script_path():
    candidates = [
        Path.cwd() / "visp" / "script",
        Path(__file__).resolve().parents[3] / "visp" / "script",
    ]
    for candidate in candidates:
        if (candidate / "ros_cad_pose_node.py").exists():
            sys.path.insert(0, str(candidate))
            return
    raise RuntimeError(
        "Could not find visp/script. Run from the DexterousManipulation workspace "
        "or add the ViSP script directory to PYTHONPATH."
    )


add_visp_script_path()

from match_cad_image_pose import set_magenta_hsv_bounds  # noqa: E402
from ros_cad_pose_node import CadPoseNode, parse_hsv_triplet  # noqa: E402


def default_obj_path() -> Path:
    return Path(files("aic_example_policies") / "obj" / "task.obj")


def main(args=None):
    parser = argparse.ArgumentParser(
        description="Run CAD pose matching using the task OBJ from aic_example_policies."
    )
    parser.add_argument("--node-name", default="ros_cad_match_pose_node")
    parser.add_argument("--obj", type=Path, default=default_obj_path())
    parser.add_argument("--image-topic", default="/cad_pose_mux/image")
    parser.add_argument("--camera-info-topic", default="/cad_pose_mux/camera_info")
    parser.add_argument("--output-image-topic", default="/cad_pose/overlay_image")
    parser.add_argument("--output-pose-topic", default="/cad_pose/pose")
    parser.add_argument("--output-source-image-topic", default="/cad_pose/source_image")
    parser.add_argument("--output-camera-info-topic", default="/cad_pose/camera_info")
    parser.add_argument("--debug-mask-topic", default="/cad_pose/magenta_mask")
    parser.add_argument("--reset-service", default="/cad_pose/reset")
    parser.add_argument("--magenta-material", default="MAGENTA4")
    parser.add_argument("--magenta-hsv-lower", type=parse_hsv_triplet, default=[120, 60, 60])
    parser.add_argument("--magenta-hsv-upper", type=parse_hsv_triplet, default=[170, 255, 255])
    parser.add_argument("--publish-raw-on-failure", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--max-homography-error", type=float, default=8.0)
    parser.add_argument("--max-magenta-error", type=float, default=8.0)
    parser.add_argument("--max-edge-score", type=float, default=35.0)
    parsed_args = parser.parse_args(args=args)

    set_magenta_hsv_bounds(parsed_args.magenta_hsv_lower, parsed_args.magenta_hsv_upper)

    rclpy.init()
    node = CadPoseNode(parsed_args)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
