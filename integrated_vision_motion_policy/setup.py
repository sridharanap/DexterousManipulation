import os
from glob import glob

from setuptools import find_packages, setup

package_name = "integrated_vision_motion_policy"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (
            os.path.join("share", package_name, "obj"),
            glob(os.path.join(package_name, "obj", "*")),
        ),
        (
            os.path.join("share", package_name, "yolo_model"),
            glob(os.path.join(package_name, "ros", "yolo_model", "*")),
        ),
    ],
    install_requires=["setuptools"],
    package_data={
        package_name: [
            "obj/*",
            "ros/yolo_model/*",
            "visp_script/*.py",
        ]
    },
    zip_safe=True,
    maintainer="AIC User",
    maintainer_email="user@example.com",
    description="Self-contained integrated motion policy and perception package.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "aic_model = integrated_vision_motion_policy.aic_model:main",
            "cad_pose_camera_mux = integrated_vision_motion_policy.ros.cad_pose_camera_mux:main",
            "center_camera_black_white_node = integrated_vision_motion_policy.ros.center_camera_black_white_node:main",
            "center_camera_dark_search = integrated_vision_motion_policy.ros.center_camera_dark_search:main",
            "center_camera_dark_search_update = integrated_vision_motion_policy.ros.center_camera_dark_search_update:main",
            "center_camera_quadrant_direction = integrated_vision_motion_policy.ros.center_camera_quadrant_direction:main",
            "port_identifier_node = integrated_vision_motion_policy.ros.port_identifier_node:main",
            "ros_cad_match_pose_node = integrated_vision_motion_policy.ros.ros_cad_match_pose_node:main",
        ],
    },
)
