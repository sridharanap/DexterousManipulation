import os
from glob import glob

from setuptools import find_packages, setup

package_name = "aic_example_policies"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "obj"), glob("aic_example_policies/obj/*")),
    ],
    install_requires=["setuptools"],
    package_data={"aic_example_policies": ["obj/*"]},
    zip_safe=True,
    maintainer="Morgan Quigley",
    maintainer_email="morganquigley@intrinsic.ai",
    description="Example policies for the AI challenge",
    license="Apache-2.0",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "cad_pose_camera_mux = aic_example_policies.ros.cad_pose_camera_mux:main",
            "center_camera_black_white_node = aic_example_policies.ros.center_camera_black_white_node:main",
            "center_camera_dark_search = aic_example_policies.ros.center_camera_dark_search:main",
            "center_camera_dark_search_update = aic_example_policies.ros.center_camera_dark_search_update:main",
            "center_camera_quadrant_direction = aic_example_policies.ros.center_camera_quadrant_direction:main",
            "nic_port_projection_node = aic_example_policies.ros.nic_port_projection_node:main",
            "port_identifier_node = aic_example_policies.ros.port_identifier_node:main",
            "ros_cad_match_gripper_node = aic_example_policies.ros.ros_cad_match_gripper_node:main",
            "ros_cad_match_pose_node = aic_example_policies.ros.ros_cad_match_pose_node:main",
        ],
    },
)
