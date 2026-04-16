from setuptools import setup

package_name = "aic_data_collection"

setup(
    name=package_name,
    version="0.0.1",
    py_modules=["convert_bags_to_lerobot", "record_episodes"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ashwin",
    maintainer_email="ashwinsnambiar12@gmail.com",
    description="AIC ROS2 bag conversion utilities for LeRobot dataset creation.",
    license="Apache-2.0",
)
