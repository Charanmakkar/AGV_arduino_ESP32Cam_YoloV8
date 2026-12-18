import os
from glob import glob

from setuptools import find_packages, setup

package_name = "agv_robot_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sri",
    maintainer_email="your-email@example.com",
    description="Hardware nodes and bring-up for the three-wheel AGV prototype",
    license="MIT",
    entry_points={
        "console_scripts": [
            "motor_driver_node = agv_robot_ros.motor_driver_node:main",
            "ultrasonic_node = agv_robot_ros.ultrasonic_node:main",
        ],
    },
)
