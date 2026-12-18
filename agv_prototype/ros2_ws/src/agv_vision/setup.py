import os
from glob import glob

from setuptools import find_packages, setup

package_name = "agv_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["tests"]),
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
    description="Computer-vision pipeline (lane + obstacle detection + fusion) for a vision-guided AGV",
    license="MIT",
    entry_points={
        "console_scripts": [
            "lane_detection_node = agv_vision.lane_detection_node:main",
            "obstacle_detection_node = agv_vision.obstacle_detection_node:main",
            "fusion_node = agv_vision.fusion_node:main",
        ],
    },
)
