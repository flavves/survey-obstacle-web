import os
from glob import glob

from setuptools import find_packages, setup

package_name = "survey_obstacle_planner_ros"

setup(
    name=package_name,
    version="0.5.2",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=[
        "setuptools",
        "survey-obstacle-planner>=0.4.0",
    ],
    zip_safe=True,
    maintainer="Batuhan Okmen",
    maintainer_email="batuhanokmen@gmail.com",
    description="ROS 2 wrapper node and ENU/MAVROS converters for survey-obstacle-planner.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "planner_node = survey_obstacle_planner_ros.planner_node:main",
        ],
    },
)
