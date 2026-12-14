from glob import glob
import os
from setuptools import find_packages, setup

package_name = "traffic_sign_robot"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Student",
    maintainer_email="student@study.beds.ac.uk",
    description="ROS 2 Jazzy Traffic Sign Recognition Robot",
    license="MIT",
    entry_points={
        "console_scripts": [
            "robot_motor_subscriber = traffic_sign_robot.robot_motor_subscriber:main",
            "sign_command_publisher = traffic_sign_robot.sign_command_publisher:main",
        ],
    },
)
