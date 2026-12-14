import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    rosbridge_launch = os.path.join(
        get_package_share_directory("rosbridge_server"),
        "launch",
        "rosbridge_websocket_launch.xml",
    )
    return LaunchDescription([
        IncludeLaunchDescription(AnyLaunchDescriptionSource(rosbridge_launch)),
        Node(
            package="traffic_sign_robot",
            executable="robot_motor_subscriber",
            name="robot_motor_subscriber",
            output="screen",
            parameters=[{"robot_ip": "172.20.10.3"}],
        ),
    ])
