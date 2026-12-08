"""Bring up the iiwa driver + robot_state_publisher (+ optional RViz).

    ros2 launch iiwa_ros2_driver iiwa.launch.py
    ros2 launch iiwa_ros2_driver iiwa.launch.py robot_ip:=127.0.0.1 rviz:=true   # with mock_robot
    ros2 launch iiwa_ros2_driver iiwa.launch.py developer_password:=<password>   # may change speeds/forces
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _driver(context, share):
    params = [os.path.join(share, "config", "iiwa_driver.yaml"),
              {"robot_ip": LaunchConfiguration("robot_ip").perform(context)}]
    pw = LaunchConfiguration("developer_password").perform(context)
    if pw:
        params.append({"developer_password": pw})
    return [Node(package="iiwa_ros2_driver", executable="driver", name="iiwa_driver", output="screen",
                 parameters=params)]


def generate_launch_description():
    share = get_package_share_directory("iiwa_ros2_driver")
    with open(os.path.join(share, "urdf", "iiwa7.urdf"), "r") as f:
        robot_description = f.read()

    rviz = LaunchConfiguration("rviz")

    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", default_value="172.31.1.147",
                              description="KLI IP address of the Sunrise cabinet"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("developer_password", default_value="",
                              description="developer password (empty = student mode)"),

        OpaqueFunction(function=_driver, args=[share]),

        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description}]),

        Node(package="rviz2", executable="rviz2", output="screen", condition=IfCondition(rviz)),
    ])
