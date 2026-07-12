from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("agv_gazebo"), "launch", "gazebo.launch.py"
            )
        )
    )

    line_detector = Node(
        package="agv_perception", executable="line_detector", output="screen"
    )

    mission_manager = Node(
        package="agv_control",
        executable="mission_manager",
        output="screen",
        # parameters=[{"lost_limit": 60}]
    )

    line_follower = Node(
        package="agv_control",
        executable="line_follower",
        output="screen",
        # parameters=[{"linear_speed": 0.15, "kp": 1.7, "max_angular": 1.8}]
    )

    return LaunchDescription(
        [
            gazebo_launch,
            TimerAction(period=2.0, actions=[line_detector]),
            TimerAction(period=2.2, actions=[mission_manager]),
            TimerAction(period=2.4, actions=[line_follower]),
        ]
    )
