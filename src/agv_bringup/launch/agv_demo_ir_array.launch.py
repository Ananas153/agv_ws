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

    line_detector_ir = Node(
        package="agv_perception",
        executable="line_detector_ir_array",
        output="screen",
    )

    mission_manager_ir = Node(
        package="agv_control",
        executable="mission_manager_ir_array",
        output="screen",
    )

    line_follower_ir = Node(
        package="agv_control",
        executable="line_follower_ir_array",
        output="screen",
    )

    return LaunchDescription(
        [
            gazebo_launch,
            TimerAction(period=2.0, actions=[line_detector_ir]),
            TimerAction(period=2.2, actions=[mission_manager_ir]),
            TimerAction(period=2.4, actions=[line_follower_ir]),
        ]
    )
