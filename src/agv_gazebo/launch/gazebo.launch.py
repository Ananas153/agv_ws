import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_ros = get_package_share_directory("gazebo_ros")
    agv_gazebo = get_package_share_directory("agv_gazebo")
    agv_description = get_package_share_directory("agv_description")

    world_file = os.path.join(agv_gazebo, "worlds", "agv_maze.world")
    xacro_file = os.path.join(agv_description, "urdf", "agv.urdf.xacro")

    robot_description = xacro.process_file(xacro_file).toxml()

    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(gazebo_ros, "launch", "gazebo.launch.py")
                ),
                launch_arguments={"world": world_file}.items(),
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
            ),
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="gazebo_ros",
                        executable="spawn_entity.py",
                        arguments=[
                            "-topic",
                            "robot_description",
                            "-entity",
                            "agv",
                            "-x",
                            "-3.0",
                            "-y",
                            "-3.0",
                            "-z",
                            "0.15",
                            "-Y",
                            "1.5708",
                            "-timeout",
                            "180",
                        ],
                    )
                ],
            ),
        ]
    )
