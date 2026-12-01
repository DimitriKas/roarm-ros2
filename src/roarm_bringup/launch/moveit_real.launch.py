import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    moveit_dir = get_package_share_directory("roarm_moveit_config")

    def moveit_launch(name):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(moveit_dir, "launch", name)))

    return LaunchDescription([
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("arm_port", default_value="/dev/ttyUSB0"),

        Node(package="roarm_driver", executable="driver_node",
             name="roarm_driver", output="screen",
             parameters=[{"port": LaunchConfiguration("arm_port"),
                          "dry_run": LaunchConfiguration("dry_run")}]),

        moveit_launch("rsp.launch.py"),          # robot_state_publisher
        moveit_launch("move_group.launch.py"),   # MoveIt
        moveit_launch("moveit_rviz.launch.py"),  # RViz mit MotionPlanning
    ])