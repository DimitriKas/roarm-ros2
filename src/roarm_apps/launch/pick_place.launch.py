import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("roarm_workcell", package_name="roarm_moveit_config")
        .moveit_cpp(file_path=os.path.join(
            get_package_share_directory("roarm_apps"), "config", "moveit_py.yaml"))
        .to_moveit_configs()
    )
    return LaunchDescription([
        Node(package="roarm_apps", executable="pick_place", output="screen",
             parameters=[moveit_config.to_dict()]),
    ])