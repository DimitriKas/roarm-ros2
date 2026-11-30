import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # Wo liegen die installierten Pakete?
    desc_dir = get_package_share_directory("roarm_description")
    bringup_dir = get_package_share_directory("roarm_bringup")

    # xacro -> fertiger URDF-Text (macht dasselbe wie vorher $(xacro ...))
    xacro_file = os.path.join(desc_dir, "urdf", "roarm_m3", "roarm_m3.xacro")
    robot_urdf = xacro.process_file(xacro_file).toxml()

    rviz_config = os.path.join(bringup_dir, "rviz", "roarm.rviz")

    return LaunchDescription([
        # 1. Dein Treiber: liest den echten Arm
        Node(package="roarm_driver", executable="driver_node",
             name="roarm_driver", output="screen",
             parameters=[{"port": "/dev/ttyUSB0"}]),

        # 2. Modell + Gelenkwinkel -> Positionen aller Teile (tf)
        Node(package="robot_state_publisher",
             executable="robot_state_publisher",
             parameters=[{"robot_description": robot_urdf}]),

        # 3. RViz mit deiner gespeicherten Ansicht
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", rviz_config]),
    ])