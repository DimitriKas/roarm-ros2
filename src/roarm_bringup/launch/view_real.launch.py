import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_dir = get_package_share_directory("roarm_description")
    bringup_dir = get_package_share_directory("roarm_bringup")
    xacro_file = os.path.join(bringup_dir, "urdf", "roarm_workcell.urdf.xacro")
    robot_urdf = xacro.process_file(xacro_file).toxml()
    rviz_config = os.path.join(bringup_dir, "rviz", "roarm.rviz")
    kamera_setup = os.path.expanduser("~/ros2_ws/scripts/kamera_setup.sh")
    # Kalibrierung fest aus dem Paket laden (nicht vom Kameranamen abhängig)
    kalibrierung = "file://" + os.path.join(bringup_dir, "config", "brio_calibration.yaml")
    # Feste Adresse der FARB-Kamera der BRIO (by-path = fester USB-Port).
    # Achtung: by-id index0 waere die Infrarot-Kamera (nur GREY)!
    # Kamera immer im gleichen USB-Port lassen, sonst aendert sich diese Adresse.
    brio = "/dev/v4l/by-path/pci-0000:02:00.0-usb-0:10:1.0-video-index0"

    # --- Launch-Argumente: beim Start änderbar, z. B. use_camera:=false ---
    use_camera = LaunchConfiguration("use_camera")
    arm_port = LaunchConfiguration("arm_port")
    cam_device = LaunchConfiguration("cam_device")

    return LaunchDescription([
        DeclareLaunchArgument("use_camera", default_value="true",
                              description="Kamera starten (true/false)"),
        DeclareLaunchArgument("arm_port", default_value="/dev/ttyUSB0"),
        DeclareLaunchArgument("dry_run", default_value="true"),
        DeclareLaunchArgument("cam_device", default_value=brio),

        # 1. Arm-Treiber
        Node(package="roarm_driver", executable="driver_node",
             name="roarm_driver", output="screen",
             parameters=[{"port": arm_port, "dry_run": LaunchConfiguration("dry_run")}]),

        # 2. Modell -> tf
        Node(package="robot_state_publisher",
             executable="robot_state_publisher",
             parameters=[{"robot_description": robot_urdf}]),

        # 3. Kamera (nur wenn use_camera:=true)
        Node(package="v4l2_camera", executable="v4l2_camera_node",
             name="camera", output="screen",
             condition=IfCondition(use_camera),
             parameters=[{"video_device": cam_device,
                          "image_size": [640, 480],
                          "camera_frame_id": "camera_optical_frame",
                          "camera_info_url": kalibrierung}]),

        # 3b. Entzerrtes Bild /image_rect (braucht die Kalibrierung aus camera_info)
        Node(package="image_proc", executable="rectify_node",
             name="rectify", output="screen",
             condition=IfCondition(use_camera),
             remappings=[("image", "/image_raw"),
                         ("camera_info", "/camera_info")]),

        # 4. Kamera-Einstellungen setzen, 3 s nachdem die Kamera gestartet ist
        TimerAction(period=3.0, actions=[
            ExecuteProcess(cmd=["bash", kamera_setup],
                           output="screen",
                           condition=IfCondition(use_camera)),
        ]),

        # 5. RViz
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", rviz_config]),
    ])