import json
import time
import math

import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import JointState

# Kürzel im Arm-JSON  ->  Namen der Gelenke in ROS
JOINT_KEYS = ["b", "s", "e", "t", "r", "g"]
JOINT_NAMES = ["base_link_to_link1", "link1_to_link2", "link2_to_link3", "link3_to_link4", "link4_to_link5", "link5_to_gripper_link"]


class RoarmDriver(Node):
    def __init__(self):
        super().__init__("roarm_driver")

        # Parameter: von aussen änderbar, ohne den Code anzufassen
        port = self.declare_parameter("port", "/dev/ttyUSB0").value
        baud = self.declare_parameter("baud", 115200).value
        rate = self.declare_parameter("rate_hz", 10.0).value

        self.ser = serial.Serial(port, baud, timeout=0.1)
        time.sleep(2)                       # ESP32-Neustart abwarten
        self.get_logger().info(f"Verbunden mit {port}")

        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.timer = self.create_timer(1.0 / rate, self.timer_callback)

    def lese_position(self):
        """Fragt den Arm ab. Gibt das Dictionary zurück oder None."""
        self.ser.reset_input_buffer()
        self.ser.write((json.dumps({"T": 105}) + "\n").encode())
        for _ in range(10):
            zeile = self.ser.readline().decode(errors="ignore").strip()
            if not zeile:
                continue
            try:
                daten = json.loads(zeile)
            except json.JSONDecodeError:
                continue
            if daten.get("T") == 1051:
                return daten
        return None

    def timer_callback(self):
        daten = self.lese_position()
        if daten is None:
            self.get_logger().warn("Keine Antwort vom Arm",
                                   throttle_duration_sec=2.0)
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        positionen = [float(daten[k]) for k in JOINT_KEYS]
        # Greifer: Firmware zählt umgekehrt zum URDF (siehe Waveshare-SDK)
        positionen[5] = math.pi - positionen[5]
        msg.position = positionen
        self.pub.publish(msg)

    def destroy_node(self):
        self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RoarmDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()