"""Erkennungs-Node: findet ein farbiges Objekt im Kamerabild.

Schritt B: Bild -> Farbmaske -> Mittelpunkt in Pixeln -> Log + Debug-Bild
Schritt C (später): Pixel -> 3D-Punkt (camera_info + tf2) -> PointStamped + Marker
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class Erkennung(Node):
    def __init__(self):
        super().__init__("erkennung")

        # Rot liegt in HSV an BEIDEN Enden der Farbskala (H 0-179 in OpenCV):
        #   Bereich 1: H 0-10   (Rot mit etwas Gelb)
        #   Bereich 2: H 170-179 (Rot mit etwas Blau)
        # Darum zwei Bereiche, die am Ende zusammengezählt werden.
        self.hsv1_min = np.array(self.declare_parameter("hsv1_min", [0, 120, 70]).value, dtype=np.uint8)
        self.hsv1_max = np.array(self.declare_parameter("hsv1_max", [10, 255, 255]).value, dtype=np.uint8)
        self.hsv2_min = np.array(self.declare_parameter("hsv2_min", [170, 120, 70]).value, dtype=np.uint8)
        self.hsv2_max = np.array(self.declare_parameter("hsv2_max", [179, 255, 255]).value, dtype=np.uint8)
        self.min_flaeche = self.declare_parameter("min_flaeche", 300).value  # Pixel
        # "bild" = Kamerabild mit Umriss, "maske" = Schwarz-Weiss-Maske (zum Einstellen)
        self.debug_modus = self.declare_parameter("debug_modus", "bild").value

        self.bridge = CvBridge()
        self.kernel = np.ones((5, 5), np.uint8)   # für das Aufräumen der Maske

        # Kamerabilder sind Sensordaten -> passendes QoS (sonst kommt evtl. nichts an!)
        self.sub = self.create_subscription(
            Image, "/image_rect", self.bild_callback, qos_profile_sensor_data)
        self.debug_pub = self.create_publisher(Image, "/erkennung/debug", 10)

        self.get_logger().info("Erkennung gestartet, warte auf /image_rect ...")

    def bild_callback(self, msg):
        # ROS-Bild -> OpenCV-Bild (numpy-Array, Farbreihenfolge BGR)
        bild = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        # --- 1. Farbmaske ---------------------------------------------------
        hsv = cv2.cvtColor(bild, cv2.COLOR_BGR2HSV)
        maske1 = cv2.inRange(hsv, self.hsv1_min, self.hsv1_max)
        maske2 = cv2.inRange(hsv, self.hsv2_min, self.hsv2_max)
        maske = cv2.bitwise_or(maske1, maske2)          # beide Rot-Bereiche
        # Aufräumen: kleine Punkte weg (OPEN), kleine Löcher zu (CLOSE)
        maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, self.kernel)
        maske = cv2.morphologyEx(maske, cv2.MORPH_CLOSE, self.kernel)

        # --- 2. Grösstes Objekt finden -------------------------------------
        umrisse, _ = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        groesster = None
        u, v = None, None
        if umrisse:
            kandidat = max(umrisse, key=cv2.contourArea)
            if cv2.contourArea(kandidat) >= self.min_flaeche:
                groesster = kandidat

        # --- 3. Mittelpunkt (u, v) in Pixeln ---------------------------------
        if groesster is not None:
            m = cv2.moments(groesster)
            if m["m00"] > 0:                     # Fläche 0 -> Division durch 0 vermeiden
                u = m["m10"] / m["m00"]
                v = m["m01"] / m["m00"]

        # --- Log + Debug-Bild ------------------------------------------------
        if u is not None:
            self.get_logger().info(
                f"Objekt bei Pixel u={u:.0f}, v={v:.0f} (Fläche {cv2.contourArea(groesster):.0f} px)",
                throttle_duration_sec=1.0)
            cv2.drawContours(bild, [groesster], -1, (0, 255, 0), 2)
            cv2.circle(bild, (int(u), int(v)), 5, (0, 0, 255), -1)
        else:
            self.get_logger().info("Kein Objekt gefunden", throttle_duration_sec=2.0)

        if self.debug_modus == "maske":
            debug = self.bridge.cv2_to_imgmsg(maske, encoding="mono8")
        else:
            debug = self.bridge.cv2_to_imgmsg(bild, encoding="bgr8")
        debug.header = msg.header
        self.debug_pub.publish(debug)


def main(args=None):
    rclpy.init(args=args)
    node = Erkennung()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
