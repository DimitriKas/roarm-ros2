"""Erkennungs-Node: findet ein farbiges Objekt und berechnet seine 3D-Position.

Schritt B: Bild -> Farbmaske -> Mittelpunkt in Pixeln (u, v)
Schritt C: Pixel -> Strahl aus der Kamera -> mit tf2 nach "world" drehen
           -> Schnitt mit der Hoehe "objekt_z" -> 3D-Punkt
Schritt D: Plausibel? Mehrere rote Flaechen werden der Groesse nach geprueft.
           Genommen wird die groesste, die IN der Arbeitsbox liegt und nicht
           direkt am Sockel (dort ist der Arm selbst: LED, Kabel).
Ausgabe:   /wuerfel/punkt  (geometry_msgs/PointStamped, frame "world")
           /wuerfel/marker (visualization_msgs/Marker, fuer RViz)
           /erkennung/debug (Bild mit Umriss)
"""
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

SCHULTER_Z = 122.1   # mm: Schulterachse ueber "world" (Firmware-z = world-z*1000 - 122.1)


def quat_zu_matrix(x, y, z, w):
    """Quaternion -> 3x3-Rotationsmatrix (Spalten = Achsen des Kind-Frames)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class Erkennung(Node):
    def __init__(self):
        super().__init__("erkennung")

        # Rot liegt in HSV an BEIDEN Enden der Farbskala (H 0-179 in OpenCV)
        self.hsv1_min = np.array(self.declare_parameter("hsv1_min", [0, 60, 70]).value, dtype=np.uint8)
        self.hsv1_max = np.array(self.declare_parameter("hsv1_max", [10, 255, 255]).value, dtype=np.uint8)
        self.hsv2_min = np.array(self.declare_parameter("hsv2_min", [170, 60, 70]).value, dtype=np.uint8)
        self.hsv2_max = np.array(self.declare_parameter("hsv2_max", [179, 255, 255]).value, dtype=np.uint8)
        self.min_flaeche = self.declare_parameter("min_flaeche", 300).value
        self.debug_modus = self.declare_parameter("debug_modus", "bild").value
        # Schritt C: Hoehe (world, Meter), auf der der Strahl geschnitten wird.
        # = Hoehe der WUERFEL-MITTE (Platte/Podest + halbe Wuerfelhoehe).
        # Platte liegt bei ca. 0.016 m. Beispiel: Podest 5 cm + Wuerfel 3 cm -> 0.016+0.05+0.015 = 0.081
        # Aktuell: Podest 6.3 cm + Wuerfel 2 cm -> 0.016 + 0.063 + 0.010 = 0.089
        self.objekt_z = self.declare_parameter("objekt_z", 0.089).value
        self.ziel_frame = self.declare_parameter("ziel_frame", "world").value
        # Schritt D: gueltiger Bereich in Firmware-mm (wie die Box im Treiber)
        self.min_abstand_mm = self.declare_parameter("min_abstand_mm", 120.0).value

        self.bridge = CvBridge()
        self.kernel = np.ones((5, 5), np.uint8)
        self.P = None   # Projektionsmatrix des ENTZERRTEN Bildes (aus camera_info)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(CameraInfo, "/camera_info", self.info_callback, qos_profile_sensor_data)
        self.create_subscription(Image, "/image_rect", self.bild_callback, qos_profile_sensor_data)
        self.debug_pub = self.create_publisher(Image, "/erkennung/debug", 10)
        self.punkt_pub = self.create_publisher(PointStamped, "/wuerfel/punkt", 10)
        self.marker_pub = self.create_publisher(Marker, "/wuerfel/marker", 10)

        self.get_logger().info(f"Erkennung gestartet (objekt_z = {self.objekt_z:.3f} m), warte auf /image_rect ...")

    def info_callback(self, msg):
        # Fuer /image_rect gilt P (nicht K): fx = P[0], cx = P[2], fy = P[5], cy = P[6]
        if msg.p[0] > 0:
            self.P = msg.p

    def bild_callback(self, msg):
        bild = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

        # --- 1. Farbmaske ---------------------------------------------------
        hsv = cv2.cvtColor(bild, cv2.COLOR_BGR2HSV)
        maske = cv2.bitwise_or(cv2.inRange(hsv, self.hsv1_min, self.hsv1_max),
                               cv2.inRange(hsv, self.hsv2_min, self.hsv2_max))
        maske = cv2.morphologyEx(maske, cv2.MORPH_OPEN, self.kernel)
        maske = cv2.morphologyEx(maske, cv2.MORPH_CLOSE, self.kernel)

        # --- 2. Kandidaten: alle roten Flaechen, die gross genug sind, groesste zuerst
        umrisse, _ = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        kandidaten = sorted((k for k in umrisse if cv2.contourArea(k) >= self.min_flaeche),
                            key=cv2.contourArea, reverse=True)

        # --- 3./4. Fuer jeden Kandidaten: Pixel -> 3D -> plausibel? ------------
        gefunden = False
        for k in kandidaten:
            m = cv2.moments(k)
            if m["m00"] <= 0:
                continue
            u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]
            punkt = self.pixel_zu_world(u, v, msg.header.frame_id)
            if punkt is None:
                continue
            x, y, z = punkt
            grund = self.unplausibel(x * 1000, y * 1000)
            if grund:
                # Grau umranden = gesehen, aber verworfen
                cv2.drawContours(bild, [k], -1, (160, 160, 160), 2)
                self.get_logger().info(
                    f"Ignoriert: Pixel ({u:.0f}, {v:.0f}) -> Firmware x={x * 1000:.0f} y={y * 1000:.0f} mm "
                    f"({grund})", throttle_duration_sec=2.0)
                continue
            # Gruen = das ist unser Wuerfel
            cv2.drawContours(bild, [k], -1, (0, 255, 0), 2)
            cv2.circle(bild, (int(u), int(v)), 5, (0, 0, 255), -1)
            self.veroeffentlichen(x, y, z, msg.header.stamp)
            # Zum Vergleich mit dem ESP (Web-Oberflaeche / T:1051): Firmware-mm
            self.get_logger().info(
                f"Wuerfel: Pixel ({u:.0f}, {v:.0f}) -> world x={x:.3f} y={y:.3f} z={z:.3f} m"
                f" | Firmware x={x * 1000:.0f} y={y * 1000:.0f} z={z * 1000 - SCHULTER_Z:.0f} mm",
                throttle_duration_sec=1.0)
            gefunden = True
            break
        if not gefunden:
            self.get_logger().info("Kein (gueltiges) Objekt gefunden", throttle_duration_sec=2.0)

        if self.debug_modus == "maske":
            debug = self.bridge.cv2_to_imgmsg(maske, encoding="mono8")
        else:
            debug = self.bridge.cv2_to_imgmsg(bild, encoding="bgr8")
        debug.header = msg.header
        self.debug_pub.publish(debug)

    def unplausibel(self, x_mm, y_mm):
        """Leerer String = OK, sonst der Grund, warum der Punkt kein Wuerfel sein kann."""
        if not (-70 <= x_mm <= 470 and abs(y_mm) <= 260):
            return "ausserhalb der Arbeitsbox"
        if math.hypot(x_mm, y_mm) < self.min_abstand_mm:
            return f"naeher als {self.min_abstand_mm:.0f} mm am Sockel = vermutlich der Arm selbst"
        return ""

    def pixel_zu_world(self, u, v, kamera_frame):
        """Strahl durch das Pixel, mit tf2 nach world, Schnitt mit z = objekt_z."""
        if self.P is None:
            self.get_logger().warn("Noch keine camera_info", throttle_duration_sec=2.0)
            return None
        fx, cx, fy, cy = self.P[0], self.P[2], self.P[5], self.P[6]
        # a) Richtung im Kamera-Frame (optical: z = Blickrichtung, x rechts, y unten)
        d_kamera = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
        # b) Wo steht die Kamera in world, wie ist sie gedreht?
        try:
            tf = self.tf_buffer.lookup_transform(self.ziel_frame, kamera_frame, Time())
        except Exception as fehler:   # noqa: BLE001  (tf2 hat mehrere Fehlertypen)
            self.get_logger().warn(f"tf2: {fehler}", throttle_duration_sec=2.0)
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        ursprung = np.array([t.x, t.y, t.z])
        d_world = quat_zu_matrix(q.x, q.y, q.z, q.w) @ d_kamera
        # c) Strahl ursprung + s * d_world trifft die Ebene z = objekt_z
        if abs(d_world[2]) < 1e-6:
            return None
        s = (self.objekt_z - ursprung[2]) / d_world[2]
        if s <= 0 or math.isnan(s):
            return None
        p = ursprung + s * d_world
        return float(p[0]), float(p[1]), float(p[2])

    def veroeffentlichen(self, x, y, z, stamp):
        pkt = PointStamped()
        pkt.header.stamp = stamp
        pkt.header.frame_id = self.ziel_frame
        pkt.point.x, pkt.point.y, pkt.point.z = x, y, z
        self.punkt_pub.publish(pkt)

        mk = Marker()
        mk.header = pkt.header
        mk.ns, mk.id, mk.type, mk.action = "wuerfel", 0, Marker.CUBE, Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = x, y, z
        mk.pose.orientation.w = 1.0
        mk.scale.x = mk.scale.y = mk.scale.z = 0.03
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.1, 0.1, 0.9
        mk.lifetime.nanosec = 500_000_000   # verschwindet, wenn der Wuerfel weg ist
        self.marker_pub.publish(mk)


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
