"""Greif-Node (Version 2): greift den Wuerfel ueber den EIGENEN Treiber.

Statt T:104 (Firmware-Kinematik, unklar und zu schnell) rechnen wir die Gelenke
selbst aus (kinematik.py, gleiche Formeln wie sicherheit.h) und schicken sie als
FollowJointTrajectory an den Treiber. Vorteile:
  - Tempo bestimmen WIR (max_rad_s), der Treiber begrenzt zusaetzlich
  - Der Treiber prueft die ganze Bahn gegen die Box, der ESP nochmals
  - Senkrecht runter/hoch als gerade Linie (viele kleine Zwischenpunkte)
  - Die Roll-Achse bleibt, wo sie ist (schont die Kabel)

Services (ros2 service call /name std_srvs/srv/Trigger):
  /zeigen   Greifer auf, ueber den Wuerfel fahren
  /greifen  ganzer Ablauf bis zur Ablage
  /home     zurueck in die home-Pose
"""
import math
import statistics
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PointStamped
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from roarm_apps.kinematik import fk, ik_von_oben

ARM = ["base_link_to_link1", "link1_to_link2", "link2_to_link3", "link3_to_link4", "link4_to_link5"]
GREIFER = "link5_to_gripper_link"
SCHULTER_Z = 122.1   # mm: Firmware-z = world-z * 1000 - 122.1


def dauer(sekunden):
    return Duration(sec=int(sekunden), nanosec=int((sekunden % 1) * 1e9))


class Greifen(Node):
    def __init__(self):
        super().__init__("greifen")
        p = self.declare_parameter
        self.max_rad_s = p("max_rad_s", 0.4).value      # Gelenk-Tempo (0.4 rad/s ~ 23 Grad/s)
        self.mm_s = p("mm_s", 25.0).value               # Tempo senkrecht runter/hoch
        self.ueber = p("ueber_mm", 50.0).value          # so hoch ueber dem Wuerfel anfahren
        self.greifer_auf = p("greifer_auf", 1.3).value  # URDF: 1.5 = ganz offen
        self.greifer_zu = p("greifer_zu", 0.25).value   # URDF: 0 = ganz zu (Wuerfel dazwischen)
        self.ablage = (p("ablage_x", 180.0).value, p("ablage_y", 180.0).value, p("ablage_z", -20.0).value)

        gruppe = ReentrantCallbackGroup()
        self.gelenke = None
        self.punkte = []
        self.create_subscription(JointState, "/joint_states", self.js_callback, 10, callback_group=gruppe)
        self.create_subscription(PointStamped, "/wuerfel/punkt", self.punkt_callback, 10, callback_group=gruppe)
        self.arm = ActionClient(self, FollowJointTrajectory, "arm_controller/follow_joint_trajectory",
                                callback_group=gruppe)
        self.hand = ActionClient(self, FollowJointTrajectory, "gripper_controller/follow_joint_trajectory",
                                 callback_group=gruppe)
        self.create_service(Trigger, "/zeigen", self.zeigen_cb, callback_group=gruppe)
        self.create_service(Trigger, "/greifen", self.greifen_cb, callback_group=gruppe)
        self.create_service(Trigger, "/home", self.home_cb, callback_group=gruppe)
        self.get_logger().info("Greifen v2 bereit: /zeigen, /greifen, /home")

    # ---------- Eingaenge ----------
    def js_callback(self, msg):
        self.gelenke = dict(zip(msg.name, msg.position))

    def punkt_callback(self, msg):
        if msg.header.frame_id != "world":
            return
        jetzt = time.monotonic()
        self.punkte.append((jetzt, msg.point.x * 1000, msg.point.y * 1000,
                            msg.point.z * 1000 - SCHULTER_Z))
        self.punkte = [pk for pk in self.punkte if jetzt - pk[0] < 2.0][-20:]

    def wuerfel(self):
        if len(self.punkte) < 5:
            return None
        return tuple(statistics.median(pk[i] for pk in self.punkte) for i in (1, 2, 3))

    def spitze_jetzt(self):
        g = self.gelenke
        return fk(g[ARM[0]], g[ARM[1]], g[ARM[2]], g[ARM[3]])

    # ---------- Action an den Treiber schicken und warten ----------
    def schicke(self, client, namen, punkte, zeiten, timeout=60.0):
        if not client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError("Treiber-Action nicht erreichbar (laeuft view_real?)")
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = namen
        for pos, t in zip(punkte, zeiten):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in pos]
            pt.time_from_start = dauer(t)
            goal.trajectory.points.append(pt)
        f = client.send_goal_async(goal)
        ende = time.monotonic() + timeout
        while not f.done():
            if time.monotonic() > ende:
                raise RuntimeError("Keine Antwort vom Treiber")
            time.sleep(0.05)
        handle = f.result()
        if not handle.accepted:
            raise RuntimeError("Treiber hat die Bahn ABGELEHNT (Box?) - siehe Log des Treibers")
        r = handle.get_result_async()
        while not r.done():
            if time.monotonic() > ende:
                raise RuntimeError("Bewegung dauert zu lange")
            time.sleep(0.05)
        if r.result().result.error_code != 0:
            raise RuntimeError(f"Bewegung nicht fertig: {r.result().result.error_string}")

    def arm_zu_gelenken(self, ziel):
        """Gelenk-Bewegung (b, s, e, w) mit begrenztem Tempo, Roll bleibt."""
        roll = self.gelenke[ARM[4]]
        jetzt = [self.gelenke[n] for n in ARM[:4]]
        weg = max(abs(a - b) for a, b in zip(ziel, jetzt))
        t = max(weg / self.max_rad_s, 1.0)
        self.schicke(self.arm, ARM, [list(ziel) + [roll]], [t])

    def arm_zu_punkt(self, x, y, z):
        self.arm_zu_gelenken(ik_von_oben(x, y, z))

    def arm_gerade(self, start, ziel, schritt_mm=8.0):
        """Gerade Linie (z. B. senkrecht runter), Greifer bleibt senkrecht."""
        roll = self.gelenke[ARM[4]]
        laenge = math.dist(start, ziel)
        n = max(2, int(laenge / schritt_mm))
        punkte, zeiten = [], []
        for i in range(1, n + 1):
            p = [a + (b - a) * i / n for a, b in zip(start, ziel)]
            punkte.append(list(ik_von_oben(*p)) + [roll])
            zeiten.append(laenge * i / n / self.mm_s)
        self.schicke(self.arm, ARM, punkte, zeiten)

    def greifer(self, wert):
        self.schicke(self.hand, [GREIFER], [[wert]], [1.5])

    # ---------- Services ----------
    def bereit(self, response):
        if self.gelenke is None:
            response.success, response.message = False, "Noch keine /joint_states"
            return False
        if self.wuerfel() is None:
            response.success, response.message = False, "Kein Wuerfel gesehen (laeuft die Erkennung?)"
            return False
        return True

    def zeigen_cb(self, request, response):
        if not self.bereit(response):
            return response
        x, y, z = self.wuerfel()
        try:
            self.greifer(self.greifer_auf)
            self.arm_zu_punkt(x, y, z + self.ueber)
            response.success = True
            response.message = f"Ueber dem Wuerfel: x={x:.0f} y={y:.0f} z={z + self.ueber:.0f} mm"
        except (RuntimeError, ValueError) as fehler:
            response.success, response.message = False, str(fehler)
        return response

    def greifen_cb(self, request, response):
        if not self.bereit(response):
            return response
        x, y, z = self.wuerfel()
        ax, ay, az = self.ablage
        log = self.get_logger().info
        try:
            # vorher alles durchrechnen: wenn ein Punkt nicht geht, gar nicht erst losfahren
            for punkt in [(x, y, z), (x, y, z + self.ueber), (ax, ay, az), (ax, ay, az + self.ueber)]:
                ik_von_oben(*punkt)
            log(f"1/8 Greifer auf, ueber den Wuerfel (x={x:.0f} y={y:.0f} z={z:.0f})")
            self.greifer(self.greifer_auf)
            self.arm_zu_punkt(x, y, z + self.ueber)
            log("2/8 senkrecht runter")
            self.arm_gerade((x, y, z + self.ueber), (x, y, z))
            log("3/8 Greifer zu")
            self.greifer(self.greifer_zu)
            log("4/8 senkrecht hoch")
            self.arm_gerade((x, y, z), (x, y, z + self.ueber))
            log("5/8 ueber die Ablage")
            self.arm_zu_punkt(ax, ay, az + self.ueber)
            log("6/8 runter")
            self.arm_gerade((ax, ay, az + self.ueber), (ax, ay, az))
            log("7/8 loslassen")
            self.greifer(self.greifer_auf)
            log("8/8 hoch")
            self.arm_gerade((ax, ay, az), (ax, ay, az + self.ueber))
            response.success, response.message = True, "Gegriffen und abgelegt"
        except (RuntimeError, ValueError) as fehler:
            self.get_logger().error(str(fehler))
            response.success, response.message = False, str(fehler)
        return response

    def home_cb(self, request, response):
        if self.gelenke is None:
            response.success, response.message = False, "Noch keine /joint_states"
            return response
        try:
            self.arm_zu_gelenken((0.0, 0.0, 1.5708, 0.0))
            response.success, response.message = True, "home"
        except RuntimeError as fehler:
            response.success, response.message = False, str(fehler)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Greifen()
    executor = MultiThreadedExecutor()   # Services warten, waehrend Topics weiterlaufen
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
