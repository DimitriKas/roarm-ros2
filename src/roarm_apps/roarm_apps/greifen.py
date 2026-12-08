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
  /parken   Greifer zu, Arm in die Parkpose

TCP-Versatz (neu): Die Kinematik rechnet mit der Spitze der FESTEN Backe.
Damit der Wuerfel ZWISCHEN den Backen liegt, schieben wir das Ziel der festen
Backe um versatz_radial_mm (vom Sockel weg = +) und versatz_seitlich_mm
(links = +, vom Sockel aus nach aussen geschaut) neben den Wuerfel.
Alle Parameter werden bei JEDEM Aufruf neu gelesen, also live aenderbar:
  ros2 param set /greifen versatz_seitlich_mm 15.0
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
PARKPOSE = (1.3, -0.2, 2.5, 0.8)      # b, s, e, w: Arm zur Seite, Kamera sieht frei
HOMEPOSE = (0.0, 0.0, 1.5708, 0.0)
SCHULTER_Z = 122.1   # mm: Firmware-z = world-z * 1000 - 122.1


def dauer(sekunden):
    return Duration(sec=int(sekunden), nanosec=int((sekunden % 1) * 1e9))


class Greifen(Node):
    def __init__(self):
        super().__init__("greifen")
        p = self.declare_parameter
        p("max_rad_s", 0.4)              # Gelenk-Tempo (0.4 rad/s ~ 23 Grad/s)
        p("mm_s", 25.0)                  # Tempo senkrecht runter/hoch
        p("ueber_mm", 30.0)              # so hoch ueber dem Wuerfel anfahren (50 war zu hoch fuer weite Ziele)
        p("greifer_auf", 1.3)            # URDF: 1.5 = ganz offen
        p("greifer_zu", 0.25)            # URDF: 0 = ganz zu (Wuerfel dazwischen)
        p("ablage_x", 180.0)
        p("ablage_y", 180.0)
        p("ablage_z", -20.0)
        p("versatz_radial_mm", 0.0)      # TCP-Versatz: + = feste Backe weiter vom Sockel weg
        p("versatz_seitlich_mm", 15.0)   # TCP-Versatz: + = feste Backe nach links (15 mm eingemessen am 8.12.)
        p("danach", "parken")            # nach dem Ablegen: "parken", "home" oder "nichts"
        p("leer_toleranz", -1)         # Greifer naeher als das an "ganz zu" = nichts gegriffen
        p("min_abstand_mm", 120.0)       # naeher am Sockel = das ist der Arm selbst (LED, Kabel), nicht der Wuerfel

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
        self.create_service(Trigger, "/parken", self.parken_cb, callback_group=gruppe)
        self.get_logger().info("Greifen v3 bereit: /zeigen, /greifen, /home, /parken")

    # Parameter bei jedem Zugriff frisch lesen -> "ros2 param set" wirkt sofort
    def par(self, name):
        return self.get_parameter(name).value

    @property
    def max_rad_s(self):
        return self.par("max_rad_s")

    @property
    def mm_s(self):
        return self.par("mm_s")

    @property
    def ueber(self):
        return self.par("ueber_mm")

    @property
    def greifer_auf(self):
        return self.par("greifer_auf")

    @property
    def greifer_zu(self):
        return self.par("greifer_zu")

    @property
    def ablage(self):
        return (self.par("ablage_x"), self.par("ablage_y"), self.par("ablage_z"))

    def tcp_ziel(self, x, y):
        """Wo die FESTE Backe hin muss, damit der Wuerfel zwischen den Backen liegt.

        radial  = Richtung vom Sockel zum Wuerfel        (cos b, sin b)
        seitlich = 90 Grad dazu, nach links               (-sin b, cos b)
        So stimmt der Versatz fuer JEDE Wuerfelposition, weil er sich mit der
        Basis mitdreht (solange die Roll-Achse gleich bleibt).
        """
        b = math.atan2(y, x)
        vr, vs = self.par("versatz_radial_mm"), self.par("versatz_seitlich_mm")
        return (x + vr * math.cos(b) - vs * math.sin(b),
                y + vr * math.sin(b) + vs * math.cos(b))

    # ---------- Eingaenge ----------
    def js_callback(self, msg):
        self.gelenke = dict(zip(msg.name, msg.position))

    def punkt_callback(self, msg):
        if msg.header.frame_id != "world":
            return
        x, y = msg.point.x * 1000, msg.point.y * 1000
        # Nur Objekte IN der Box zaehlen (wie BOX_SPITZE: x -70..470, |y| <= 260).
        # Sonst greift ein roter Stift ausserhalb der Box die Erkennung ab.
        if not (-70 <= x <= 470 and abs(y) <= 260):
            self.get_logger().warn(f"Rotes Objekt ausserhalb der Box ignoriert (x={x:.0f} y={y:.0f})",
                                   throttle_duration_sec=5.0)
            return
        # Zu nah am Sockel: dort steht der Arm selbst (rote LED, Kabel). Das ist kein Wuerfel.
        if math.hypot(x, y) < self.par("min_abstand_mm"):
            self.get_logger().warn(f"Rotes Objekt zu nah am Sockel ignoriert (x={x:.0f} y={y:.0f}) "
                                   "- ist das der Arm selbst?", throttle_duration_sec=5.0)
            return
        self.punkte.append((time.monotonic(), x, y, msg.point.z * 1000 - SCHULTER_Z))
        self.punkte = self.punkte[-20:]

    def wuerfel(self):
        """Median der Punkte der LETZTEN Sekunde. Alte Punkte zaehlen nicht mehr."""
        jetzt = time.monotonic()
        frisch = [pk for pk in self.punkte if jetzt - pk[0] < 1.0]
        if len(frisch) < 5:
            return None
        return tuple(statistics.median(pk[i] for pk in frisch) for i in (1, 2, 3))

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

    def greifer(self, wert, blockieren_ok=False):
        """Greifer auf wert fahren.

        blockieren_ok=True beim ZUMACHEN: Liegt ein Objekt zwischen den Backen,
        kommt der Greifer NIE bis wert (das Objekt ist im Weg). Der Treiber meldet
        dann "nicht erreicht". Das ist hier kein Fehler, sondern genau das Ziel:
        das Objekt wird festgehalten.
        """
        try:
            self.schicke(self.hand, [GREIFER], [[wert]], [1.5])
        except RuntimeError as fehler:
            if blockieren_ok and "nicht erreicht" in str(fehler):
                self.get_logger().info("Greifer blockiert -> Objekt zwischen den Backen (gut so)")
            else:
                raise

    def greifer_jetzt(self):
        return self.gelenke.get(GREIFER) if self.gelenke else None

    # ---------- Services ----------
    def bereit(self, response):
        if self.gelenke is None:
            response.success, response.message = False, "Noch keine /joint_states"
            return False
        if self.wuerfel() is None:
            response.success, response.message = False, "Kein Wuerfel in der letzten Sekunde gesehen (Erkennung? Wuerfel in der Box?)"
            return False
        return True

    def zeigen_cb(self, request, response):
        if not self.bereit(response):
            return response
        wx, wy, z = self.wuerfel()
        x, y = self.tcp_ziel(wx, wy)
        try:
            self.greifer(self.greifer_auf)
            self.arm_zu_punkt(x, y, z + self.ueber)
            response.success = True
            response.message = (f"Wuerfel x={wx:.0f} y={wy:.0f} | feste Backe bei x={x:.0f} y={y:.0f} "
                                f"z={z + self.ueber:.0f} mm")
        except (RuntimeError, ValueError) as fehler:
            response.success, response.message = False, str(fehler)
        return response

    def greifen_cb(self, request, response):
        if not self.bereit(response):
            return response
        wx, wy, z = self.wuerfel()
        x, y = self.tcp_ziel(wx, wy)
        ax, ay, az = self.ablage
        log = self.get_logger().info
        try:
            # vorher alles durchrechnen: wenn ein Punkt nicht geht, gar nicht erst losfahren
            for punkt in [(x, y, z), (x, y, z + self.ueber), (ax, ay, az), (ax, ay, az + self.ueber)]:
                ik_von_oben(*punkt)
            log(f"1/9 Greifer auf, ueber den Wuerfel (Wuerfel x={wx:.0f} y={wy:.0f}, "
                f"feste Backe x={x:.0f} y={y:.0f}, z={z:.0f})")
            self.greifer(self.greifer_auf)
            self.arm_zu_punkt(x, y, z + self.ueber)
            log("2/9 senkrecht runter")
            self.arm_gerade((x, y, z + self.ueber), (x, y, z))
            log("3/9 Greifer zu")
            self.greifer(self.greifer_zu, blockieren_ok=True)
            time.sleep(0.3)
            g = self.greifer_jetzt()
            log(f"    Greifer steht bei {g:.2f} (ganz zu waere {self.greifer_zu:.2f})" if g is not None
                else "    Greiferstellung unbekannt")
            if g is not None and g < self.greifer_zu + self.par("leer_toleranz"):
                # Greifer ist (fast) ganz zu -> da war nichts dazwischen
                self.get_logger().warn("Greifer ganz zu: NICHTS gegriffen. Hoch und parken.")
                self.greifer(self.greifer_auf)
                self.arm_gerade((x, y, z), (x, y, z + self.ueber))
                self.greifer(self.greifer_zu, blockieren_ok=True)
                self.arm_zu_gelenken(PARKPOSE)
                response.success, response.message = False, "Nichts gegriffen (Greifer ganz zu) - Versatz/Hoehe pruefen"
                return response
            log("4/9 senkrecht hoch")
            self.arm_gerade((x, y, z), (x, y, z + self.ueber))
            log("5/9 ueber die Ablage")
            self.arm_zu_punkt(ax, ay, az + self.ueber)
            log("6/9 runter")
            self.arm_gerade((ax, ay, az + self.ueber), (ax, ay, az))
            log("7/9 loslassen")
            self.greifer(self.greifer_auf)
            log("8/9 hoch")
            self.arm_gerade((ax, ay, az), (ax, ay, az + self.ueber))
            danach = self.par("danach")
            if danach == "parken":
                log("9/9 zurueck in die Parkpose (Kamera hat wieder freie Sicht)")
                self.greifer(self.greifer_zu, blockieren_ok=True)
                self.arm_zu_gelenken(PARKPOSE)
            elif danach == "home":
                log("9/9 zurueck in die home-Pose")
                self.arm_zu_gelenken(HOMEPOSE)
            else:
                log("9/9 bleibt stehen")
            response.success, response.message = True, f"Gegriffen, abgelegt, danach: {danach}"
        except (RuntimeError, ValueError) as fehler:
            self.get_logger().error(str(fehler))
            response.success, response.message = False, str(fehler)
        return response

    def home_cb(self, request, response):
        if self.gelenke is None:
            response.success, response.message = False, "Noch keine /joint_states"
            return response
        try:
            self.arm_zu_gelenken(HOMEPOSE)
            response.success, response.message = True, "home"
        except RuntimeError as fehler:
            response.success, response.message = False, str(fehler)
        return response

    def parken_cb(self, request, response):
        if self.gelenke is None:
            response.success, response.message = False, "Noch keine /joint_states"
            return response
        try:
            self.greifer(self.greifer_zu, blockieren_ok=True)
            self.arm_zu_gelenken(PARKPOSE)
            response.success, response.message = True, "geparkt"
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
