import json
import math
import threading
import time

import rclpy
import serial
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

JOINT_KEYS = ["b", "s", "e", "t", "r", "g"]                       # Feedback (T:1051)
CMD_KEYS = ["base", "shoulder", "elbow", "wrist", "roll", "hand"]  # Befehl (T:102)
JOINT_NAMES = ["base_link_to_link1", "link1_to_link2", "link2_to_link3",
               "link3_to_link4", "link4_to_link5", "link5_to_gripper_link"]

# Schicht 2: Grenzen im URDF-System (aus roarm_m3.xacro)
LIMITS = {
    "base_link_to_link1":    (-3.1416, 3.1416),
    "link1_to_link2":        (-1.5708, 1.5708),
    "link2_to_link3":        (-0.79, 2.95),   # ESP: Ellbogen nur bis -0.79
    "link3_to_link4":        (-1.5708, 1.5708),
    "link4_to_link5":        (-3.1416, 3.1416),
    "link5_to_gripper_link": (0.0, 1.5),
}
STEPS_PER_RAD = 4096 / (2 * math.pi)   # Servo: 4096 Schritte pro Umdrehung
TOLERANZ = 0.02   # rad (~1°): Messrauschen soll keine Bewegung blockieren
RESYNC = 0.1      # rad (~6°): grössere Abweichung = Arm wurde von aussen bewegt

# ---------------------------------------------------------------------
# Schicht 3 nachgebaut: dieselbe Box-Pruefung wie sicherheit.h auf dem ESP.
# So lehnt schon der Treiber eine Bahn ab, statt dass der ESP mitten in
# der Bewegung einen Punkt verwirft und der Arm stehen bleibt.
# Masse in mm, Nullpunkt = Drehachse Sockel auf Hoehe der Schulterachse.
# Zahlen MUESSEN zu sicherheit.h passen! (Stand 01.12.: ABSTAND 30, DECKE_SPITZE 80, X_MIN_SPITZE -70)
# ---------------------------------------------------------------------
L2 = math.hypot(236.82, 30.0)        # Schulter -> Ellbogen (RoArm-M3_config.h)
T2 = math.atan2(30.0, 236.82)
L3 = 144.49                          # Ellbogen -> Handgelenk
T3 = 0.0
LE = math.hypot(171.67, 13.69)       # Handgelenk -> Greiferspitze
TE = math.atan2(13.69, 171.67)
PLATTE = -122.6                      # SICHER_Z_PLATTE
BOX_SPITZE = (-70.0, 470.0, 260.0, PLATTE + 50.0, PLATTE + 550.0 - 80.0)   # xmin,xmax,ymax,zmin,zmax
BOX_GELENK = (-70.0, 470.0, 260.0, PLATTE + 20.0, PLATTE + 550.0 - 50.0)
INTERP_SCHRITT = 0.02                # rad: Bahn zwischen den Punkten so fein pruefen


def box_punkte(b, s, e, w):
    """Vorwaertskinematik wie sicherheitPruefeWinkel(): 3 Punkte in mm."""
    w1 = math.pi / 2 - (s + T2)
    r1, z1 = L2 * math.cos(w1), L2 * math.sin(w1)
    w2 = math.pi / 2 - (e + s + T3)
    r2, z2 = r1 + L3 * math.cos(w2), z1 + L3 * math.sin(w2)
    w3 = math.pi / 2 - (e + s + w + TE)
    r3, z3 = r2 + LE * math.cos(w3), z2 + LE * math.sin(w3)
    cb, sb = math.cos(b), math.sin(b)
    return [("Ellbogen", r1 * cb, r1 * sb, z1, BOX_GELENK),
            ("Handgelenk", r2 * cb, r2 * sb, z2, BOX_GELENK),
            ("Greiferspitze", r3 * cb, r3 * sb, z3, BOX_SPITZE)]


def aussen(x, y, z, box):
    """Wie weit liegt ein Punkt ausserhalb? 0 = drinnen (wie sicherAussen)."""
    xmin, xmax, ymax, zmin, zmax = box
    return (max(xmin - x, 0) + max(x - xmax, 0) + max(abs(y) - ymax, 0)
            + max(zmin - z, 0) + max(z - zmax, 0))


def pruefe_box(gelenke):
    """None = alles in der Box, sonst Text mit Grund."""
    for name, x, y, z, box in box_punkte(*(gelenke[n] for n in JOINT_NAMES[:4])):
        if aussen(x, y, z, box) > 0:
            return f"{name} ausserhalb (x={x:.0f} y={y:.0f} z={z:.0f} mm)"
    return None


def verletzung(gelenke):
    return sum(aussen(x, y, z, box)
               for _, x, y, z, box in box_punkte(*(gelenke[n] for n in JOINT_NAMES[:4])))


class RoarmDriver(Node):
    def __init__(self):
        super().__init__("roarm_driver")
        port = self.declare_parameter("port", "/dev/ttyUSB0").value
        baud = self.declare_parameter("baud", 115200).value
        rate = self.declare_parameter("rate_hz", 10.0).value
        self.dry_run = self.declare_parameter("dry_run", True).value
        self.min_spd = self.declare_parameter("min_spd", 20).value
        self.max_spd = self.declare_parameter("max_spd", 400).value   # = SICHER_GELENK_SPEED_MAX
        self.acc = self.declare_parameter("acc", 10).value
        self.send_period = self.declare_parameter("send_period", 0.2).value
        self.goal_tol = self.declare_parameter("goal_tol", 0.05).value        # rad (~3°)
        self.goal_timeout = self.declare_parameter("goal_timeout", 5.0).value  # s

        # Schicht 2: spd/acc nie 0 (= Vollgas!), nie zu hoch
        self.min_spd = max(int(self.min_spd), 10)
        self.max_spd = min(int(self.max_spd), 600)
        self.acc = min(max(int(self.acc), 5), 50)

        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.ser_lock = threading.Lock()   # nur ein Thread gleichzeitig am Port
        time.sleep(2)
        self.latest = None                 # letzte gemessene Winkel (URDF-System)
        self.befohlen = None               # zuletzt befohlene Winkel (URDF-System)
        self.faehrt = False                # läuft gerade eine Trajektorie?
        self.sperre = None                 # letzte Sicherheitsmeldung vom ESP (T:-1)
        self.kinematik_geprueft = False

        self.pub = self.create_publisher(JointState, "joint_states", 10)
        self.timer = self.create_timer(
            1.0 / rate, self.timer_callback,
            callback_group=MutuallyExclusiveCallbackGroup())

        action_group = ReentrantCallbackGroup()
        for name in ["arm_controller", "gripper_controller"]:
            ActionServer(self, FollowJointTrajectory,
                         f"{name}/follow_joint_trajectory",
                         execute_callback=self.execute_trajectory,
                         goal_callback=self.goal_callback,
                         cancel_callback=lambda _: CancelResponse.ACCEPT,
                         callback_group=action_group)

        # Direkte JSON-Befehle (T:104 / T:1041) z. B. vom Greif-Knoten.
        # Gehen durch dieselbe Port-Sperre und denselben Trockenlauf wie alles andere.
        self.create_subscription(String, "roarm/json_befehl", self.json_callback, 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())

        modus = "TROCKENLAUF (sendet nichts)" if self.dry_run else "ECHT (Arm bewegt sich!)"
        self.get_logger().warn(f"Verbunden mit {port} | Modus: {modus} | "
                               f"spd {self.min_spd}-{self.max_spd}, acc {self.acc}")

    # ---------- Lesen ----------
    def lese_position(self):
        with self.ser_lock:
            # Was seit dem letzten Mal angekommen ist, zuerst nach
            # Sicherheitsmeldungen durchsuchen (nicht einfach wegwerfen!)
            while self.ser.in_waiting:
                self.werte_zeile_aus(self.ser.readline())
            self.ser.write((json.dumps({"T": 105}) + "\n").encode())
            for _ in range(10):
                daten = self.werte_zeile_aus(self.ser.readline())
                if daten is not None and daten.get("T") == 1051:
                    return daten
        return None

    def werte_zeile_aus(self, rohzeile):
        zeile = rohzeile.decode(errors="ignore").strip()
        if not zeile:
            return None
        try:
            daten = json.loads(zeile)
        except json.JSONDecodeError:
            return None
        if not isinstance(daten, dict):
            return None
        if daten.get("T") == -1:          # Meldung aus sicherheit.h
            self.sperre = (time.monotonic(), daten.get("sicherheit", "?"))
            self.get_logger().error(f"ESP-Sicherheit: {zeile}")
        return daten

    def timer_callback(self):
        daten = self.lese_position()
        if daten is None:
            self.get_logger().warn("Keine Antwort vom Arm", throttle_duration_sec=2.0)
            return
        positionen = [float(daten[k]) for k in JOINT_KEYS]
        positionen[5] = math.pi - positionen[5]          # Greifer: Firmware -> URDF

        # Messrauschen an den Grenzen glätten, grobe Abweichungen melden
        for i, name in enumerate(JOINT_NAMES):
            lo, hi = LIMITS[name]
            if positionen[i] < lo - TOLERANZ or positionen[i] > hi + TOLERANZ:
                self.get_logger().warn(
                    f"{name}={positionen[i]:.3f} deutlich ausserhalb [{lo}, {hi}]",
                    throttle_duration_sec=5.0)
            positionen[i] = min(max(positionen[i], lo), hi)

        self.latest = dict(zip(JOINT_NAMES, positionen))

        # Einmal pruefen: rechnet unser Nachbau gleich wie der ESP?
        if not self.kinematik_geprueft and all(k in daten for k in ("x", "y", "z")):
            self.kinematik_geprueft = True
            _, x, y, z, _ = box_punkte(*positionen[:4])[2]
            fehler = math.dist((x, y, z), (float(daten["x"]), float(daten["y"]), float(daten["z"])))
            text = (f"Kinematik-Test: Treiber x={x:.0f} y={y:.0f} z={z:.0f} | "
                    f"ESP x={float(daten['x']):.0f} y={float(daten['y']):.0f} "
                    f"z={float(daten['z']):.0f} | Abweichung {fehler:.1f} mm")
            if fehler < 5.0:
                self.get_logger().info(text + " -> OK")
            else:
                self.get_logger().error(text + " -> PASST NICHT, Box-Pruefung unzuverlaessig!")

        # befohlene Werte initialisieren bzw. nach Bewegung von aussen abgleichen
        if self.befohlen is None:
            self.befohlen = dict(self.latest)
        elif not self.faehrt and any(
                abs(self.latest[n] - self.befohlen[n]) > RESYNC for n in JOINT_NAMES):
            self.befohlen = dict(self.latest)
            self.get_logger().info("Arm wurde von aussen bewegt -> Befehlswerte abgeglichen")

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = positionen
        self.pub.publish(msg)

    # ---------- Direkte JSON-Befehle (Greifen mit T:104) ----------
    def json_callback(self, msg):
        try:
            befehl = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error(f"Kein gueltiges JSON: {msg.data}")
            return
        if not isinstance(befehl, dict) or befehl.get("T") not in (104, 1041):
            self.get_logger().error(f"Nur T:104 / T:1041 erlaubt: {msg.data}")
            return
        if self.faehrt:
            self.get_logger().error("Abgelehnt: MoveIt-Bahn laeuft gerade")
            return
        try:
            x, y, z = (float(befehl[k]) for k in ("x", "y", "z"))
        except (KeyError, TypeError, ValueError):
            self.get_logger().error(f"x, y, z fehlen: {msg.data}")
            return
        # Vorab-Pruefung wie sicherheit.h (Greiferspitze in der Box)
        if aussen(x, y, z, BOX_SPITZE) > 0:
            self.get_logger().error(f"Abgelehnt: Ziel ausserhalb der Box (x={x:.0f} y={y:.0f} z={z:.0f} mm)")
            return
        # spd nie 0 (Endlosschleife in der Firmware!), hoechstens 0.25
        spd = float(befehl.get("spd", 0))
        if not 0 < spd <= 0.25:
            befehl["spd"] = 0.1
        text = json.dumps(befehl)
        if self.dry_run:
            self.get_logger().info(f"[TROCKENLAUF] {text}")
            return
        with self.ser_lock:
            self.ser.write((text + "\n").encode())
        self.get_logger().info(f"JSON gesendet: {text}")

    # ---------- Befehle von MoveIt ----------
    def goal_callback(self, goal_request):
        traj = goal_request.trajectory
        if self.latest is None:
            self.get_logger().error("Abgelehnt: noch keine Position vom Arm")
            return GoalResponse.REJECT
        for name in traj.joint_names:
            if name not in LIMITS:
                self.get_logger().error(f"Abgelehnt: unbekanntes Gelenk {name}")
                return GoalResponse.REJECT
        for punkt in traj.points:
            for name, pos in zip(traj.joint_names, punkt.positions):
                lo, hi = LIMITS[name]
                if not (lo - TOLERANZ <= pos <= hi + TOLERANZ):
                    self.get_logger().error(
                        f"Abgelehnt: {name}={pos:.3f} ausserhalb [{lo}, {hi}]")
                    return GoalResponse.REJECT
        # Ganze Bahn (fein interpoliert) gegen die ESP-Box pruefen
        aktuell = dict(self.befohlen or self.latest)
        v_start = verletzung(aktuell)      # > 0: Arm steht schon ausserhalb
        vorher = dict(aktuell)
        for nr, punkt in enumerate(traj.points):
            ziel = dict(vorher)
            ziel.update(zip(traj.joint_names, punkt.positions))
            schritte = max(1, math.ceil(
                max(abs(ziel[n] - vorher[n]) for n in JOINT_NAMES) / INTERP_SCHRITT))
            for k in range(1, schritte + 1):
                zw = {n: vorher[n] + (ziel[n] - vorher[n]) * k / schritte for n in JOINT_NAMES}
                grund = pruefe_box(zw)
                if grund and not verletzung(zw) < v_start:   # Ausweg wie auf dem ESP
                    self.get_logger().error(
                        f"Abgelehnt: Bahn verlaesst die ESP-Box bei Punkt {nr}/{len(traj.points) - 1}: "
                        f"{grund}. Basis={math.degrees(zw[JOINT_NAMES[0]]):.0f}°")
                    return GoalResponse.REJECT
            vorher = ziel
        self.get_logger().info(f"Trajektorie angenommen: {len(traj.points)} Punkte, Box OK")
        return GoalResponse.ACCEPT

    def execute_trajectory(self, goal_handle):
        traj = goal_handle.request.trajectory
        start = time.monotonic()
        self.sperre = None
        self.faehrt = True
        vorher = dict(self.befohlen)
        t_vorher = 0.0
        n = len(traj.points)
        try:
            for i, punkt in enumerate(traj.points):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    self.get_logger().warn("Abgebrochen")
                    return FollowJointTrajectory.Result()

                t = punkt.time_from_start.sec + punkt.time_from_start.nanosec * 1e-9
                if t < 1e-6:
                    continue                  # Startpunkt = Ist-Zustand, nicht schicken
                if i < n - 1 and t - t_vorher < self.send_period:
                    continue                  # nicht jeden Punkt schicken -> ESP schonen

                # warten bis zur Zeit des Punktes, dabei auf Abbruch/Sperre achten
                while time.monotonic() < start + t:
                    fehler = self.pruefe_unterbruch(goal_handle)
                    if fehler is not None:
                        return fehler
                    time.sleep(min(0.05, max(start + t - time.monotonic(), 0)))

                ziel = dict(self.befohlen)    # unbeteiligte Gelenke: BEFOHLENER Wert
                ziel.update(zip(traj.joint_names, punkt.positions))
                self.sende_gelenke(ziel, vorher, max(t - t_vorher, 0.05))
                vorher, t_vorher = ziel, t

            # Warten, bis der echte Arm wirklich angekommen ist
            if not self.dry_run:
                abw = {}
                frist = time.monotonic() + self.goal_timeout
                while time.monotonic() < frist:
                    fehler = self.pruefe_unterbruch(goal_handle)
                    if fehler is not None:
                        return fehler
                    abw = {j: abs(self.latest[j] - vorher[j]) for j in traj.joint_names}
                    if max(abw.values()) < self.goal_tol:
                        break
                    time.sleep(0.05)
                else:
                    schlimmstes = max(abw, key=abw.get)
                    self.get_logger().error(
                        f"Ziel nicht erreicht: {schlimmstes} weicht "
                        f"{abw[schlimmstes]:.3f} rad ({math.degrees(abw[schlimmstes]):.1f}°) ab")
                    goal_handle.abort()
                    result = FollowJointTrajectory.Result()
                    result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                    result.error_string = f"{schlimmstes} nicht erreicht"
                    return result

            goal_handle.succeed()
            result = FollowJointTrajectory.Result()
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            return result
        finally:
            self.faehrt = False

    def pruefe_unterbruch(self, goal_handle):
        """None = weiterfahren, sonst fertiges Result (abgebrochen/gesperrt)."""
        result = FollowJointTrajectory.Result()
        if goal_handle.is_cancel_requested:
            self.stopp()
            goal_handle.canceled()
            self.get_logger().warn("Abgebrochen -> Arm angehalten")
            return result
        if self.sperre is not None:
            self.stopp()
            goal_handle.abort()
            self.get_logger().error(f"ESP hat einen Punkt gesperrt ({self.sperre[1]}) -> Bahn abgebrochen")
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = f"ESP-Sicherheit: {self.sperre[1]}"
            return result
        return None

    def stopp(self):
        """Arm dort anhalten, wo er gerade ist (Ist-Position als neues Ziel)."""
        if self.dry_run or self.latest is None:
            return
        self.sende_gelenke(dict(self.latest), dict(self.latest), 1.0)

    def sende_gelenke(self, ziel, vorher, dt):
        ziel = {n: min(max(v, LIMITS[n][0]), LIMITS[n][1]) for n, v in ziel.items()}

        # Geschwindigkeit passend zum Plan: grösste Winkeländerung / Zeit
        max_delta = max(abs(ziel[n] - vorher[n]) for n in JOINT_NAMES)
        spd = int(max_delta / dt * STEPS_PER_RAD * 1.2)
        if spd > self.max_spd:
            self.get_logger().warn(
                f"Plan verlangt spd {spd}, ESP erlaubt nur {self.max_spd} -> Arm hinkt hinterher "
                f"(Geschwindigkeit in RViz/joint_limits senken)", throttle_duration_sec=5.0)
        spd = min(max(spd, self.min_spd), self.max_spd)   # nie 0, nie zu schnell

        werte = [ziel[n] for n in JOINT_NAMES]
        werte[5] = math.pi - werte[5]                    # Greifer: URDF -> Firmware
        befehl = {"T": 102}
        befehl.update({k: round(v, 4) for k, v in zip(CMD_KEYS, werte)})
        befehl.update({"spd": spd, "acc": self.acc})
        text = json.dumps(befehl)

        if self.dry_run:
            self.get_logger().info(f"[TROCKENLAUF] {text}")
            return
        self.befohlen = dict(ziel)        # merken, was wir befohlen haben
        with self.ser_lock:
            self.ser.write((text + "\n").encode())

    def destroy_node(self):
        self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RoarmDriver()
    executor = MultiThreadedExecutor()    # Lesen und Befehle parallel
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
