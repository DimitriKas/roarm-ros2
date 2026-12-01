#!/usr/bin/env python3
"""
Misst, wo die Kamera WIRKLICH haengt (Position + Drehung relativ zum Arm).

Idee:
  1. Schachbrett liegt flach auf der Platte. Die Kamera sieht es
     -> OpenCV rechnet aus, wo das Brett relativ zur KAMERA liegt (solvePnP).
  2. Du misst mit der Greiferspitze zwei Ecken des Bretts
     -> wir wissen, wo das Brett relativ zum ARM liegt.
  3. Beides kombiniert: wo die Kamera relativ zum Arm haengt.
     Das Ergebnis sind die Zahlen fuer world_to_camera in der xacro.

Aufruf:
  Phase 1 (Ecken anzeigen):   python3 kamera_position.py
  Phase 2 (ausrechnen):       python3 kamera_position.py --a X Y --b X Y
     X Y = x und y in mm aus der Web-Oberflaeche (T:1051), Greiferspitze
           genau ueber Ecke A (rot) bzw. Ecke B (blau).
"""
import argparse
import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

ECKEN = (8, 6)       # innere Ecken des Schachbretts
FELD = 0.025         # Feldgroesse in m (nachgemessen?)
PLATTE_Z = 0.016       # Hoehe der Platte im world-System (m)
N_BILDER = 30        # ueber so viele Bilder mitteln

# Drehung camera_link -> camera_optical_frame (wie in der xacro: rpy -pi/2 0 -pi/2)


def rpy_zu_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx          # URDF-Reihenfolge


def matrix_zu_rpy(R):
    p = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(p)) > 1e-6:
        r = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(R[1, 0], R[0, 0])
    else:                         # Kardan-Sperre (Pitch = +-90°): Roll in Yaw stecken
        r = 0.0
        y = math.atan2(-R[0, 1], R[1, 1])
    return r, p, y


R_LINK_OPT = rpy_zu_matrix(-math.pi / 2, 0, -math.pi / 2)


def bild_zu_grau(msg):
    daten = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ("rgb8", "bgr8"):
        bild = daten.reshape(msg.height, msg.width, 3)
        code = cv2.COLOR_RGB2GRAY if msg.encoding == "rgb8" else cv2.COLOR_BGR2GRAY
        return cv2.cvtColor(bild, code), bild if msg.encoding == "bgr8" else cv2.cvtColor(bild, cv2.COLOR_RGB2BGR)
    if msg.encoding == "mono8":
        bild = daten.reshape(msg.height, msg.width)
        return bild, cv2.cvtColor(bild, cv2.COLOR_GRAY2BGR)
    if msg.encoding in ("yuv422_yuy2", "yuyv"):
        bild = daten.reshape(msg.height, msg.width, 2)
        bgr = cv2.cvtColor(bild, cv2.COLOR_YUV2BGR_YUY2)
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), bgr
    raise ValueError(f"Unbekanntes Bildformat: {msg.encoding}")


class KameraPosition(Node):
    def __init__(self, a, b):
        super().__init__("kamera_position")
        self.a, self.b = a, b
        self.K = self.D = None
        self.messungen = []
        self.create_subscription(CameraInfo, "/camera_info", self.info_cb, 1)
        self.create_subscription(Image, "/image_raw", self.bild_cb, 1)
        self.objekt = np.array([[(i % ECKEN[0]) * FELD, (i // ECKEN[0]) * FELD, 0.0]
                                for i in range(ECKEN[0] * ECKEN[1])], dtype=np.float64)
        self.fertig = False

    def info_cb(self, msg):
        self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.D = np.array(msg.d, dtype=np.float64)

    def bild_cb(self, msg):
        if self.K is None or self.fertig:
            return
        grau, farbe = bild_zu_grau(msg)
        ok, ecken = cv2.findChessboardCorners(grau, ECKEN)
        if ok:
            ecken = cv2.cornerSubPix(grau, ecken, (5, 5), (-1, -1),
                                     (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
            cv2.drawChessboardCorners(farbe, ECKEN, ecken, ok)
            a = tuple(int(v) for v in ecken[0][0])
            b = tuple(int(v) for v in ecken[ECKEN[0] - 1][0])
            cv2.circle(farbe, a, 14, (0, 0, 255), 3)
            cv2.putText(farbe, "A", (a[0] + 12, a[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)
            cv2.circle(farbe, b, 14, (255, 0, 0), 3)
            cv2.putText(farbe, "B", (b[0] + 12, b[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 0, 0), 2)
            if self.a is not None:
                ok2, rvec, tvec = cv2.solvePnP(self.objekt, ecken, self.K, self.D)
                if ok2:
                    self.messungen.append((rvec.ravel(), tvec.ravel()))
                    cv2.putText(farbe, f"Messung {len(self.messungen)}/{N_BILDER}", (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        else:
            cv2.putText(farbe, "Schachbrett nicht gefunden", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.imshow("Kamera-Position (q = beenden)", farbe)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            self.fertig = True
        if self.a is not None and len(self.messungen) >= N_BILDER:
            self.rechne()
            self.fertig = True

    def rechne(self):
        rvec = np.mean([m[0] for m in self.messungen], axis=0)
        tvec = np.mean([m[1] for m in self.messungen], axis=0)
        R_cam_brett, _ = cv2.Rodrigues(rvec)          # Brett im Kamera-System

        # Brett im world-System aus den zwei gemessenen Ecken
        A = np.array([self.a[0] / 1000, self.a[1] / 1000, PLATTE_Z])
        B = np.array([self.b[0] / 1000, self.b[1] / 1000, PLATTE_Z])
        x = B - A
        laenge = np.linalg.norm(x)
        x /= laenge
        # zeigt die Brett-z-Achse zur Kamera (nach oben) oder in die Platte?
        z_cam = R_cam_brett[:, 2]
        nach_oben = z_cam @ (-tvec) > 0
        z = np.array([0, 0, 1.0]) if nach_oben else np.array([0, 0, -1.0])
        y = np.cross(z, x)
        R_world_brett = np.column_stack([x, y, z])

        R_world_opt = R_world_brett @ R_cam_brett.T
        p_world_opt = A - R_world_opt @ tvec
        R_world_link = R_world_opt @ R_LINK_OPT.T
        r, p, yaw = matrix_zu_rpy(R_world_link)

        soll = FELD * (ECKEN[0] - 1)
        print("\n================ ERGEBNIS ================")
        print(f"Abstand A-B gemessen: {laenge * 1000:.1f} mm (Soll {soll * 1000:.1f} mm)"
              + ("  -> OK" if abs(laenge - soll) < 0.006 else "  -> UNGENAU, Ecken nochmals messen!"))
        print(f"Kamera-Hoehe ueber Platte: {(p_world_opt[2] - PLATTE_Z) * 100:.1f} cm")
        print("\nIn roarm_workcell.urdf.xacro eintragen:")
        print(f'  <xacro:property name="cam_x"   value="{p_world_opt[0]:.3f}"/>')
        print(f'  <xacro:property name="cam_y"   value="{p_world_opt[1]:.3f}"/>')
        print(f'  <xacro:property name="cam_z"   value="{p_world_opt[2]:.3f}"/>')
        print(f'  und bei world_to_camera:  rpy="{r:.4f} {p:.4f} {yaw:.4f}"')
        print("==========================================\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--a", type=float, nargs=2, metavar=("X", "Y"), help="Ecke A in mm")
    parser.add_argument("--b", type=float, nargs=2, metavar=("X", "Y"), help="Ecke B in mm")
    args = parser.parse_args()
    if (args.a is None) != (args.b is None):
        parser.error("--a und --b immer zusammen angeben")
    rclpy.init()
    node = KameraPosition(args.a, args.b)
    if args.a is None:
        print("Phase 1: Rote Ecke = A, blaue Ecke = B. Diese zwei Ecken mit der Greiferspitze messen.")
    else:
        print(f"Phase 2: messe {N_BILDER} Bilder ... Arm darf das Brett NICHT verdecken!")
    try:
        while rclpy.ok() and not node.fertig:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
