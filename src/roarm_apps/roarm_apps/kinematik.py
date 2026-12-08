"""Eigene Kinematik fuer den RoArm-M3-Pro (gleiche Formeln wie sicherheit.h).

Koordinaten wie die Firmware (T:104 / T:1051): mm, Nullpunkt = Drehachse des
Sockels auf Hoehe der Schulterachse, +x nach vorne, +y nach links, z nach oben.
Winkel in rad wie im URDF bzw. in /joint_states (Basis, Schulter, Ellbogen, Handgelenk).

fk(b, s, e, w)        -> Greiferspitze (x, y, z)
ik_von_oben(x, y, z)  -> Gelenke (b, s, e, w), damit die Spitze bei (x, y, z) ist
                         und der Greifer SENKRECHT NACH UNTEN zeigt.
"""
import math

L2 = math.hypot(236.82, 30.0)        # Schulter -> Ellbogen (RoArm-M3_config.h)
T2 = math.atan2(30.0, 236.82)
L3 = 144.49                          # Ellbogen -> Handgelenk
LE = math.hypot(171.67, 13.69)       # Handgelenk -> Greiferspitze
TE = math.atan2(13.69, 171.67)

GRENZEN = {   # rad, wie LIMITS im Treiber
    "b": (-3.1416, 3.1416),
    "s": (-1.5708, 1.5708),
    "e": (-0.79, 2.95),
    "w": (-1.5708, 1.5708),
}


def fk(b, s, e, w):
    """Vorwaertskinematik: Gelenke -> Greiferspitze in mm (wie sicherheitPruefeWinkel)."""
    w1 = math.pi / 2 - (s + T2)
    r1, z1 = L2 * math.cos(w1), L2 * math.sin(w1)
    w2 = math.pi / 2 - (e + s)
    r2, z2 = r1 + L3 * math.cos(w2), z1 + L3 * math.sin(w2)
    w3 = math.pi / 2 - (e + s + w + TE)
    r3, z3 = r2 + LE * math.cos(w3), z2 + LE * math.sin(w3)
    return r3 * math.cos(b), r3 * math.sin(b), z3


def ik_von_oben(x, y, z):
    """Inverse Kinematik mit Greifer senkrecht nach unten.

    Idee (Seitenansicht, r = Abstand von der Drehachse):
      1. Basis b zeigt zum Ziel:            b = atan2(y, x)
      2. Greifer zeigt nach unten -> das Handgelenk liegt genau UEBER der Spitze
         (um die Greiferlaenge versetzt):   r_hg = r + 13.69, z_hg = z + 171.67
      3. Schulter + Ellbogen bilden ein Dreieck bis zum Handgelenk (Kosinussatz)
      4. Handgelenk w so, dass s + e + w = pi (= senkrecht nach unten)
    Wirft ValueError, wenn das Ziel nicht erreichbar ist.
    """
    b = math.atan2(y, x)
    r = math.hypot(x, y)
    rw = r + LE * math.sin(TE)       # Handgelenk-Position
    zw = z + LE * math.cos(TE)
    d2 = rw * rw + zw * zw
    c = (d2 - L2 * L2 - L3 * L3) / (2 * L2 * L3)       # Kosinussatz
    if abs(c) > 1.0:
        raise ValueError(f"Ziel ({x:.0f}, {y:.0f}, {z:.0f}) ist zu weit weg oder zu nah")
    phi = math.acos(c)                                  # Knick im Ellbogen (Ellbogen oben)
    w1 = math.atan2(zw, rw) + math.atan2(L3 * math.sin(phi), L2 + L3 * math.cos(phi))
    s = math.pi / 2 - T2 - w1
    e = phi + T2
    w = math.pi - s - e
    for name, wert in (("b", b), ("s", s), ("e", e), ("w", w)):
        lo, hi = GRENZEN[name]
        if not lo <= wert <= hi:
            raise ValueError(f"Ziel ({x:.0f}, {y:.0f}, {z:.0f}): Gelenk {name} = {wert:.2f} rad "
                             f"ausserhalb [{lo}, {hi}]")
    return b, s, e, w
