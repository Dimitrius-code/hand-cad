"""Konzept C, Phase 2: Handflaeche als echtes Bauteil + Bajonett-Kupplung mit Magneten.

Teile (Druck):
  unterschale  - Handflaechen-Seite bis z = TEIL_Z: Servobetten (8 Finger-Servos stehend, je Finger ein Paar in einer Tasche),
                 Knoechelrippen mit MCP-Stiftloechern, Elektronikfach mit Akku-Schienen, USB-C-Ausschnitt im Boden (Laden im Stehen),
                 Schraubdome M2 (selbstschneidend) und Bajonett-Zapfen (3 Nocken) hinten.
  deckel       - Handruecken ab TEIL_Z: Niederhalter-Rippen auf die Servos (keine Servoschrauben noetig), Panel-Mulde.
  kupplung_arm - bleibt am Arm: Scheibe mit Bajonett-Buchse, 4 x M3 ins Roll-Horn (Koepfe in der Buchse versenkt),
                 Mulde fuer den Kopf der Mittelschraube.
Kaufteile als Platzhalter (MESSEN): Servos, Akku 602030, PCA9685-Platine (eigene, 28 x 18), ESP32-C3 SuperMini, Lader TP4056 USB-C.

Bajonett: Hand steht auf den Fingern, Arm faehrt die Buchse ueber den Zapfen, Roll-Servo dreht um K2["dreh"] -> Nocken
liegen hinter der Nut-Wand. Je 3 Magnete (O5 x 2.5) pro Seite: in Verriegelt-Stellung genau gegenueber (ziehen in die
Raststellung, halten spielfrei). Loesen: zurueckdrehen, Arm zieht ab.

Daumen bleibt in Phase 2 die Phase-0-Form (eigenes Modul mit 2 Servos: Phase 3); sein Gewicht steckt drin (Schaetzung).
Aufruf: python hand_c2.py [zahlen|bild|step] [--schnell]
"""
import math
import sys

import numpy as np
from build123d import Axis, Box, Compound, Cylinder, Polygon, Pos, Rot, export_step, extrude, fillet, offset

import hand_c as c
import hand_c1 as c1

C = c.CC
TEIL_Z = 6.0                                    # Trennebene Unterschale / Deckel
K2 = {"r_zapfen": 12.0, "r_nocke": 15.0, "nocke_b": 7.0, "nocke_x": (4.5, 7.0), "zapfen_x": (4.25, 9.0),
      "buchse_x": (4.0, 9.0), "dreh": 30.0, "magnet": (5.0, 2.5, 0.37), "r_magnet": 17.75, "w_magnet_arm": 60.0, "tasche_tief": 2.7}
PALM_KANTE = {"senk": 9.0, "unten": 6.0, "oben": 10.0}             # Radien: senkrechte Ecken, Boden-, Ruecken-Kante
KLEIN_PLUS = 0.0
WANGE_LUFT = 0.4                                                # Wange etwas dicker als Wand (Rundungen)
BLASE = {"klein": ((34.6, 56.0), (48.0, 2.6), (4.5, 10.0)),       # Ausbuchtung fuer Horn A aussen (Klein- und Daumenseite):
         "zeige": ((38.6, 60.0), (48.0, 2.6), (4.5, 10.0))}       # x Tasche, (Tasche bis |y|, Wand), z Tasche
FENSTER = ((-31.9, -23.9), (-4.2, 7.4))                          # Schlitz im Deckel ueber Kugelkopf B (ragt 0.5 mm heraus): x, y lokal
RIPPE = (((-1.6, 1.6), (0.0, 9.0)), ((-1.6, 2.6), (6.0, 9.0)))    # Niederhalter: x ab hinterem Servo-Ende, y lokal
BOCK_M2 = ((33.0, -5.0), (38.0, -1.0))                        # Daumenbock: 2 x M2x8 von innen durch die Seitenwand (x, z)
SPUR_B = C["breite"] + 1.0                                      # Fingerspur in der Knoechelrippe (Grundglied 16 + 2 x 0.5)
SPUR_OBEN_X = 24.0                                              # Spur oben offen ab x_mcp - 24 (Stangen + Hoerner)
SPUR_BODEN_X = 16.0                                             # im Boden offen ab x_mcp - 16 (Grundglied bei MCP 110)
SPUR_DURCH_X = 12.0                                             # Spur ganz offen ab x_mcp - 12 (Grundglied beim Beugen)
KNOECHEL = (4.0, -3.0)                                          # Rippe ab x_mcp_min - 4, z ab -6
BETT_Z = -8.0                                                   # Oberkante Servobett
DOME = [(22.0, 24.0), (22.0, -24.0), (71.0, 0.0), (71.0, 23.0), (71.0, -23.0)]   # Schraubdome (x, y)
ELEKTRONIK = {                                                  # (x0, x1), (y0, y1), (z0, z1) - MESSEN
    "akku_602030": ((20.0, 40.0), (-13.5, 16.5), (-14.4, -8.4)),
    "pca9685_platine": ((21.0, 39.0), (-13.5, 14.5), (-7.4, -3.4)),
    "esp32_c3": ((21.0, 39.0), (-11.0, 11.5), (-2.4, 2.6)),
    "lader_usb_c": ((22.0, 39.0), (-19.5, -16.5), (-14.4, 1.6)),
}
USB = (30.5, -18.0, 9.6, 3.8)                                    # Ausschnitt im Boden: x, y, Laenge x, Breite y
FUELL = {"schale": 0.9, "kupplung": 0.6, "finger": 0.7}         # Druck-Fuellgrad je Teilart (Annahme bis Slicer)


def _box(x, y, z):
    return Pos((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, (z[0] + z[1]) / 2) * Box(x[1] - x[0], y[1] - y[0], z[1] - z[0])


def _umriss(C):
    x0, x1, yb, z0, z1 = C["palm"]
    yk = yb + KLEIN_PLUS                                        # Kleinfinger-Seite breiter (Horn A des Kleinfingers schwenkt nach aussen)
    return [(x0, -21), (x0 + 16, -yk + 3), (x1 - 16, -yk), (x1, -yk + 6), (x1, yb - 6), (x1 - 16, yb), (x0 + 16, yb - 3), (x0, 21)]


def _koerper(flaeche, z0, z1, r_s, r_u, r_o):
    k = Pos(0, 0, z0) * extrude(flaeche, z1 - z0)
    k = c._fillet(k, r_s, k.edges().filter_by(Axis.Z))
    k = c._fillet(k, r_u, k.edges().filter_by_position(Axis.Z, z0 - 0.01, z0 + 0.01))
    k = c._fillet(k, r_o, k.edges().filter_by_position(Axis.Z, z1 - 0.01, z1 + 0.01))
    return k


def aussen(C=C):
    x0, x1, yb, z0, z1 = C["palm"]
    return _koerper(Polygon(*_umriss(C), align=None), z0, z1, PALM_KANTE["senk"], PALM_KANTE["unten"], PALM_KANTE["oben"])


def innen(C=C):
    x0, x1, yb, z0, z1 = C["palm"]
    w = C["wand"]
    f = offset(Polygon(*_umriss(C), align=None), -w)
    return _koerper(f, z0 + w, z1 - w, PALM_KANTE["senk"] - w, PALM_KANTE["unten"] - w, PALM_KANTE["oben"] - w)


def servo_lagen(C=C):
    """Je Finger 2 Servos: (Name, Mitte x, y, Wellen-x). Welle stehend, Horn auf C['mcp_z'] + zh."""
    s, g = C["servo"], C["gestaenge"]
    out = []
    for f in c.FINGER4:
        y, xm, _ = C["finger"][f]
        for n, st, sy in (("a", g["mcp"], c1.servo_y(f, "mcp")), ("b", g["pip"], c1.servo_y(f, "pip"))):
            out.append((f"servo_{n}_{f}", xm + c1.servo_mitte_x(st), y + sy, xm + st["xs"]))
    return out


def servo_z(C=C):
    horn_z = C["mcp_z"] + C["gestaenge"]["mcp"]["zh"]
    unten = horn_z - C["servo"]["h_welle"]
    return unten, unten + C["servo"]["h_koerper"], horn_z


def servos(C=C):
    s = C["servo"]
    zu, zo, zh = servo_z(C)
    T = {}
    for n, x, y, xw in servo_lagen(C):
        T[n] = _box((x - s["l"] / 2, x + s["l"] / 2), (y - s["b"] / 2, y + s["b"] / 2), (zu, zo)) + \
            _box((xw - 3.0, xw + 3.0), (y - 3.0, y + 3.0), (zo - 0.1, zh - 0.3))          # Dom + Welle bis unter das Horn
    return T


def elektronik():
    return {n: _box(*b) for n, b in ELEKTRONIK.items()}


# ---------------- Bajonett ----------------
def _ring(r_a, r_i, x0, x1):
    k = Pos((x0 + x1) / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(r_a, x1 - x0)
    if r_i > 0:
        k -= Pos((x0 + x1) / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(r_i, x1 - x0 + 1)
    return k


def _um_x(winkel):
    """Drehung um die Roll-Achse x."""
    return Rot(winkel, 0, 0)


def _nocke(x0, x1, r_i, r_a, b):
    return _box((x0, x1), (-b / 2, b / 2), (r_i - 0.5, r_a))         # zeigt nach +z, Breite in y


def magnete(seite, dreh=0.0):
    m = K2["magnet"]
    x = C["kupplung"]["hand_x"][0]
    out = []
    for i in range(3):
        a = (K2["w_magnet_arm"] if seite == "arm" else K2["w_magnet_arm"] - K2["dreh"]) + 120 * i + (dreh if seite == "arm" else 0.0)
        z0, z1 = (x - m[1], x) if seite == "arm" else (x, x + m[1])
        out.append(_um_x(a) * Pos((z0 + z1) / 2, 0, K2["r_magnet"]) * Rot(0, 90, 0) * Cylinder(m[0] / 2, m[1]))
    return out


def kupplung_arm(dreh=0.0):
    """Armseite bei Drehung dreh (0 = Einfuehren, K2['dreh'] = verriegelt), Hand fest."""
    k = C["kupplung"]
    r = k["d"] / 2
    bx0, bx1 = K2["buchse_x"]
    t = _ring(r, 0, k["arm_x"][0], k["arm_x"][1])
    t -= _ring(K2["r_zapfen"] + C["spiel"], 0, bx0, bx1 + 1)                         # Buchse
    rn = K2["r_nocke"] + C["spiel"]
    b = K2["nocke_b"] + 2 * C["spiel"]
    for i in range(3):
        t -= _um_x(120 * i) * _box((bx0, bx1 + 1), (-b / 2, b / 2), (0, rn))            # Einfuehr-Schlitz
        t -= _um_x(120 * i) * _nut(rn, b)                                              # Nut fuer die Drehung
    for i in range(4):                                                                  # 4 x M3 ins Horn, Koepfe in der Buchse
        a = math.radians(45 + 90 * i)
        y, z = 7.0 * math.cos(a), 7.0 * math.sin(a)
        t -= Pos((k["arm_x"][0] + bx0) / 2, y, z) * Rot(0, 90, 0) * Cylinder(1.65, bx0 + 2)
        t -= Pos(bx0 - 1.25, y, z) * Rot(0, 90, 0) * Cylinder(2.9, 2.6)               # Kopf O5.5 + Spiel, 2.5 tief
    t -= Pos(1.6, 0, 0) * Rot(0, 90, 0) * Cylinder(3.25, 3.2)                           # Mulde Mittelschraube (Kopf 2.8 hoch)
    for m in magnete("arm"):
        t -= Pos(-0.2, 0, 0) * _vergroessert(m)
    return _um_x(-dreh) * t


def _nut(rn, b):
    """Nut hinter der Nocke: von 0 bis dreh (Drehung der Armseite um -dreh -> Nocke wandert relativ um +dreh)."""
    x0, x1 = K2["buchse_x"][0], K2["nocke_x"][1] + C["spiel"]
    k = None
    for a in np.arange(0.0, K2["dreh"] + 0.01, 3.0):
        s = _um_x(a) * _box((x0, x1), (-b / 2, b / 2), (0, rn))
        k = s if k is None else k + s
    return k


def _vergroessert(m):
    """Magnet-Tasche = Magnet + Spiel (radial 0.1, axial bis zur Flaeche)."""
    bb = m.bounding_box()
    cx, cy, cz = (bb.min.X + bb.max.X) / 2, (bb.min.Y + bb.max.Y) / 2, (bb.min.Z + bb.max.Z) / 2
    return Pos(cx, cy, cz) * Rot(0, 90, 0) * Cylinder(K2["magnet"][0] / 2 + 0.1, K2["magnet"][1] + 0.4)


def zapfen():
    """Handseite: Zapfen mit 3 Nocken (nach -x vor der Handflaeche)."""
    zx0, zx1 = K2["zapfen_x"]
    t = _ring(K2["r_zapfen"], 0, zx0, zx1 + 0.5)
    for i in range(3):
        t += _um_x(120 * i) * _nocke(K2["nocke_x"][0], K2["nocke_x"][1], K2["r_zapfen"], K2["r_nocke"], K2["nocke_b"])
    t -= _ring(K2["r_zapfen"] - 2.6, 0, zx0 + 2.6, zx1 + 1)                             # hohl, Wand 2.6
    return t


def flansch():
    k = C["kupplung"]
    x0 = C["palm"][0]
    t = _ring(k["d"] / 2, 0, k["hand_x"][0], x0 + 3.0)
    for m in magnete("hand"):
        t -= Pos(0.2, 0, 0) * _vergroessert(m)
    return t


def taschen_boxen(C=C):
    """Servotasche je Finger: (x, y, z) Bereiche, wie sie aus der Schale geschnitten werden."""
    x0, x1, yb, z0, z1 = C["palm"]
    w, sp, s, g = C["wand"], C["spiel"], C["servo"], C["gestaenge"]
    zu = servo_z(C)[0]
    out = {}
    for f in c.FINGER4:
        y, xm, _ = C["finger"][f]
        xs = xm + c1.servo_mitte_x(g["mcp"])
        out[f] = ((xs - s["l"] / 2 - sp, xs + s["l"] / 2 + sp),
                  (y + c1.versatz(f) - g["servo_dy"] - s["b"] / 2 - sp, y + c1.versatz(f) + g["servo_dy"] + s["b"] / 2 + sp), (zu, z1 - w))
    return out


def wangen(C=C):
    """Aussen an Zeige- und Klein-Servopaar: flache Wange, damit um die Tasche ueberall >= Wand bleibt."""
    x0, x1, yb, z0, z1 = C["palm"]
    w = C["wand"]
    k = None
    for f, seite in (("zeige", 1), ("klein", -1)):
        (xa, xb), (ya, yb_), _ = taschen_boxen(C)[f]
        ya_ = yb_ + w + WANGE_LUFT if seite > 0 else ya - w - WANGE_LUFT
        innen_y = ya - w if seite > 0 else yb_ + w                                      # ueber die ganze Taschenbreite
        b = _box((xa - w - 1.0, xb + w + 1.0), tuple(sorted((innen_y, ya_))), (z0, z1))
        b = c._fillet(b, 1.5)
        k = b if k is None else k + b
    return k


def _blasen(C=C):
    """(Ausbuchtungen, Taschen) fuer Horn A von Zeige- und Kleinfinger."""
    yb = C["palm"][2]
    blase, tasche = None, None
    for f, ((bx0, bx1), (by, bw), (bz0, bz1)) in BLASE.items():
        v = 1 if C["finger"][f][0] > 0 else -1
        b_ = _box((bx0 - bw, bx1 + bw), tuple(sorted((v * (by + bw), v * (yb - 6)))), (bz0 - bw, bz1 + bw))
        b_ = c._fillet(b_, 2.5, b_.edges().filter_by(Axis.Y, reverse=True))
        t_ = _box((bx0, bx1), tuple(sorted((v * by, v * (yb - 8)))), (bz0, bz1))
        blase = b_ if blase is None else blase + b_
        tasche = t_ if tasche is None else tasche + t_
    return blase, tasche


def huelle(C=C):
    """Volle Aussenform der Handflaeche mit Ausbuchtungen und Wangen (ohne Hohlraum)."""
    return aussen(C) + _blasen(C)[0] + wangen(C)


# ---------------- Druckteile ----------------
_CACHE = {}


def teile(C=C):
    if "teile" in _CACHE:
        return _CACHE["teile"]
    x0, x1, yb, z0, z1 = C["palm"]
    w, sp, s, g = C["wand"], C["spiel"], C["servo"], C["gestaenge"]
    A, I = aussen(C), innen(C)
    blase, tasche = _blasen(C)
    A = A + blase + wangen(C)
    hohl = A - I - tasche
    # Knoechelrippen zwischen den Spuren: nur um die Stifte (x ab MCP - 4, z ab -6)
    xm_min = min(C["finger"][f][1] for f in c.FINGER4)
    knoechel = _box((xm_min - KNOECHEL[0], x1 + 1), (-yb - 1, yb + 1), (KNOECHEL[1], z1 + 1)) & A
    # Servobetten
    zu, zo, zh = servo_z(C)
    bett, taschen = None, None
    for f in c.FINGER4:
        y, xm, _ = C["finger"][f]
        xs = xm + c1.servo_mitte_x(g["mcp"])
        yv = y + c1.versatz(f)
        yb0, yb1 = yv - g["servo_dy"] - s["b"] / 2 - sp, yv + g["servo_dy"] + s["b"] / 2 + sp
        xa, xb = xs - s["l"] / 2 - sp, xs + s["l"] / 2 + sp
        b_ = _box((xa - w, xb + w), (yb0 - w, yb1 + w), (z0 - 1, BETT_Z))
        t_ = _box((xa, xb), (yb0, yb1), (zu, z1 - w))                                # Tasche endet unter der Deckelwand
        bett = b_ if bett is None else bett + b_
        taschen = t_ if taschen is None else taschen + t_
    # Akku-Schienen (Platinen mit Schaumklebeband aufeinander)
    (ax0, ax1), (ay0, ay1), (az0, az1) = ELEKTRONIK["akku_602030"]
    schienen = _box((ax0, ax1), (ay0 - sp - 2.5, ay0 - sp), (z0, az0 + 4)) + _box((ax0, ax1), (ay1 + sp, ay1 + sp + 2.5), (z0, az0 + 4))
    dome = None
    for x, y in DOME:
        d_ = Pos(x, y, (z0 + z1) / 2) * Cylinder(3.0, z1 - z0)
        dome = d_ if dome is None else dome + d_
    voll = hohl + ((knoechel + bett + schienen + dome) & A)
    voll -= taschen
    voll -= tasche
    # Fenster im Boden unter den Servotaschen (Rand 3 mm bleibt als Auflage)
    for f in c.FINGER4:
        y, xm, _ = C["finger"][f]
        xs = xm + c1.servo_mitte_x(g["mcp"])
        voll -= _box((xs - s["l"] / 2 + 3.0, xs + s["l"] / 2 - 3.0), (y + c1.versatz(f) - g["servo_dy"] - s["b"] / 2 + 3.0, y + c1.versatz(f) + g["servo_dy"] + s["b"] / 2 - 3.0), (z0 - 1, zu + 0.01))
    # Fingerspuren, Stiftloecher
    for f in c.FINGER4:
        y, xm, _ = C["finger"][f]
        voll -= _box((xm - SPUR_DURCH_X, x1 + 10), (y - SPUR_B / 2, y + SPUR_B / 2), (z0 - 5, z1 + 5))
        voll -= _box((xm - SPUR_BODEN_X, xm - SPUR_DURCH_X + 0.01), (y - SPUR_B / 2, y + SPUR_B / 2), (z0 - 5, z0 + w + 0.5))
        voll -= _box((xm - SPUR_OBEN_X, xm - SPUR_DURCH_X + 0.01), (y - SPUR_B / 2, y + SPUR_B / 2), (TEIL_Z - 2.0, z1 + 5))
        voll -= Pos(xm, y, C["mcp_z"]) * Rot(90, 0, 0) * Cylinder(c1.STIFT_D / 2, SPUR_B + 2 * 6.5)
    # Schlitz im Deckel ueber dem Kugelkopf von Horn B (Stange laeuft ueber der Schraube, oberster Punkt z 14.5)
    for f in c.FINGER4:
        y, xm, _ = C["finger"][f]
        ys = sorted(c1.spiegel(f) * v for v in FENSTER[1])
        voll -= _box((xm + FENSTER[0][0], xm + FENSTER[0][1]), (y + ys[0], y + ys[1]), (z1 - w - 3.0, z1 + 1))
    # USB-C-Ausschnitt, Schraubloecher (M2 selbstschneidend unten O1.7, Deckel O2.3 + Senkung O4)
    ux, uy, ul, ub = USB
    voll -= _box((ux - ul / 2, ux + ul / 2), (uy - ub / 2, uy + ub / 2), (z0 - 1, z0 + w + 1))
    for x, y in DOME:
        voll -= Pos(x, y, TEIL_Z - 4.0) * Cylinder(0.85, 8.0)
        voll -= Pos(x, y, (TEIL_Z + z1) / 2) * Cylinder(1.15, z1 - TEIL_Z + 1)
        voll -= Pos(x, y, z1 - 0.75) * Cylinder(2.0, 1.6)
    for x, z in BOCK_M2:
        voll -= Pos(x, yb - 4.0, z) * Rot(90, 0, 0) * Cylinder(1.15, 12.0)
    oben = _box((x0 - 5, x1 + 15), (-yb - 5, yb + 5), (TEIL_Z, z1 + 5))
    unter = voll - oben
    deckel = voll & oben
    # Niederhalter: Rippe vom Deckel auf die hinteren Servo-Enden (Servo A nur knapp hinter seinem Wellendom)
    for f in c.FINGER4:
        y, xm, _ = C["finger"][f]
        v, hinten = c1.spiegel(f), xm + c1.servo_mitte_x(g["mcp"]) - s["l"] / 2
        for (rx0, rx1), (ry0, ry1) in RIPPE:
            ys = sorted((y + v * ry0, y + v * ry1))
            deckel += _box((hinten + rx0, hinten + rx1), tuple(ys), (zo + 0.2, z1 - w + 0.5)) & I
    # Panel-Mulde im Ruecken (Akku-Glas)
    (px0, px1), (py0, py1), _ = C["pack"]
    deckel -= _box((px0, px1), (py0 - 4, py1 + 4), (z1 - 0.8, z1 + 2))
    unter += flansch() + zapfen()
    T = {"unterschale": unter, "deckel": deckel, "kupplung_arm": kupplung_arm(K2["dreh"])}
    _CACHE["teile"] = T
    return T


# ---------------- Cache (BREP, Schluessel = Quelltext C/C1/C2) ----------------
def schluessel():
    import hashlib
    import pathlib
    h = hashlib.sha1()
    for n in ("hand_c.py", "hand_c1.py", "hand_c2.py"):
        h.update(pathlib.Path(__file__).with_name(n).read_bytes())
    return h.hexdigest()[:12]


def laden():
    """Fuellt _CACHE['teile'] und c1._STARR aus export/cache_c2/<hash>; baut beim ersten Mal (ca. 1 min)."""
    import pathlib
    from build123d import export_brep, import_brep
    d = pathlib.Path(__file__).with_name("export") / "cache_c2" / schluessel()
    if not (d / "fertig").exists():
        d.mkdir(parents=True, exist_ok=True)
        for n, x in teile().items():
            export_brep(x, str(d / f"{n}.brep"))
        for f in c.FINGER4:
            for n, x in c1._starr(f).items():
                export_brep(x, str(d / f"{f}__{n}.brep"))
        (d / "fertig").write_text("ok")
        return
    T, S = {}, {}
    for p in d.glob("*.brep"):
        if "__" in p.stem:
            f, n = p.stem.split("__")
            S.setdefault(f, {})[n] = import_brep(str(p))
        else:
            T[p.stem] = import_brep(str(p))
    _CACHE["teile"] = T
    c1._STARR.update(S)


# ---------------- Gewicht ----------------
def gewicht(C=C):
    rho = C["petg"]
    T = teile(C)
    druck = {"unterschale": T["unterschale"].volume * rho * FUELL["schale"],
             "deckel": T["deckel"].volume * rho * FUELL["schale"],
             "kupplung_arm": T["kupplung_arm"].volume * rho * FUELL["kupplung"]}
    for f in c.FINGER4:
        M = c1.modul(f, 0.0, 0.0)
        druck[f"finger_{f}"] = sum(M[k].volume for k in ("grundglied", "mittelglied", "zwischenhebel")) * rho * FUELL["finger"]
    k0 = c.koerper(C)
    druck["daumen_glieder_phase0"] = sum(v[0] for n, v in k0.items() if n.startswith("glied_daumen"))
    druck["daumen_sockel_schaetzung"] = 5.0                                              # Phase 3
    kauf = dict(C["kauf_g"])
    kauf["magnete"] = 6 * K2["magnet"][2]
    druck_g, kauf_g = sum(druck.values()), sum(kauf.values())
    arm_g = druck["kupplung_arm"] + 3 * K2["magnet"][2] + 4 * 0.5                         # + 4 x M3
    return {"druck_g": round(druck_g, 1), "kauf_g": round(kauf_g, 1), "am_arm_g": round(druck_g + kauf_g + 4 * 0.5, 1),
            "abgedockt_g": round(druck_g + kauf_g + 4 * 0.5 - arm_g, 1), "teile": {n: round(v, 1) for n, v in druck.items()}}


def zahlen():
    import time
    t = time.time()
    laden()
    print("Bau", round(time.time() - t, 1), "s")
    print(gewicht())


# ---------------- Bild / STEP ----------------
def stil(n):
    if n.startswith("servo"):
        return dict(color="#2b4a7a", rough=0.5)
    if n.startswith(("akku", "pca", "esp", "lader")):
        return dict(color="#1f6b3a", rough=0.4) if not n.startswith("akku") else dict(color="#c9a227", rough=0.4, metal=0.2)
    if n.startswith("magnet"):
        return dict(color="#c8ccd2", rough=0.2, metal=0.95)
    if n == "kupplung_arm":
        return dict(color="#b9c0c8", rough=0.25, metal=0.9)
    if n == "deckel":
        return dict(color="#eef0f2", rough=0.35)
    return dict(color="#dfe2e6", rough=0.4)


def szene_teile(explosion=True):
    T = dict(teile())
    hoch = 45.0 if explosion else 0.0
    T["deckel"] = Pos(0, 0, hoch) * T["deckel"]
    T["kupplung_arm"] = Pos(-35.0 if explosion else 0.0, 0, 0) * T["kupplung_arm"]
    T.update(servos())
    T.update(elektronik())
    for i, m in enumerate(magnete("hand")):
        T[f"magnet_h{i}"] = m
    for i, m in enumerate(magnete("arm", K2["dreh"] * 0)):
        T[f"magnet_a{i}"] = Pos(-35.0 if explosion else 0.0, 0, 0) * _um_x(-K2["dreh"]) * m
    for f in c.FINGER4:
        for k, x in c1.modul(f, 20.0, 30.0).items():
            if not k.startswith("servo"):
                T[f"c1_{k}_{f}"] = c1.finger_lage(f) * x
    return T


def bild(schnell=False):
    laden()
    import hand_konzepte as hk
    import studio
    T = szene_teile()
    szene = []
    for k, x in T.items():
        mm = hk.netz(Pos(0, 0, 70.0) * x, 0.1)
        st = c1.stil(k[3:].rsplit("_", 1)[0]) if k.startswith("c1_") else stil(k)
        szene.append((studio.prepare(mm), st))
    fok = np.array((45.0, 0.0, 85.0))
    rich = np.array((-0.55, -0.75, 0.75))
    studio.render(szene, str(hk.OUT / "c2_explosion.png"), tuple(fok + 360 * rich / np.linalg.norm(rich)), focal=tuple(fok), fov=36,
                  n=12 if schnell else 40, size=(1600, 1000))
    print("Bild:", hk.OUT / "c2_explosion.png")


def step(pfad="export/hand_c2.step"):
    laden()
    T = szene_teile(explosion=False)
    teile_ = []
    for k, x in T.items():
        x.label = k
        teile_.append(x)
    export_step(Compound(children=teile_, label="hand_c2"), pfad)
    print(pfad, len(teile_), "Teile")


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "zahlen")
    {"zahlen": zahlen, "bild": lambda: bild("--schnell" in sys.argv), "step": step}[wahl]()
