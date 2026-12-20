"""Hand B "schlank" (Konzeptstufe): wie Konzept A, aber Servos flach -> Handflaeche 25 statt 38 mm,
Finger verjuengt (14 -> 11 mm) mit Knoechel-Hauben ueber den Gelenkschlitzen und einseitig verdeckten Stiften.

Servos (MG90S, Laschen abgeschnitten, in Taschen geklemmt) liegen flach: Welle quer (+-Y), Rollen stehen senkrecht.
  Reihe A (vorne):  mittel, ring  - Wellen nach innen, Rollen bei y +-5.5, 2 mm hoeher als B
  Reihe B (Mitte):  zeige, klein  - Wellen nach aussen, Rollen bei y +-30.25; Sehnen laufen 2 mm unter Reihe A durch
  Reihe C (hinten): daumen (Rolle aussen) + Elektronik
Sehne: unten von der Rolle, in der Rollenebene durch eine Fuehrung, dann zum Lagerbock (Knick wie in Phase 2).
Hand-Koordinaten wie Konzept A. Aufruf: python hand_b.py [zahlen|check|bild] [--schnell]
"""
import copy
import math
import sys

import numpy as np
from build123d import Box, Cone, Cylinder, Polygon, Pos, Rot, Sphere, extrude, fillet

import hand_a as h
import hand_a2 as m

# Boolesche Operationen einzeln statt parallel rechnen: parallel stuerzt OCC bei der neuen Handflaeche
# zufaellig ab ("Null TopoDS_Shape", Zugriffsfehler). Gilt nur, solange hand_b geladen ist; nova-cad bleibt unveraendert.
from OCP.BRepAlgoAPI import BRepAlgoAPI_BooleanOperation as _BOp
_par = _BOp.SetRunParallel
_BOp.SetRunParallel = lambda self, flag: _par(self, False)

CB = copy.deepcopy(m.C2)
CB.update({
    "palm": (95.0, 86.0, 26.0), "palm_r": 9.0, "kuppel_h": 3.5,
    # Umriss der Handflaeche (Draufsicht, Mittelebene): Punkte x, y, Radius. Kleinfinger-Seite zum Handgelenk schmal,
    # Daumenseite mit Ballen; Kanten oben/unten mit palm_r gerundet.
    "umriss": ((9.0, -27.0, 12.0), (48.0, -43.0, 40.0), (95.0, -43.0, 7.0), (95.0, 43.0, 7.0), (23.0, 42.0, 14.0), (9.0, 34.0, 8.0)),
    "handgelenk": (3.5, 10.0, (56.0, 22.0, 9.0), 3.0),              # Uebergang Hals O25 -> Handflaeche: x von, bis, Rechteck, y-Versatz
    "streifen_b": 5.0, "palm_z": 0.0, "hals_d": 25.0, "deckel_t": 5.0,
    "reihen_x": {"A": 76.8, "B": 50.6, "C": 26.4},                  # Abstand 26: Rolle steht 2.1 vor dem Koerper                  # Mitte Servokoerper (x)
    "reihen_z": {"A": 1.0, "B": -1.0, "C": -1.0},                   # Wellenachse (z)
    # Servo: Reihe, Welle nach +Y (1) / -Y (-1), y der Rueckseite
    "servo_lage": {"mittel": ("A", -1, 37.55), "ring": ("A", 1, -37.55),     # Rollen genau in der Fingerlinie +-8.8
                   "zeige": ("B", 1, 1.5), "klein": ("B", -1, -1.5), "daumen": ("C", 1, 1.5)},
    "elektronik_b": ((29.5, -12.75), (19.0, 22.5, 7.0)),              # ESP32-C3 SuperMini 22.5 x 18, quer (MESSEN mit Steckern)
    # Finger: y, Spreizung; Breite je Gelenk (Grundgelenk, Mittel-, End-, Spitze)
    "finger": {"zeige": (26.5, 2.0, 14.0), "mittel": (8.8, 0.0, 14.0), "ring": (-8.8, -2.0, 14.0), "klein": (-26.0, -4.0, 13.0)},
    "breiten": {"zeige": (14.0, 13.0, 12.0, 11.0), "mittel": (14.0, 13.0, 12.0, 11.0), "ring": (14.0, 13.0, 12.0, 11.0),
                "klein": (13.0, 12.0, 11.0, 10.0), "daumen": (15.0, 14.0, 13.0, 12.0)},
    "daumen_lage": ((66.0, 14.0, -25.5), (-15.0, 40.0, 120.0)),
    "kappe_vor": 3.0,
    "ballen": ((58.0, 15.0), (26.0, 16.0, 25.0)),
    # Deckel: Schrauben M2.5 nur, wo Dome O7 x 6 frei sind (gesucht: Kleinfingerseite und vorne Mitte),
    # auf der Daumenseite stehen die Rollen 5 mm vor der Wand: dort 2 Haken im Deckel, Nase 0.8 mm in einer Nut der Wand.
    "sensor_finger": ("zeige", "daumen"),                           # Kraftsensor in der Kuppe (Spitzgriff)
    "fsr": (7.6, 0.3, 4.4, 4.5),                                    # FSR 400: Kopf O, Dicke, Fahnenbreite, Kopfmitte vor der Spitze - MESSEN
    "fsr_sitz": 0.7,                                                # Sitzebene ueber der Unterkante des Glieds
    "pad": (8.6, 1.4, 0.6),                                         # TPU-Pad ueber dem FSR: O, Dicke, Rundung
    "draht": (2.0, 0.5),                                            # Drahtkanal O (2 Litzen 0.08 mm2), Mitte so weit innen von der Seite
    "tpu": 1.21e-3,                                                 # g/mm3
    "kuppe_flach": 0.5,                                              # Druckflaeche der Kuppe (Kleinfinger sonst knapp 30 mm2)
    "deckel_schrauben_b": ((29.8, -29.2), (42.9, -34.5), (89.1, 0.0)),
    "deckel_haken": (30.0, 56.0), "haken": (8.0, 1.6, 4.0, 0.8),    # x je Haken; Breite, Dicke, Laenge, Nasentiefe
    # Ballen: 2 x M2.5 von unten durch Tunnel O5.2 im Ballen, Einschmelzmuttern im Boden unter dem Zeigefinger-Servo
    "ballen_schrauben": ((40.0, 8.0), (40.0, 22.0)),                  # Daumenballen: Mitte x, y an der Unterseite; Radien x, y, z                                               # Knoechel-Kappe reicht so weit vor die Grundgelenk-Stifte
    "rund": 4.5, "woelbung": 1.6, "haube": (0.6, 1.5, 50.0), "stift_haut": 0.8, "knoten_unten": True,
    "fuehrung": 9.0,                                                # Sehnenfuehrung so weit vor der Welle (x)
    "beuge_max_daumen": (60.0, 55.0, 45.0),                         # duennere Handflaeche: Daumen-Mittelgelenk sonst am Boden
    "ring": (0.3, 3.3, 29.0),                                       # vor dem Handgelenk-Uebergang (der beginnt bei x 3.5)                                       # Akzentring am Handgelenk (x von, bis, aussen O)
})
CB["finger_y"] = {f: v[0] for f, v in CB["finger"].items()}
S = CB["servo"]


# ---------------- Servos flach ----------------
def servo_loc(C, n):
    """Location: lokal z = Welle, lokal x = Laenge (Welle bei 0, vorne), lokal y = Dicke. Ursprung Welle auf der Rueckseite."""
    r, s, yb = C["servo_lage"][n]
    xw = C["reihen_x"][r] + (S["l"] / 2 - S["welle_x"])
    return Pos(xw, yb, C["reihen_z"][r]) * Rot(-90 * s, 0, 0)      # lokal z -> s * Y, lokal y -> -s * Z


def servo_lokal(sp=0.0):
    k = Pos(-(S["l"] / 2 - S["welle_x"]), 0, S["h"] / 2) * Box(S["l"] + 2 * sp, S["b"] + 2 * sp, S["h"] + 2 * sp)
    k += Pos(0, 0, (S["h"] + S["dom_h"]) / 2) * Cylinder(S["dom_d"] / 2 + sp, S["dom_h"] - S["h"] + 0.02)
    k += Pos(0, 0, (S["dom_h"] + S["welle_h"]) / 2) * Cylinder(2.4 + sp, S["welle_h"] - S["dom_h"] + 0.02)
    return k


def rolle_lokal(C):
    rd, rt, rl, _ = C["rolle"]
    z0 = S["dom_h"] + rl
    r = Pos(0, 0, z0 + rt / 2) * Cylinder(rd / 2, rt)
    rg, grund, fl = rd / 2 - 1.5, 0.9, 1.8
    za = z0 + (rt - grund - 2 * fl) / 2
    kern = Pos(0, 0, za + fl / 2) * Cone(rd / 2, rg, fl) + Pos(0, 0, za + fl + grund / 2) * Cylinder(rg, grund)
    kern += Pos(0, 0, za + fl + grund + fl / 2) * Cone(rg, rd / 2, fl)
    r -= Pos(0, 0, za + fl + grund / 2) * Cylinder(rd / 2 + 1, 2 * fl + grund) - kern
    r -= Cylinder(1.1, 200)
    r -= Pos(0, 0, z0 + 1.5) * Cylinder(2.45, 3.1)                  # Verzahnung (Servoseite)
    r -= Pos(0, 0, z0 + rt - 0.9) * Cylinder(2.1, 1.9)              # Kopf der Wellenschraube (aussen)
    return r


def rollen_mitte(C, n):
    """(x, y, z) Mitte der Rolle und Rillengrund-Radius."""
    r, s, yb = C["servo_lage"][n]
    xw = C["reihen_x"][r] + (S["l"] / 2 - S["welle_x"])
    return np.array((xw, yb + s * (S["dom_h"] + C["rolle"][2] + C["rolle"][1] / 2), C["reihen_z"][r])), C["rolle"][0] / 2 - 1.5


def rollen_raum(C, n):
    rd, rt, rl, _ = C["rolle"]
    return servo_loc(C, n) * Pos(0, 0, S["dom_h"] + rl + rt / 2) * Cylinder(rd / 2 + 0.75, rt + 1.0)


# ---------------- Handflaeche ----------------
def grenzen(C):
    L, B, T = C["palm"]
    ys = [p[1] for p in C["umriss"]]
    return C["hals_l"], L, min(ys), max(ys), C["palm_z"] - T / 2, C["palm_z"] + T / 2


_CACHE = {}


def umriss(C, rein=0.0):
    """Draufsicht der Handflaeche als Flaeche, optional um 'rein' nach innen versetzt."""
    from build123d import Vector, offset
    sk = Polygon(*[(x, y) for x, y, _ in C["umriss"]], align=None)
    for x, y, r in C["umriss"]:
        sk = fillet(sk.vertices().sort_by_distance(Vector(x, y, 0))[0], r)
    return offset(sk, -rein) if rein else sk


def palm_koerper(C):
    """Handflaeche ohne Hals: Umriss extrudiert, Kanten oben/unten rund."""
    from build123d import Axis
    key = ("palm", C["umriss"], C["palm"], C["palm_r"])
    if key not in _CACHE:
        x0, x1, y0, y1, z0, z1 = grenzen(C)
        s = Pos(0, 0, z0) * extrude(umriss(C), z1 - z0)
        e = s.edges().group_by(Axis.Z)
        _CACHE[key] = fillet(e[0] + e[-1], C["palm_r"])
    return _CACHE[key]


def kuppel(C):
    """Gewoelbter Handruecken (Ellipsoid-Kappe), innerhalb der flachen Deckelflaeche."""
    from build123d import Sphere, scale
    x0, x1, y0, y1, z0, z1 = grenzen(C)
    r = C["palm_r"]
    ax, by, cz = (x1 - x0) / 2 - r, (y1 - y0) / 2 - r, 12.0
    f = (1 - ((cz - C["kuppel_h"]) / cz) ** 2) ** 0.5
    k = Pos((x0 + x1) / 2, (y0 + y1) / 2, z1 + C["kuppel_h"] - cz) * scale(Sphere(1.0), (ax / f, by / f, cz))
    return k & Pos(0, 0, z1 - 0.5) * extrude(umriss(C, r + 1.0), 20)


def huelle(C, mit_kuppel=True):
    from build123d import Circle, Plane, RectangleRounded, loft
    x0, x1, y0, y1, z0, z1 = grenzen(C)
    xa, xb, (rl, rb, rr), dy = C["handgelenk"]
    hg = loft([Plane.YZ.offset(xa) * Circle(C["hals_d"] / 2), Plane.YZ.offset(xb) * Pos(dy, 0) * RectangleRounded(rl, rb, rr)])
    s = palm_koerper(C) + h.cyl_x(0, xa + 0.01, 0, 0, C["hals_d"]) + hg
    return s + kuppel(C) if mit_kuppel else s


def innenraum(C):
    from build123d import offset
    x0 = C["hals_l"]
    return offset(palm_koerper(C), -C["wand"]) + h.cyl_x(C["flansch_t"], x0 + C["palm_r"], 0, 0, C["hals_d"] - 2 * C["wand"])


def wand_luecken(C):
    """Kaufteile + Spiel + Wand muessen ganz in der Huelle liegen (sonst bricht die Tasche durch die Wand). mm3 je Teil."""
    w, rd, rt, rl = C["wand"], *C["rolle"][:3]
    a = huelle(C)
    out = {}
    for n in C["servo_lage"]:
        lo = servo_loc(C, n)
        out[f"servo_{n}"] = (lo * servo_lokal(C["spiel"] + w) - a).volume
        out[f"rolle_{n}"] = (lo * Pos(0, 0, S["dom_h"] + rl + rt / 2) * Cylinder(rd / 2 + 0.75 + w, rt + 1.0 + 2 * w) - a).volume
    (ex, ey), (el, eb, eh) = C["elektronik_b"]
    z1 = grenzen(C)[5]
    out["elektronik"] = (h.box(ex - el / 2 - w, ex + el / 2 + w, ey - eb / 2 - w, ey + eb / 2 + w, z1 - 2 * w - 1.5 - eh, z1 - 1.5) - a).volume
    return {k: round(v, 1) for k, v in out.items() if v > 0.5}


def finger_z(C, f):
    """Fingermitte: Sehne laeuft unten von der Rolle ab (Rillengrund), Hebel darueber."""
    if f == "daumen":
        return None
    c, rg = rollen_mitte(C, f)
    return c[2] - rg + C["hebel"]


def stift_x(C):
    return C["palm"][0] + C["bock"] + C["glied_h"] / 2 + C["spiel_achse"]


def basis(C, f):
    if f == "daumen":
        p, (g, n_, r) = C["daumen_lage"]
        return Pos(*p) * Rot(0, 0, g) * Rot(0, n_, 0) * Rot(r, 0, 0)
    y, spreiz, _ = C["finger"][f]
    return Pos(stift_x(C), y, finger_z(C, f)) * Rot(0, 0, spreiz)


# ---------------- Finger: verjuengt, Hauben, verdeckte Stifte ----------------
def _y_scheibe(x, r, breite):
    return Pos(x, 0, 0) * Rot(90, 0, 0) * Cylinder(r, breite)


def _trapez(x0, x1, b0, b1, hoehe, rund):
    t = extrude(Polygon((x0, -b0 / 2), (x1, -b1 / 2), (x1, b1 / 2), (x0, b0 / 2), align=None), hoehe)
    t = Pos(0, 0, -hoehe / 2) * t
    return fillet(t.edges().filter_by(lambda e: abs(e.tangent_at(0).X) > 0.8), rund)


def _haube(C, w):
    """Knoechel-Haube ueber dem Gelenkschlitz: Zylinderschale um den Stift, Sektor von 'ab' Grad bis hinten (180)."""
    r = C["glied_h"] / 2
    luft, dicke, ab = C["haube"]
    ring = _y_scheibe(0, r + luft + dicke, w) - _y_scheibe(0, r + luft, w + 2)
    oben = Pos(0, 0, 20) * Box(80, w + 2, 40)
    keil = Rot(0, -ab, 0) * Pos(0, 0, 20) * Box(80, w + 2, 40)       # Halbraum ueber der Linie unter 'ab' Grad
    return ring & oben & keil


def _stiftloch(C, x, w, d):
    """Stiftloch durch die Gabel, auf der +Y-Seite 'stift_haut' geschlossen (Stift von -Y eingepresst)."""
    lang = w + 2 - 1 - C["stift_haut"]
    return Pos(x, -(w / 2 + 1) + lang / 2, 0) * Rot(90, 0, 0) * Cylinder(d / 2, lang)


def kappe(C):
    """Knoechel-Kappe: die Handflaeche laeuft vorne ueber die Grundgelenke weiter, die Finger kommen aus der Hand.
    Liegt nur im Sektor der Haube (ueber der Linie unter 'ab' Grad, ausserhalb Radius r + luft), dort bewegt sich kein Glied."""
    x0, x1, y0, y1, z0, z1 = grenzen(C)
    r = C["glied_h"] / 2
    luft, _, ab = C["haube"]
    env = Pos(stift_x(C) + C["kappe_vor"] - x1, 0, 0) * palm_koerper(C) & h.box(x1 - 1.0, 300, -100, 100, -100, 100)
    k, frei = None, None
    for f in ("zeige", "mittel", "ring", "klein"):
        w = C["breiten"][f][0]
        sek = basis(C, f) * (Pos(0, 0, 20) * Box(80, w + 4.0, 40) & Rot(0, -ab, 0) * Pos(0, 0, 20) * Box(80, w + 4.0, 40))
        fr = basis(C, f) * _y_scheibe(0, r + luft, w + 4.2)
        k = sek if k is None else k + sek
        frei = fr if frei is None else frei + fr
    return (k & env) - frei


def _wand_band(C, aussen_mm, innen_mm):
    """Schicht parallel zur Innenwand: von 'innen_mm' im Hohlraum bis 'aussen_mm' in die Wand (positiv = in die Wand)."""
    from build123d import offset
    pk, w = palm_koerper(C), C["wand"]
    return offset(pk, -(w - aussen_mm)) - offset(pk, -(w - innen_mm))


def haken_teile(C):
    """Haken an der Schale (Daumenseite, ragen ueber die Trennebene nach oben) und Nut in der Deckelwand.
    So hat der Deckel unten nichts Vorstehendes und liegt beim Druck flach auf dem Rand.
    Montage: Deckel schraeg, Daumenseite zuerst, 1 mm nach aussen versetzt aufsetzen, nach innen schieben (Nase in die Nut), zuklappen."""
    x0, x1, y0, y1, z0, z1 = grenzen(C)
    zt = z1 - C["deckel_t"]
    b_, t_, L, nase = C["haken"]
    hoch = 2.2                                                        # Zunge ueber der Trennebene (Deckel innen 2.4 hoch)
    zunge = _wand_band(C, -0.2, -(0.2 + t_))                          # 0.2 Luft zur Deckelwand
    fuss = _wand_band(C, 0.5, -(0.2 + t_))                            # unter der Trennebene mit der Schalenwand verbunden
    band_n = _wand_band(C, nase, -0.5)
    band_nut = _wand_band(C, nase + 0.3, -0.5)
    haken, nut = None, None
    for x in C["deckel_haken"]:                                       # je Haken einzeln schneiden (Sammel-Boolean verlor einen)
        hk = (zunge & h.box(x - b_ / 2, x + b_ / 2, 32, 100, zt - 0.5, zt + hoch)) + \
            (fuss & h.box(x - b_ / 2, x + b_ / 2, 32, 100, zt - 3.0, zt)) + \
            (band_n & h.box(x - b_ / 2, x + b_ / 2, 32, 100, zt + 0.6, zt + 1.6))
        nt = band_nut & h.box(x - b_ / 2 - 0.3, x + b_ / 2 + 0.3, 32, 100, zt + 0.4, zt + 1.8)
        haken = hk if haken is None else haken + hk
        nut = nt if nut is None else nut + nt
    return haken, nut


def ballen(C):
    """Daumenballen: glatte Woelbung unter der Handflaeche (Ellipsoid), in der der Daumenbock steckt.
    Die Bahn des Daumens wird freigeschnitten (Glieder in 11 Stellungen, je 5 % vergroessert), damit er herauswaechst.
    Eigenes Druckteil wie vorher der Daumenbock; oben flach an der Handflaeche."""
    from build123d import Sphere, scale
    x0, x1, y0, y1, z0, z1 = grenzen(C)
    (cx, cy), radien = C["ballen"]
    unter = h.box(-50, 200, -100, 100, z0 - 100, z0)
    w_ = C["wand"]
    b = Pos(cx, cy, z0) * scale(Sphere(1.0), radien) & unter
    hohl = Pos(cx, cy, z0) * scale(Sphere(1.0), tuple(r_ - w_ for r_ in radien)) & h.box(-50, 200, -100, 100, z0 - 100, z0 - w_)
    bo = basis(C, "daumen")
    hohl -= bo * Pos(-C["glied_h"] / 2 - 6, 0, 0) * Box(36, C["breiten"]["daumen"][0] + 2 * w_ + 2, C["glied_h"] + 2 * w_ + 2)   # Bock bleibt voll
    for a in np.linspace(0, 1, 11):
        for n, x in finger_teile(C, "daumen", winkel(C, a, "daumen")).items():
            if n.startswith("glied_"):
                c = x.center()
                b -= x                                                  # Skalieren um die Mitte deckt Schlitze/Fasen nicht ab
                b -= Pos(c) * scale(Pos(-c) * x, 1.05)
                hohl -= Pos(c) * scale(Pos(-c) * x, 1.4)               # um die Daumenbahn bleibt Wand stehen
    for x, y in C["ballen_schrauben"]:
        hohl -= h.cyl_z(x, y, z0 - 80, z0, 5.2 + 2 * w_)                   # Rohr um den Schraubentunnel bleibt stehen
    b -= hohl                                                           # innen hohl, oben von der Handflaeche geschlossen
    b += bo * lagerbock(C, "daumen") & unter
    hh, e, k, w = C["glied_h"], C["hebel"], C["kanal"], C["breiten"]["daumen"][0]
    xb = -(hh / 2 + C["spiel_achse"])
    b -= bo * Pos(0, -(w / 2 + 10), 0) * Rot(90, 0, 0) * Cylinder(C["stift"][1] / 2 + 0.2, 20)   # Stift von dieser Seite einpressen
    b -= bo * Pos(xb - 1.5, 0, e + 15) * Cylinder(k / 2, 30)                                  # Gummischnur
    P = sehnen_pfad(C, "daumen")
    for p, q in zip(P[:-1], P[1:]):
        b -= m._strecke(p, q, C["ptfe"])
    for x, y in C["ballen_schrauben"]:                                 # M2.5 x 6 von unten, Inbus durch den Tunnel
        b -= h.cyl_z(x, y, z0 - 80, z0 - w_, 5.2)
        b -= h.cyl_z(x, y, z0 - w_ - 0.1, z0 + 0.1, C["m25"])
    return max(b.solids(), key=lambda x: x.volume)                     # Splitter (< 2 mm3 in der Gabel) weg


def glied(C, f, i):
    hh = C["glied_h"]
    L = C["glied_l"][f][i]
    w = C["breiten"][f]
    wh, wv = w[i], w[i + 1]                                          # Gelenk hinten / vorne (bzw. Spitze)
    t, gs, ga = C["lasche"], C["spiel_seite"], C["spiel_achse"]
    bt = wh - 2 * t - 2 * gs
    btv = wv - 2 * t - 2 * gs
    r = hh / 2
    ende = i == 2
    s = _y_scheibe(0, r, bt) + Pos((r + ga) / 2, 0, 0) * Box(r + ga, bt, hh)
    x0 = r + ga
    x1 = L - (wv / 2 if ende else r + ga)
    s += Pos((x0 + x1) / 2, 0, 0) * Box(x1 - x0, wh, hh)
    if ende:
        from build123d import Sphere, scale                          # Kuppe: Ellipsoid, von der Seite und von oben rund
        s += Pos(x1, 0, 0) * scale(Sphere(1.0), (wv / 2 + 0.3, wh / 2, hh / 2)) & Pos(x1 + wv / 2, 0, 0) * Box(wv, wh + 2, hh + 2)
    else:
        s += Pos((x1 + L) / 2, 0, 0) * Box(L - x1, wh, hh) + _y_scheibe(L, r, wh)
    # Aussenform: verjuengt und rund; Spitze in der Draufsicht halbrund
    xe = L if ende else L + r + 1
    env = _trapez(-(r + 1), xe, wh, wv if not ende else wv, hh, min(C["rund"], wv / 2 - 0.6))
    if ende:
        env &= Pos((L - wv / 2 - (r + 1)) / 2, 0, 0) * Box(L - wv / 2 + r + 1, wh + 2, hh + 2) + \
            Pos(L - wv / 2, 0, 0) * Cylinder(wv / 2, hh + 2)
    s &= env
    if ende:                                                          # Druckflaeche: Kuppe auf -Y um 'kuppe_flach' abgeflacht (liegt sonst nur auf einer Linie)
        s -= Pos(L / 2, -(wv / 2 - C["kuppe_flach"]) - 10, 0) * Box(4 * L, 20, 4 * hh)
    # Ruecken- und Ballenschale: Linse, in der Mitte 'woelbung' hoeher und tiefer, 1.2 mm schmaler als das Glied
    bu = C["woelbung"]
    xa_, xb_ = x0 + 0.5, x1 - (0.0 if ende else 0.5)
    if bu > 0 and xb_ - xa_ > 4:
        a = (xb_ - xa_) / 2
        xm, Rk = (xa_ + xb_) / 2, (a * a + bu * bu) / (2 * bu)
        lin = Pos(xm, 0, hh / 2 + bu - Rk) * Rot(90, 0, 0) * Cylinder(Rk, wh + 2) & \
            Pos(xm, 0, -hh / 2 - bu + Rk) * Rot(90, 0, 0) * Cylinder(Rk, wh + 2)
        k_ = lambda x: wh + (wv - wh) * (x + r + 1) / (xe + r + 1) - 2.4
        lin &= _trapez(xa_, xb_, k_(xa_), k_(xb_), hh + 2 * bu + 1, 3.0)
        s += lin
    # Rueckseite oben frei fuer die Haube des Glieds davor (gestreckt liegt sie im Sektor ab 'ab' Grad)
    luft, _, ab = C["haube"]
    frei = _y_scheibe(0, 30, wh + 2) - _y_scheibe(0, r + luft - 0.25, wh + 4)
    frei &= Pos(0, 0, 20) * Box(80, wh + 2, 40) & Rot(0, -(ab - 5), 0) * Pos(0, 0, 20) * Box(80, wh + 2, 40)
    s -= frei
    if not ende:
        s -= Pos(L, 0, 0) * Box(2 * (r + ga) + 0.01, btv + 2 * gs, hh + 2)
        s += Pos(L, 0, 0) * _haube(C, wv)
        s -= _stiftloch(C, L, wv, C["stift"][1])
    s -= Rot(90, 0, 0) * Cylinder(C["stift"][2] / 2, wh + 2)
    fa = C["fase"]
    for xe_, richtung in ((x0, -1), (x1, 1)):
        if ende and richtung == 1:
            continue
        s -= Pos(xe_, 0, -hh / 2) * Rot(0, 45 * richtung, 0) * Box(fa * 1.4142, wh + 2, fa * 1.4142)
    e, k = C["hebel"], C["kanal"]
    if ende:
        xt = L - 6.0
        for z in (-e, e):
            s -= Pos((xt - r - 2) / 2, 0, z) * Rot(0, 90, 0) * Cylinder(k / 2, xt + r + 2)
        if f in C["sensor_finger"]:                                   # Knoten oben (Ruecken), unten sitzt der Kraftsensor
            s -= Pos(xt, 0, (-e - 1.0 + hh / 2 + 1) / 2) * Cylinder(1.6, hh / 2 + 1 + e + 1.0)
        else:
            s -= Pos(xt, 0, (-hh / 2 - 1 + e + 1.0) / 2) * Cylinder(1.6, e + 1.0 + hh / 2 + 1)
    else:
        for z in (-e, e):
            s -= Pos(L / 2, 0, z) * Rot(0, 90, 0) * Cylinder(k / 2, L + hh + 4)
    if f in C["sensor_finger"]:
        s -= sensor_aussparung(C, f, i)
    return s


def _seite_y(C, f, i, x):
    """Seitenflaeche (+Y) des Glieds i an der Stelle x (Glied ist verjuengt)."""
    r, w = C["glied_h"] / 2, C["breiten"][f]
    L = C["glied_l"][f][i]
    xe = L if i == 2 else L + r + 1
    return (w[i] + (w[i + 1] - w[i]) * (x + r + 1) / (xe + r + 1)) / 2


def sensor_aussparung(C, f, i):
    """Drahtnut auf der +Y-Seite (Mitte, an den Stiften unterbrochen); in der Kuppe FSR-Sitz und Fahnen-Rille zur Seite."""
    hh, L = C["glied_h"], C["glied_l"][f][i]
    d_k, t_f, b_f, vor = C["fsr"]
    d_, _ = C["draht"]
    xa = 2.5
    xb = L - vor if i == 2 else L - 2.5
    y0 = min(_seite_y(C, f, i, xa), _seite_y(C, f, i, xb)) - 1.0
    cut = h.box(xa, xb, y0, 30, -0.7, 0.7)                             # Nut 1.4 hoch, 1.0-1.5 tief
    if i == 2:
        xc, zs = L - vor, -hh / 2 + C["fsr_sitz"]
        cut += Pos(xc, 0, zs - 10) * Cylinder(d_k / 2 + 0.7, 20)       # Sitz fuer Kopf und Pad (Pad O8.6, Luft 0.2)
        cut += h.box(xc - b_f / 2, xc + b_f / 2, 0, 30, zs - 20, zs)      # Fahne auf der Sitzebene zur Seite
        cut += h.box(xc - b_f / 2, xc + b_f / 2, _seite_y(C, f, i, xc) - 0.6, 30, zs - 20, 0.7)   # an der Seite hoch zur Nut
    return cut


def pad(C, f):
    """TPU-Pad ueber dem FSR, in Koordinaten der Kuppe. Liegt 'Dicke FSR' unter der Sitzebene."""
    from build123d import Axis, fillet
    hh, L = C["glied_h"], C["glied_l"][f][2]
    d_k, t_f, _, vor = C["fsr"]
    dp, tp, rp = C["pad"]
    zs = -hh / 2 + C["fsr_sitz"]
    p = Pos(L - vor, 0, zs - t_f - tp / 2) * Cylinder(dp / 2, tp)
    return fillet(p.edges().sort_by(Axis.Z)[0:1], rp)


def draht_pfad(C, f):
    """Drahtweg vom Glied in den Innenraum: an der +Y-Seite durch den Lagerbock; Daumen danach durch Ballen und Boden hoch."""
    w0, hh = C["breiten"][f][0], C["glied_h"]
    _, ein = C["draht"]
    xb = -(hh / 2 + C["spiel_achse"])
    tief = 12.0 if f == "daumen" else C["bock"] + C["wand"] + 0.4
    b = basis(C, f)
    y = w0 / 2 - ein
    ende = -8.0 if f == "daumen" else xb - tief - 2.0                  # Daumen: im Ballen, dann senkrecht hoch; sonst knapp hinter der Wand
    P = [np.array(tuple((b * Pos(x, y, 0)).position)) for x in (-2.5, ende)]   # (weiter innen trifft der Nachbar-Servo)
    if f == "daumen":
        z0 = grenzen(C)[4]
        P.append(np.array((P[-1][0], P[-1][1], z0 + C["wand"] + 2.0)))
    return P


def draht_kanal(C, f):
    d_, _ = C["draht"]
    P = draht_pfad(C, f)
    k = None
    for p, q in zip(P[:-1], P[1:]):
        z = m._strecke(p, q, d_) + Pos(*q) * Sphere(d_ / 2)
        k = z if k is None else k + z
    return k


def lagerbock(C, f):
    hh = C["glied_h"]
    w = C["breiten"][f][0]
    t, gs, ga = C["lasche"], C["spiel_seite"], C["spiel_achse"]
    bt = w - 2 * t - 2 * gs
    r = hh / 2
    tief = 12.0 if f == "daumen" else C["bock"] + C["wand"] + 0.4   # nur in die Wand, nicht in den Innenraum
    xb = -(r + ga)
    s = Pos(xb - tief / 2, 0, 0) * Box(tief, w, hh) + Pos(xb / 2, 0, 0) * Box(-xb, w, hh) + _y_scheibe(0, r, w)
    env = _trapez(xb - tief - 0.01, r + 1, w, w, hh, C["rund"])
    s &= env
    s -= Box(2 * (r + ga) + 0.01, bt + 2 * gs, hh + 2)
    s += _haube(C, w)
    s -= _stiftloch(C, 0, w, C["stift"][1])
    e, k = C["hebel"], C["kanal"]
    s -= Pos(xb - tief / 2, 0, -e) * Rot(0, 90, 0) * Cylinder((C["ptfe"] if f == "daumen" else k) / 2, tief + 2)
    s -= Pos(xb - 1.5, 0, e) * Cylinder(k / 2, hh)                  # Gummischnur senkrecht hoch, vor der Wand
    s -= Pos(xb - 1.5, 0, e) * Rot(0, 90, 0) * Cylinder(k / 2, 3.5)
    return s


def glied_lagen(C, f, wk):
    loc, out = basis(C, f), []
    for i, a in enumerate(wk):
        loc = loc * Rot(0, a, 0)
        out.append(loc)
        loc = loc * Pos(C["glied_l"][f][i], 0, 0)
    return out


def finger_teile(C, f, wk):
    T = {}
    for i, lo in enumerate(glied_lagen(C, f, wk)):
        w = C["breiten"][f][i]
        T[f"glied_{f}_{i}"] = lo * glied(C, f, i)
        T[f"stift_{f}_{i}"] = lo * Pos(0, -C["stift_haut"] / 2 - 0.15, 0) * Rot(90, 0, 0) * Cylinder(1.0, w - C["stift_haut"] - 0.6)
    return T


def winkel(C, a, f):
    return m.winkel(C, a, f)


# ---------------- Sehnen ----------------
def sehnen_pfad(C, f):
    """Rolle (unten, in der Rollenebene) -> Fuehrung -> Lagerbock hinten -> Gelenk."""
    c, rg = rollen_mitte(C, f)
    hh = C["glied_h"]
    tief = 12.0 if f == "daumen" else C["bock"] + C["wand"] + 0.4
    xb = -(hh / 2 + C["spiel_achse"])
    b = basis(C, f)
    hinten = np.array(tuple((b * Pos(xb - tief, 0, -C["hebel"])).position))
    vorne = np.array(tuple((b * Pos(xb, 0, -C["hebel"])).position))
    ab = np.array((c[0], c[1], c[2] - rg))
    if f == "daumen" or abs(ab[1] - hinten[1]) < 1.0:              # Rolle in der Fingerlinie: keine Fuehrung noetig
        return [ab, hinten, vorne]
    fu = ab + (C["fuehrung"], 0, 0)
    return [ab, fu, hinten, vorne]


# ---------------- Schale, Deckel, Teile ----------------
def teile(C=CB, anteil=0.0, pose=None):
    x0, x1, y0, y1, z0, z1 = grenzen(C)
    w = C["wand"]
    aussen = huelle(C)
    innen = innenraum(C)
    s = aussen - innen
    T = {}
    # Servos mit Rollen, Wiegen (Taschen) vom Boden bis zur Servomitte
    for n in C["servo_lage"]:
        lo = servo_loc(C, n)
        T[f"servo_{n}"] = lo * servo_lokal()
        T[f"rolle_{n}"] = lo * rolle_lokal(C)
        bb = T[f"servo_{n}"].bounding_box()
        wiege = h.box(bb.min.X - 1.6, bb.max.X + 1.6, bb.min.Y - 1.6, bb.max.Y + 1.6, z0 + w - 0.01, C["reihen_z"][C["servo_lage"][n][0]])
        s += wiege & innen
    for n in C["servo_lage"]:
        s -= servo_loc(C, n) * servo_lokal(C["spiel"])
        s -= rollen_raum(C, n)
    (ex, ey), (el, eb, eh) = C["elektronik_b"]
    T["elektronik"] = h.box(ex - el / 2, ex + el / 2, ey - eb / 2, ey + eb / 2, z1 - w - 1.5 - eh, z1 - w - 1.5)
    # Flansch
    q = C["horn_quadrat"] / 2
    for sy in (-q, q):
        for sz in (-q, q):
            s -= h.cyl_x(-1, C["flansch_t"] + 1, sy, sz, C["m3"])
    s -= h.cyl_x(-1, C["flansch_t"] + 1, 0, 0, C["mitte_loch"])
    # Lagerboecke, Sehnenwege (Kanal 1.6 bzw. PTFE), Fuehrungen
    for f in m.FINGER:
        s += basis(C, f) * lagerbock(C, f) if f != "daumen" else \
            (basis(C, f) * lagerbock(C, f)) & aussen & h.box(-50, 200, -100, 100, z0 - 1, z0 + w)   # Daumen: nur im Boden
        P = sehnen_pfad(C, f)
        for a, b in zip(P[:-1], P[1:]):
            s -= m._strecke(a, b, C["ptfe"] if f == "daumen" else C["kanal"])
    s += kappe(C)
    hh, e, kk = C["glied_h"], C["hebel"], C["kanal"]
    for f in ("zeige", "mittel", "ring", "klein"):                   # Gummischnur-Loch durch die Kappe nach oben
        xb = -(hh / 2 + C["spiel_achse"])
        s -= basis(C, f) * Pos(xb - 1.5, 0, e + 15) * Cylinder(kk / 2, 30)
    for n in C["servo_lage"]:                                         # Rollen nochmals frei (Boecke/Wiegen)
        s -= rollen_raum(C, n)
    zt = z1 - C["deckel_t"]
    oben = h.box(x0 + C["palm_r"], x1 + 0.01, -100, 100, zt, 100) + \
        h.box(x0, x0 + C["palm_r"] + 0.01, -100, 100, max(zt, C["hals_d"] / 2 + 0.01), 100)   # Hauben vor der Hand bleiben unten
    deckel = s & oben
    k = kuppel(C)
    st = (k - Pos(0, 0, -1.0) * k) & h.box(-50, 200, -C["streifen_b"] / 2, C["streifen_b"] / 2, z1 + 0.6, 100)
    schale = s - oben                                                  # mit Kasten schneiden, nicht mit dem Deckel (OCC-stabil)
    d_e, t_e = C["m25_einsatz"]
    for x, y in C["deckel_schrauben_b"]:
        schale += h.cyl_z(x, y, zt - 6.0, zt, 7.0)
        schale -= h.cyl_z(x, y, zt - t_e - 0.5, zt + 1, d_e)
        deckel -= h.cyl_z(x, y, zt - 1, z1 + 20, C["m25"])
        oben_z = (deckel & h.cyl_z(x, y, zt, z1 + 20, 1.0)).bounding_box().max.Z
        deckel -= h.cyl_z(x, y, oben_z - 1.6, oben_z + 20, 5.0)        # Linsenkopf versenkt
    haken, nut = haken_teile(C)
    schale += haken
    deckel -= nut
    for x, y in C["ballen_schrauben"]:                                 # Einschmelzmutter von unten in Boden + Wiege
        schale -= h.cyl_z(x, y, z0 - 1, z0 + t_e + 0.5, d_e)
    T["schale_unten"] = schale
    T["deckel"] = deckel - st
    T["akzent_streifen"] = st
    unter = h.box(-50, 200, -100, 100, z0 - 100, z0)
    T["daumen_bock"] = ballen(C)
    for f in C["sensor_finger"]:                                       # Sensordraehte in die Hand
        k = draht_kanal(C, f)
        T["schale_unten"] = T["schale_unten"] - k
        if f == "daumen":
            T["daumen_bock"] = T["daumen_bock"] - k
    mit_ring(C, T)                                                     # Akzentring: eigenes Druckteil (orange), aufgeklebt
    pose = pose or {f: anteil for f in m.FINGER}
    for f in m.FINGER:
        T.update(finger_teile(C, f, winkel(C, pose[f], f)))
    return T


def zahlen(C=CB):
    import time
    t0 = time.time()
    T = teile(C)
    print("Handflaeche", C["palm"], "statt (84, 68, 38)")
    print("gueltig:", [n for n, x in T.items() if not x.is_valid] or "alle",
          " mehrteilig:", [(n, len(x.solids())) for n, x in T.items() if len(x.solids()) != 1 and not n.startswith("servo")] or "keine")
    kauf = [n for n in T if n.startswith(("servo_", "rolle_", "elektronik"))]
    treffer = {}
    import itertools
    for a, b in itertools.combinations(kauf + ["schale_unten", "deckel"], 2):
        if a.startswith(("schale", "deckel")) and b.startswith(("schale", "deckel")):
            continue
        v = (T[a] & T[b]).volume
        if v > 0.05:
            treffer[f"{a}/{b}"] = round(v, 2)
    print("Kollisionen Kaufteile/Schale:", treffer or "keine")
    luecken = wand_luecken(C)
    print("Wand < 2.6 mm um Kaufteile (mm3):", luecken or "keine")
    luft = {}
    for f in m.FINGER:
        P = sehnen_pfad(C, f)
        for a, b in zip(P[:2], P[1:3]):
            seil = m._strecke(a + (b - a) / np.linalg.norm(b - a) * 0.6, b, 0.8 + 2.0)
            for n in kauf:
                if n == f"rolle_{f}":
                    continue
                v = (seil & T[n]).volume
                if v > 0:
                    luft[f"{f}/{n}"] = round(v, 2)
    print("Sehne < 1 mm an Kaufteilen:", luft or "keine")
    knick = {}
    for f in m.FINGER:
        P = sehnen_pfad(C, f)
        ks = []
        for a, b, c in zip(P, P[1:], P[2:]):
            u, v = b - a, c - b
            ks.append(round(math.degrees(math.acos(np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1))), 1))
        knick[f] = ks
    print("Knicke je Sehne (Grad):", knick)
    g = m.gewicht({n: (x + T["akzent_streifen"] if n == "deckel" else x) for n, x in T.items() if n != "akzent_streifen"}, C)
    print(f"Gewicht ca. {sum(g.values()):.0f} g   Zeit {time.time() - t0:.0f} s")
    return T


def check(C=CB):
    """Bewegung 0/50/100 % gegen Hand und Nachbarn, Anschlaege, Spitzgriff."""
    import itertools
    from hand_a2_check import schnitt
    T = teile(C)
    feste = [T[k] for k in ("schale_unten", "deckel", "akzent_streifen", "daumen_bock")]   # einzeln: Vereinigung stuerzt in OCC ab

    def gegen_hand(x):
        return sum(schnitt(x, q) for q in feste)
    treffer = {}
    for a in (0.0, 0.5, 1.0):
        G = {}
        for f in m.FINGER:
            G.update({n: x for n, x in finger_teile(C, f, winkel(C, a, f)).items() if n.startswith("glied_")})
        for n, x in G.items():
            v = gegen_hand(x)
            if v > 0.5:
                treffer[f"{int(a * 100)}% {n}/hand"] = round(v, 1)
        for (p, sp), (q, sq) in itertools.combinations(G.items(), 2):
            fp, fq = p.split("_")[1], q.split("_")[1]
            if "daumen" in (fp, fq) and fp != fq and a == 1.0:
                continue
            v = schnitt(sp, sq)
            if v > 0.5:
                treffer[f"{int(a * 100)}% {p}/{q}"] = round(v, 1)
    print("Kollisionen Bewegung 0/50/100 %:", treffer or "keine")
    Dk = {a: finger_teile(C, "daumen", winkel(C, a, "daumen"))["glied_daumen_2"] for a in np.linspace(0, 1, 6)}
    Zk = {a: finger_teile(C, "zeige", winkel(C, a, "zeige"))["glied_zeige_2"] for a in np.linspace(0, 1, 6)}
    p = min(itertools.product(Dk, Zk), key=lambda q: (Dk[q[0]].center() - Zk[q[1]].center()).length)
    d = 0.0 if schnitt(Dk[p[0]], Zk[p[1]]) > 0 else Dk[p[0]].distance_to(Zk[p[1]])
    print(f"Spitzgriff: Abstand {d:.1f} mm bei Daumen {p[0]:.0%}, Zeige {p[1]:.0%}")
    return not treffer and d <= 1.0


SCHWARZ = dict(color="#1a1c20", rough=0.5)
AKZENT = dict(color="#ff5a1f", rough=0.45)


WEISS = dict(color="#e6e8eb", rough=0.4)


def stil(n):
    """Zweifarbig wie das Vorbild: Handflaeche weiss, Finger schwarz, Orange nur als kleiner Akzent."""
    if n.startswith("akzent_"):
        return AKZENT
    if n.startswith(("schale_", "deckel", "daumen_bock")):
        return WEISS
    if n.startswith("stift_"):
        return dict(color="#9aa3ad", rough=0.25, metal=0.9)
    if n.startswith(("servo_", "rolle_", "elektronik")):
        return dict(color="#2d5fb0", rough=0.5)
    return SCHWARZ


def mit_ring(C, T):
    """Akzentring am Handgelenk (Kuppel und Streifen sind schon in teile())."""
    xa, xe, d = C["ring"]
    T["akzent_ring"] = h.cyl_x(xa, xe, 0, 0, d) - h.cyl_x(xa - 1, xe + 1, 0, 0, C["hals_d"] + 0.4)
    return T


POSEN = {"offen": {"zeige": 0.08, "mittel": 0.1, "ring": 0.13, "klein": 0.16, "daumen": 0.1},   # leicht gebeugt wie eine ruhende Hand
         "spitzgriff": {"zeige": 0.6, "mittel": 0.75, "ring": 0.85, "klein": 0.9, "daumen": 0.2}}


def bild(schnell, C=CB):
    import hand_a_bild as b1
    import hand_konzepte as hk
    import studio
    n = 12 if schnell else 40

    def netze(T, dz=0.0):
        out = []
        for k, x in T.items():
            if k.startswith(("servo_", "rolle_", "elektronik")):
                continue                                            # in der geschlossenen Hand unsichtbar
            mm = hk.netz(x, 0.1)
            mm.points = np.asarray(mm.points) + (0, 0, dz)
            out.append((mm, stil(k)))
        return out

    ansichten = {"b_ruecken": ("offen", (100.0, 5.0, 75.0), (-0.35, 0.55, 0.75), 320),
                 "b_seite": ("spitzgriff", (100.0, 5.0, 70.0), (0.62, 0.70, 0.30), 340),
                 "b_vorne": ("spitzgriff", (100.0, 5.0, 70.0), (0.95, -0.15, 0.35), 340)}
    for name, (pose, fok, rich, abst) in ansichten.items():
        szene = [(studio.prepare(x), st) for x, st in netze(mit_ring(C, teile(C, pose=POSEN[pose])), 90.0)]
        rich = np.array(rich)
        cam = tuple(np.array(fok) + abst * rich / np.linalg.norm(rich))
        studio.render(szene, str(hk.OUT / f"{name}.png"), cam, focal=fok, fov=30, n=n, size=(1400, 1000))
        print("Bild:", hk.OUT / f"{name}.png")
    q = hk.POSE
    hk.FLANSCH = h.C["horn_achse"]
    tr = hk.pose_trafo(q, 0.0)
    szene = [(x, b1.ARM) for x in hk.arm_netze(q)]
    for x, st in netze(mit_ring(C, teile(C, pose=POSEN["spitzgriff"]))):
        x.points = tr(np.asarray(x.points))
        szene.append((x, st))
    szene = [(studio.prepare(x), st) for x, st in szene]
    mitte = tr(np.array([[85.0, 0.0, -10.0]]))[0]
    cam = tuple(mitte + 480 * np.array((0.55, 0.72, 0.30)) / np.linalg.norm((0.55, 0.72, 0.30)))
    studio.render(szene, str(hk.OUT / "b_arm.png"), cam, focal=tuple(mitte), fov=26, n=n, size=(1500, 1000))
    print("Bild:", hk.OUT / "b_arm.png")


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "zahlen")
    if wahl == "zahlen":
        zahlen()
    elif wahl == "check":
        sys.exit(0 if check() else 1)
    else:
        bild("--schnell" in sys.argv)
