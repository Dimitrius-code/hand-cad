"""Konzept C, Phase 0 (Machbarkeit): abdockbare 5-Finger-Hand, die am RoArm greift und allein auf den Fingern laeuft.

Je Finger 2 Mikroservos, beide in der Handflaeche (wie AmazingHand): einer dreht das Grundgelenk (MCP) direkt, der zweite
das Mittelgelenk (PIP) ueber eine Schubstange durch das Grundglied. Keine Sehnen, aktiv in beide Richtungen.
Mittel- und Endglied sind ein Teil (Endgelenk fest CC["dip_fest"]). Daumen: Wurzelservo schraeg (Opposition) + Mittelgelenk.
Servos direkt am 1S-LiPo (ES9051: 3.6-5.3 V laut Haendler, MESSEN), kein 5-V-Wandler.
Akku + Elektronik als Pack auf dem Handruecken, Kupplung zum Arm als Bajonett: der Roll-Servo des Arms dreht zum Loesen,
waehrend die Hand auf den Fingern steht. Magnete zentrieren und halten spielfrei. Keine elektrische Verbindung zum Arm
(WLAN zum ROS-PC, Laden per USB-C).

Hand-Koordinaten wie bei A/B: Ursprung Hornmitte, +X Roll-Achse nach aussen, +Y Daumenseite, -Z Handflaeche.
Phase 0 ist grob: Quader/Zylinder fuer Volumen, Gewicht, Platz und Bilder; Feinform kommt in Phase 1/2.

Aufruf: python hand_c.py [zahlen|bild] [--schnell]
"""
import math
import sys

import numpy as np
from build123d import Axis, Box, Cone, Cylinder, Polygon, Pos, Rot, extrude, fillet

CC = {
    # Servo EMAX ES9051 (Datenblatt/Haendler: 19.74 x 8.34 x 23.25 inkl. Welle, 4.1-4.3 g, 0.7-0.8 kg cm bei 4.8 V)
    "servo": {"l": 19.8, "b": 8.4, "h_koerper": 16.5, "h_welle": 23.3, "welle_x": 5.0, "g": 4.3, "kgcm": 0.7},   # h_koerper MESSEN
    "wand": 2.6, "spiel": 0.25, "fuell": 0.45, "petg": 1.27e-3,
    # Kupplung (Bajonett, Arm- und Handseite), x-Bereiche
    "kupplung": {"d": 42.0, "arm_x": (0.0, 9.0), "hand_x": (9.0, 13.0), "magnet": (5.0, 2.5, 0.37), "n_magnet": 6},   # Phase 2: Buchse am Arm
    # Handflaeche: x-Bereich, halbe Breite, z unten/oben
    "palm": (13.0, 84.0, 45.0, -17.0, 14.0), "rahmen": 0.7,     # Servos stehend (Phase 1); offener Rahmen = 70 % der Schale (Annahme, Phase 2)
    "pack": ((17.0, 41.0), (-20.0, 20.0), (-13.0, -5.0)),          # Akku + Platinen IN der Handflaeche hinter den Servos (x, y, z)
    # Finger: y der Gelenkebene, MCP-x, Gliedlaengen (Grund mit Servo, Mittel, End), Breite, Hoehe
    "finger": {"zeige": (34.5, 80.0, (40.0, 24.0, 20.0)), "mittel": (11.5, 82.0, (42.0, 26.0, 21.0)),
               "ring": (-11.5, 80.0, (40.0, 24.0, 20.0)), "klein": (-34.5, 76.0, (36.0, 20.0, 18.0))},
    "breite": 16.0, "hoehe": 14.0, "mcp_z": 3.9, "glied_fuell": 0.45,
    # Gestaenge je Finger (hand_c1.py), Rechnung raeumlich mit fester Hornlaenge. xs = Servowelle, zh = Hornmitte, za = Kugelkopf
    # (A unter dem Horn, B darueber: so kreuzen sich die Stangen nicht), l = Stange, zweig = Seite des Horns, richtung -1 = Servo um 180 Grad
    # gedreht (Welle hinten). versatz = Servopaar seitlich zur Spur, spiegel = Modul an y gespiegelt (Zeige-Paar weg vom Daumen).
    "gestaenge": {"mcp": {"r": 9.0, "rh": 9.0, "xs": -31.8, "zh": 5.0, "za": 2.6, "delta": 50.0, "l": 31.0, "zweig": 1, "richtung": -1,
                          "bereich": (-10.0, 110.0)},
                  "pip": {"r": 8.0, "rh": 8.0, "xs": -22.0, "zh": 5.0, "za": 9.0, "delta": 45.0, "l": 24.0, "zweig": 1, "richtung": 1,
                          "bereich": (-10.0, 130.0)},
                  "parallel": {"r": 4.0, "phi0": 25.0}, "servo_dy": 4.6,
                  "versatz": {"zeige": 2.3, "mittel": 1.15, "ring": 1.15, "klein": 2.3}, "spiegel": ("zeige", "mittel")},
    # Daumen: Wurzelpunkt, Richtung der Wurzelachse (Drehachse fuer Opposition), Glieder (Grund mit Servo, End)
    "daumen": {"p": (49.2, 45.4, -8.7), "achse": (-0.552, 0.664, -0.504), "start": (0.787, 0.615, -0.052),
               "laengen": (38.0, 30.0)},                         # per Zufallssuche (Spitzgriff, nie durch die Handflaeche)
    "dip_fest": 20.0,                                               # Mittel- + Endglied ein Teil, Endgelenk fest 20 Grad gebogen
    "grenzen": {"mcp": (-10.0, 110.0), "pip": (0.0, 105.0), "abs": (-10.0, 130.0), "cmc": (0.0, 90.0), "daumen_mcp": (-45.0, 80.0)},
    # Kaufteile: Gramm (MESSEN, wenn nur Haendlerangabe)
    "kauf_g": {"servos": 10 * 4.3, "akku_1s_300mAh": 7.5, "esp32_c3": 2.0, "pca9685": 2.0,
               "lader_usb_c": 1.5, "magnete": 6 * 0.37, "schrauben_einsaetze": 2.0, "stifte": 2.0, "schubstangen": 2.0,
               "kabel": 5.0, "fsr_pads": 2.0},
    "arm_seite": ("kupplung_arm", "magnete_arm"),                  # bleibt beim Abdocken am Arm
    "max_g": 200.0,                                                 # Nutzlast RoArm-M3-Pro laut Waveshare (MESSEN)
    # Stehen: Gelenkwinkel (Grad) je Finger, Bodenfreiheit
    # Phase 3: Daumen streckt im Stand nach aussen (Mittelgelenk negativ), sonst steckt er im Zeigefinger
    "stand": {"zeige": (43.0, 27.0), "mittel": (110.0, 20.0), "ring": (109.0, 14.0), "klein": (82.0, 23.0), "daumen": (62.0, -44.0)},   # Suche
    "derating": 0.5,                                                # Dauer-Haltemoment = 50 % vom Datenblatt
}
FINGER4 = ("zeige", "mittel", "ring", "klein")


# ---------------- Kinematik (numpy, schnell) ----------------
def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot(achse, a):
    k = np.asarray(achse, float) / np.linalg.norm(achse)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def finger_punkte(C, f, mcp, pip):
    """Gelenkpunkte MCP, PIP, DIP, Spitze eines Fingers (Grad). Beugen = um +Y, Spitze Richtung -Z."""
    y, x, L = C["finger"][f]
    p = np.array((x, y, C["mcp_z"]))
    pts, R = [p], np.eye(3)
    for a, l in zip((mcp, pip, C["dip_fest"]), L):
        R = R @ _ry(math.radians(a))
        p = p + R @ (l, 0, 0)
        pts.append(p)
    return np.array(pts)


def daumen_punkte(C, cmc, mcp):
    """Daumen: Wurzel dreht um die schraege Achse (Opposition), Mittelgelenk beugt senkrecht dazu."""
    d = C["daumen"]
    p0, a = np.array(d["p"]), np.asarray(d["achse"], float) / np.linalg.norm(d["achse"])
    R = _rot(a, math.radians(cmc))
    u = R @ np.asarray(d["start"], float)
    u /= np.linalg.norm(u)
    n = np.cross(a, u)                                             # Beugeachse des Mittelgelenks
    p1 = p0 + d["laengen"][0] * u
    u2 = _rot(n, math.radians(mcp)) @ u
    return np.array([p0, p1, p1 + d["laengen"][1] * u2])


# ---------------- Design-CAD (nur Optik; Zahlen kommen aus koerper()) ----------------
def _fillet(k, r, kanten=None):
    """Fillet mit Rueckfall auf kleinere Radien (OCC scheitert bei zu grossen)."""
    for f in (1.0, 0.8, 0.6, 0.4):
        try:
            return fillet(kanten if kanten is not None else k.edges(), r * f)
        except Exception:
            continue
    return k


def _glied(l, b, hh, spitze=False):
    """Kapsel: Querschnitt fast oval, Enden rund; die Spitze stark gerundet."""
    k = Box(l, b, hh)
    k = _fillet(k, hh / 2 - 0.6, k.edges().filter_by(Axis.X))
    k = _fillet(k, min(b, hh) / 2 - 0.8 if spitze else 2.5, k.edges().filter_by(Axis.X, reverse=True))
    return k


def _palm(C):
    x0, x1, yb, z0, z1 = C["palm"]
    umriss = [(x0, -21), (x0 + 16, -yb + 3), (x1 - 16, -yb), (x1, -yb + 6), (x1, yb - 6), (x1 - 16, yb), (x0 + 16, yb - 3), (x0, 21)]
    k = Pos(0, 0, z0) * extrude(Polygon(*umriss, align=None), z1 - z0)
    k = _fillet(k, 9.0, k.edges().filter_by(Axis.Z))
    k = _fillet(k, (z1 - z0) / 2 - 1.5, k.edges().filter_by(Axis.Z, reverse=True))
    return k


def teile(C=CC, pose=None):
    """Designkoerper fuer Bilder. pose: {"mcp","pip"} je Finger + "daumen": (cmc, mcp) in Grad."""
    pose = pose or {}
    x0, x1, yb, z0, z1 = C["palm"]
    T = {}
    k = C["kupplung"]
    T["kupplung_arm"] = Pos((k["arm_x"][0] + k["arm_x"][1]) / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(k["d"] / 2, k["arm_x"][1] - k["arm_x"][0])
    T["kupplung_hand"] = Pos((k["hand_x"][0] + x0 + 6) / 2, 0, (z0 + z1) / 2 * 0.3) * Rot(0, 90, 0) * Cone(k["d"] / 2 + 1, 15.0, x0 + 6 - k["hand_x"][0])
    T["akzent_hals"] = Pos(k["hand_x"][0] + 2.0, 0, 0) * Rot(0, 90, 0) * (Cylinder(k["d"] / 2 + 1.6, 1.4) - Cylinder(k["d"] / 2 - 2, 2))
    T["palm"] = _palm(C)
    # Knoechel-Kappe (dunkel) entlang der Grundgelenke
    T["kappe"] = Pos(x1 - 7.5, 0, z1 - 0.2) * _fillet(Box(4.0, 2 * yb - 22, 1.2), 0.5)     # dunkle Fuge ueber den Knoecheln
    # Akku-Pack buendig im Handruecken: dunkles Glas-Panel + Lichtstreifen
    (px0, px1), (py0, py1), (pz0, pz1) = C["pack"]
    panel = Pos((px0 + px1) / 2, 0, z1 + 0.6) * Box(px1 - px0, py1 - py0 + 8, 2.4)
    T["panel"] = _fillet(panel, 1.1, panel.edges().filter_by(Axis.Z, reverse=True)) if False else _fillet(panel, 6.0, panel.edges().filter_by(Axis.Z))
    T["licht"] = Pos((px0 + px1) / 2, 0, z1 + 1.9) * Box(px1 - px0 - 10, 1.6, 0.4)
    b, hh = C["breite"], C["hoehe"]
    for f in FINGER4:
        q = pose.get(f, {"mcp": 0.0, "pip": 0.0})
        P = finger_punkte(C, f, q["mcp"], q["pip"])
        winkel = (q["mcp"], q["mcp"] + q["pip"], q["mcp"] + q["pip"] + C["dip_fest"])
        for i in range(3):
            l = float(np.linalg.norm(P[i + 1] - P[i]))
            m = (P[i] + P[i + 1]) / 2
            T[f"glied_{f}_{i}"] = Pos(*m) * Rot(0, winkel[i], 0) * _glied(l + (3.0 if i < 2 else 1.0), b - 0.8 * i, hh - 0.8 * i, spitze=i == 2)
            ring = Rot(90, 0, 0) * (Cylinder(hh / 2 - 1.4 - 0.4 * i, b - 0.8 * i + 0.5) - Cylinder(hh / 2 - 3.2 - 0.4 * i, b + 2))
            T[f"akzent_{f}_{i}"] = Pos(*P[i]) * Rot(0, winkel[i], 0) * ring
    cmc, dm = pose.get("daumen", (0.0, 0.0))
    P = daumen_punkte(C, cmc, dm)
    a = np.asarray(C["daumen"]["achse"], float)
    for i in range(2):
        v = P[i + 1] - P[i]
        l = float(np.linalg.norm(v))
        T[f"glied_daumen_{i}"] = Pos(*((P[i] + P[i + 1]) / 2)) * _ausrichten(v) * _glied(l + 3.0, b + 0.5 - i, hh - 0.6 * i, spitze=i == 1)
    T["akzent_daumen_0"] = Pos(*P[0]) * _ausrichten(a) * Rot(0, 90, 0) * (Cylinder(hh / 2 - 0.5, b + 1.0) - Cylinder(hh / 2 - 2.5, b + 3))
    return T


def _ausrichten(v):
    """Rot, die lokal +X auf v dreht (ueber Gier und Nick)."""
    v = np.asarray(v, float) / np.linalg.norm(v)
    gier = math.degrees(math.atan2(v[1], v[0]))
    nick = math.degrees(math.atan2(-v[2], math.hypot(v[0], v[1])))
    return Rot(0, 0, gier) * Rot(0, nick, 0)


# ---------------- Zahlen ----------------
def koerper(C=CC, pose=None):
    """Druckteile analytisch: (Masse g, Schwerpunkt) je Teil. Schalen = Oberflaeche x Wand x 1.15 (Rippen, Dome),
    Kupplungsscheiben voll x Fuellgrad. Schnell (keine OCC-Booleans), Phase 1/2 ersetzt das durch echte Volumen."""
    w, rho = C["wand"], C["petg"]
    def schale(l, b, hh):
        return 2 * (l * b + l * hh + b * hh) * w * 1.15 * rho
    out = {}
    x0, x1, yb, z0, z1 = C["palm"]
    out["palm"] = (schale(x1 - x0, 2 * yb, z1 - z0) * C["rahmen"], np.array(((x0 + x1) / 2, 0, (z0 + z1) / 2)))
    (px0, px1), (py0, py1), (pz0, pz1) = C["pack"]
    out["pack"] = (schale(px1 - px0, py1 - py0, 0) * 0.3, np.array(((px0 + px1) / 2, 0, (pz0 + pz1) / 2)))   # Halteschale innen
    k = C["kupplung"]
    for n, (a, b), r in (("kupplung_arm", k["arm_x"], k["d"] / 2), ("kupplung_hand", k["hand_x"], k["d"] / 2 + 2)):
        out[n] = (math.pi * r * r * (b - a) * rho * C["fuell"], np.array(((a + b) / 2, 0, 0)))
    pose = pose or {}
    for f in FINGER4:
        q = pose.get(f, {"mcp": 0.0, "pip": 0.0})
        P = finger_punkte(C, f, q["mcp"], q["pip"])
        for i in range(3):
            l = float(np.linalg.norm(P[i + 1] - P[i]))
            out[f"glied_{f}_{i}"] = (l * (C["breite"] - i) * (C["hoehe"] - i) * rho * C["glied_fuell"], (P[i] + P[i + 1]) / 2)
    P = daumen_punkte(C, *pose.get("daumen", (0.0, 0.0)))
    for i in range(2):
        out[f"glied_daumen_{i}"] = (float(np.linalg.norm(P[i + 1] - P[i])) * (C["breite"] + 1 - i) * (C["hoehe"] - i) * rho * C["glied_fuell"], (P[i] + P[i + 1]) / 2)
    return out


def gewicht(C=CC):
    druck = {n: g for n, (g, _) in koerper(C).items()}
    druck_g = sum(druck.values())
    kauf_g = sum(C["kauf_g"].values())
    arm_g = druck["kupplung_arm"] + C["kauf_g"]["magnete"] / 2
    return {"druck_g": round(druck_g, 1), "kauf_g": round(kauf_g, 1), "am_arm_g": round(druck_g + kauf_g, 1),
            "abgedockt_g": round(druck_g + kauf_g - arm_g, 1), "teile": {n: round(v, 1) for n, v in druck.items()}}


def schwerpunkt(C=CC, pose=None):
    """Grob: Druckteile nach Volumen, Kaufteile auf Pack (Akku, Elektronik) und Gelenke (Servos) verteilt."""
    m, s = 0.0, np.zeros(3)
    for n, (g, c) in koerper(C, pose).items():
        if n in C["arm_seite"]:
            continue
        m += g
        s += g * c
    (px0, px1), (py0, py1), (pz0, pz1) = C["pack"]
    pack_g = sum(v for k, v in C["kauf_g"].items() if k not in ("servos", "magnete", "fsr_pads"))
    s += pack_g * np.array(((px0 + px1) / 2, (py0 + py1) / 2, (pz0 + pz1) / 2))
    m += pack_g
    gs = C["servo"]["g"]
    for f in FINGER4:
        q = (pose or {}).get(f, {"mcp": 0.0, "pip": 0.0})
        P = finger_punkte(C, f, q["mcp"], q["pip"])
        s += 2 * gs * (P[0] - (C["servo"]["l"], 0, 0))
        m += 2 * gs
    P = daumen_punkte(C, *(pose or {}).get("daumen", (0.0, 0.0)))
    a = np.asarray(C["daumen"]["achse"], float) / np.linalg.norm(C["daumen"]["achse"])
    s += gs * (P[0] + 32.0 * a) + gs * P[1]                                # echte Lage aus Phase 3: Wurzelservo aussen im Bock, Mittelservo am Gelenk
    m += 2 * gs
    return s / m, m


def stand_pose(C=CC):
    st = C["stand"]
    p = {f: {"mcp": st[f][0], "pip": st[f][1]} for f in FINGER4}
    p["daumen"] = st["daumen"]
    return p


def fuesse(C=CC, pose=None):
    pose = pose or stand_pose(C)
    F = {f: finger_punkte(C, f, pose[f]["mcp"], pose[f]["pip"]) for f in FINGER4}
    F["daumen"] = daumen_punkte(C, *pose["daumen"])
    return F


def stand(C=CC):
    """Hand steht mit der Handflaeche nach unten auf den Fingerspitzen. Boden = tiefster Fuss.
    Je Bein abgehoben (Wellengang): Stabilitaetsrand (Schwerpunkt im Stuetzpolygon der anderen) und
    Gelenkmoment am hoechstbelasteten Gelenk (Kraftverteilung statisch, vereinfacht: gleichmaessig auf die Stuetzbeine)."""
    pose = stand_pose(C)
    F = fuesse(C, pose)
    spitzen = {f: P[-1] for f, P in F.items()}
    boden = min(p[2] for p in spitzen.values())
    am_boden = {f: p for f, p in spitzen.items() if p[2] < boden + 3.0}
    s, m = schwerpunkt(C, pose)
    freiheit = C["palm"][3] - boden
    G = m * 9.81e-3                                                 # N
    erg = {"am_boden": sorted(am_boden), "bodenfreiheit_mm": round(freiheit, 1), "masse_g": round(m, 1),
           "schwerpunkt": tuple(np.round(s, 1))}
    rand, moment = {}, {}
    if len(am_boden) < 4:                                           # steht nicht: Werte so, dass der Check FEHLER meldet
        erg.update(rand_mm_je_bein_weg={f: -99.0 for f in am_boden} or {"-": -99.0}, moment_max_Nmm=0.0, servo_dauer_Nmm=0.0, reserve=0.0)
        return erg
    for weg in am_boden:
        rest = {f: p for f, p in am_boden.items() if f != weg}
        rand[weg] = round(_rand(s[:2], [p[:2] for p in rest.values()]), 1)
        last = G / len(rest)
        for f in rest:
            P = F[f]
            for j in range(len(P) - 2):                            # Gelenke ausser der Spitze
                hebel = abs(P[-1][0] - P[j][0]) if f != "daumen" else float(np.linalg.norm((P[-1] - P[j])[:2]))
                moment[(f, j)] = max(moment.get((f, j), 0.0), last * hebel)
    erg["rand_mm_je_bein_weg"] = rand
    mmax = max(moment.values())
    haltem = C["servo"]["kgcm"] * 9.81 * 10 * C["derating"]         # N mm
    erg["moment_max_Nmm"] = round(mmax, 1)
    erg["servo_dauer_Nmm"] = round(haltem, 1)
    erg["reserve"] = round(haltem / mmax, 2)
    return erg


def _rand(p, poly):
    """Abstand von p zum Rand der konvexen Huelle von poly (positiv = innen)."""
    pts = sorted(map(tuple, poly))
    if len(pts) < 3:
        return -1.0
    def kreuz(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    unten, oben = [], []
    for q in pts:
        while len(unten) >= 2 and kreuz(unten[-2], unten[-1], q) <= 0:
            unten.pop()
        unten.append(q)
    for q in reversed(pts):
        while len(oben) >= 2 and kreuz(oben[-2], oben[-1], q) <= 0:
            oben.pop()
        oben.append(q)
    H = unten[:-1] + oben[:-1]
    d = []
    for a, b in zip(H, H[1:] + H[:1]):
        a, b = np.array(a), np.array(b)
        n = np.array((-(b - a)[1], (b - a)[0])) / np.linalg.norm(b - a)
        d.append(float(n @ (np.asarray(p) - a)))
    return min(d)


def griff(C=CC):
    """Spitzgriff: kleinster Abstand Daumenspitze - Zeige-/Mittelspitze ueber den Gelenkraum; Kuppenkraft am Mittelgelenk."""
    g = C["grenzen"]
    best = (1e9, None)
    DQ = [(c, m_) for c in np.linspace(*g["cmc"], 19) for m_ in np.linspace(*g["daumen_mcp"], 17)]
    D = np.array([daumen_punkte(C, c, m_)[-1] for c, m_ in DQ])
    for f in ("zeige", "mittel"):
        FQ = [(a, b) for a in np.linspace(0, g["mcp"][1], 23) for b in np.linspace(*g["pip"], 21)]
        Fp = np.array([finger_punkte(C, f, a, b)[-1] for a, b in FQ])
        d = np.linalg.norm(Fp[:, None] - D[None], axis=2)
        i, j = np.unravel_index(np.argmin(d), d.shape)
        if d[i, j] < best[0]:
            best = (float(d[i, j]), (f, round(FQ[i][0]), round(FQ[i][1]), round(DQ[j][0]), round(DQ[j][1])))
    L = C["finger"]["zeige"][2]
    kraft = C["servo"]["kgcm"] * 9.81 * 10 / (L[1] + L[2])         # N an der Kuppe, nur Mittelgelenk
    return {"abstand_mm": round(best[0], 1), "bei": best[1], "kuppenkraft_N": round(kraft, 2)}


def servo_platz(C=CC):
    """Servos stehend (Welle z): je Finger 2 nebeneinander (y +-servo_dy), Hoehe Welle + Horn + Luft passt zwischen Boden
    und Decke, aeusserste Servos innerhalb der Wand, Servo-Paar nicht breiter als das Fingerraster."""
    s, w, g = C["servo"], C["wand"], C["gestaenge"]
    x0, x1, yb, z0, z1 = C["palm"]
    horn_z = C["mcp_z"] + g["mcp"]["zh"]
    oben = (z1 - w) - (horn_z + 1.5 + 1.0)                          # Horn 1.5 dick, 1 mm Luft zur Decke
    unten = (horn_z - s["h_welle"]) - (z0 + w)
    ys = sorted(C["finger"][f][0] for f in FINGER4)
    raster = min(b - a for a, b in zip(ys, ys[1:]))
    paar = 2 * g["servo_dy"] + s["b"]
    rand = (yb - w) - (max(abs(y) for y in ys) + g["servo_dy"] + s["b"] / 2)
    return {"luft_oben_mm": round(oben, 1), "luft_unten_mm": round(unten, 1), "paar_breite_mm": round(paar, 1),
            "raster_mm": round(raster, 1), "rand_aussen_mm": round(rand, 1)}


def zahlen(C=CC):
    gw = gewicht(C)
    print("Gewicht:", {k: v for k, v in gw.items() if k != "teile"})
    print("Stehen:", stand(C))
    print("Griff:", griff(C))
    print("Servo-Platz (Rest >= 0):", servo_platz(C))


# ---------------- Bilder ----------------
POSEN = {
    "greifen": {**{f: {"mcp": 45.0, "pip": 60.0} for f in FINGER4}, "daumen": (55.0, 35.0)},
    "offen": {**{f: {"mcp": 0.0, "pip": 5.0} for f in FINGER4}, "daumen": (0.0, 10.0)},
}


def stil(n):
    if n == "licht":
        return dict(color="#ff8a2a", rough=0.3, glow=2.5)
    if n.startswith("akzent"):
        return dict(color="#ff7a1a", rough=0.3, metal=0.3)
    if n.startswith("kuppe"):
        return dict(color="#9aa3ad", rough=0.7)
    if n.startswith("glied_"):
        return dict(color="#17191d", rough=0.38, metal=0.1)
    if n in ("panel", "kappe"):
        return dict(color="#0f1114", rough=0.15, metal=0.4)
    if n.startswith("kupplung"):
        return dict(color="#b9c0c8", rough=0.25, metal=0.9)
    return dict(color="#eef0f2", rough=0.35)


def bild(schnell=False, C=CC, nur_stehen=False):
    import hand_a as h
    import hand_a_bild as b1
    import hand_konzepte as hk
    import studio
    n = 12 if schnell else 40
    OUT = hk.OUT

    def netze(T, tr=None, weg=()):
        out = []
        for k, x in T.items():
            if k in weg:
                continue
            mm = hk.netz(x, 0.1)
            if tr is not None:
                mm.points = tr(np.asarray(mm.points))
            out.append((mm, stil(k)))
        return out

    if nur_stehen:
        pass
    else:
        _arm_bild(C, h, b1, hk, studio, netze, n, OUT)
    _stehen_bild(C, hk, studio, netze, n, OUT)


def _arm_bild(C, h, b1, hk, studio, netze, n, OUT):
    # 1) am Arm, greift
    q = hk.POSE
    hk.FLANSCH = h.C["horn_achse"]
    tr = hk.pose_trafo(q, 0.0)
    szene = [(x, b1.ARM) for x in hk.arm_netze(q)] + netze(teile(C, POSEN["greifen"]), tr)
    mitte = tr(np.array([[60.0, 0.0, -10.0]]))[0]
    rich = np.array((0.55, 0.72, 0.30))
    studio.render([(studio.prepare(x), st) for x, st in szene], str(OUT / "c_arm.png"), tuple(mitte + 480 * rich / np.linalg.norm(rich)),
                  focal=tuple(mitte), fov=26, n=n, size=(1400, 1000))
    print("Bild:", OUT / "c_arm.png")


def _stehen_bild(C, hk, studio, netze, n, OUT):
    # 2) abgedockt, steht auf den Fingern (Handflaeche nach unten = Welt -Z), Boden bei z 0
    F = fuesse(C)
    boden = min(P[-1][2] for P in F.values())
    def heben(v):
        return v - (0, 0, boden - 4.0)                              # Fingerkuppe (Radius) auf den Boden
    szene = netze(teile(C, stand_pose(C)), heben, weg=C["arm_seite"])
    for name, rich, fok in (("c_stehen", (0.75, 0.55, 0.45), (50.0, 0.0, 30.0)), ("c_kupplung", (-0.85, 0.35, 0.40), (20.0, 0.0, 35.0))):
        rich = np.array(rich)
        studio.render([(studio.prepare(x), st) for x, st in szene], str(OUT / f"{name}.png"),
                      tuple(np.array(fok) + 330 * rich / np.linalg.norm(rich)), focal=fok, fov=30, n=n, size=(1400, 1000))
        print("Bild:", OUT / f"{name}.png")


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "zahlen")
    if wahl == "zahlen":
        zahlen()
    else:
        bild("--schnell" in sys.argv, nur_stehen="--stehen" in sys.argv)
