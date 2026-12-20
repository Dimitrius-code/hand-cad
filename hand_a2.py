"""Konzept A, Phase 2: Finger. Baut auf hand_a.py (Phase 1) auf und aendert dort nur Masse ueber C2.

Finger: je 3 Glieder (Daumen auch), Gelenk = Gabel (2 Laschen am vorderen Ende) + Zunge (hinteres Ende des naechsten Glieds),
Stahlstift O2 (in der Gabel gepresst, in der Zunge drehbar). Grundgelenk: Lagerbock an der Handflaeche angedruckt.
Sehne (Dyneema 0.8) im Kanal auf der Handflaechenseite, 'hebel' unter der Stiftachse, an der Fingerkuppe verknotet.
Rueckstellung: Gummischnur O1 im Kanal auf der Rueckseite, an Kuppe und Lagerbock verknotet.
Daumen: Lagerbock unten an der Handflaeche, schraeg nach vorne-innen-unten; Sehne im PTFE-Schlauch (Bowdenzug) zur Rolle.

Glied-Koordinaten: Ursprung = hinterer Stift, +X zur Spitze, Stift entlang Y, +Z = Fingerruecken. Beugen = Drehung um +Y.
Aufruf: python hand_a2.py  -> Teileliste und Gewicht. Check: hand_a2_check.py, Bilder: hand_a2_bild.py.
"""
import copy
import math

import numpy as np
from build123d import Box, Compound, Cylinder, Location, Pos, Rot, Sphere, fillet

import hand_a as h

C2 = copy.deepcopy(h.C)
C2.update({
    # Fingerwurzeln (Handkoordinaten): y, Spreizung (Grad, + = zur Daumenseite), Breite. z folgt aus der Sehnenhoehe.
    # Spreizung klein halten: gebeugt liegen die Glieder hinter dem Stift, dort laufen gespreizte Finger zusammen
    "finger": {"zeige": (23.0, 2.0, 13.5), "mittel": (7.7, 0.0, 13.5), "ring": (-7.7, -2.0, 13.5), "klein": (-22.5, -4.0, 12.5)},
    "glied_l": {"zeige": (34, 21, 17), "mittel": (37, 24, 18), "ring": (34, 22, 17), "klein": (27, 17, 15), "daumen": (30, 24, 20)},
    "glied_h": 14.0, "daumen_b": 15.0, "daumen_h": 15.0,
    "lasche": 3.0, "spiel_seite": 0.3, "spiel_achse": 0.8,          # Gabel-Laschen, Luft seitlich und laengs
    "stift": (2.0, 1.9, 2.2),                                       # Stift O, Loch in der Gabel (Pressung), Loch in der Zunge (dreht)
    "hebel": 4.5, "kanal": 1.6, "ptfe": 2.3,                        # Sehne unter der Achse, Kanal O, Kanal fuer PTFE-Schlauch 2 mm
    "fase": 5.0,                                                    # Fase der Glieder auf der Handflaechenseite (Beugeanschlag)
    "beuge_max": (80.0, 90.0, 60.0),                                # Grund-, Mittel-, Endgelenk
    "beuge_max_daumen": (60.0, 70.0, 45.0),                         # Daumen: Grundgelenk stoesst bei 67 an den Bock, voll trifft er die Handflaeche
    "bock": 3.0,                                                    # Lagerbock ragt so weit vor die Handflaeche, dann Gabel
    "daumen_lage": ((58.0, 14.0, -32.0), (-15.0, 40.0, 120.0)),      # Stift Grundgelenk, (Gier, Nick, Roll) aus der Kinematik-Suche
    "daumen_seitenloch": False,
    # Phase 3: Daumenbock eigenes Druckteil (Schale liegt flach), Platte unter dem Boden, 2 x M2.5 von innen in Einschmelzmuttern
    "daumen_platte": (38.0, 54.0, 6.0, 30.0, 5.0),                  # x0, x1, y0, y1, Dicke (x1 54: Daumen-Grundglied frei)
    "daumen_schrauben": ((42.0, 9.0), (51.0, 27.0)),                 # gesucht: Kopf 1 mm frei von Rollenraum und Servos
    "rille_v": True,
    "stift_g": 0.25, "fuell_glied": 0.6,                            # kleine Teile: 3 Waende + 20 % Fuellung, ca. 60 % Material
})
# Sehnenloecher in der Vorderwand der Handflaeche liegen bei den neuen Fingern
C2["finger_y"] = {f: v[0] for f, v in C2["finger"].items()}


def finger_z(C):
    """Fingermitte so hoch, dass der Sehnenkanal auf Hoehe der Rollenrille liegt."""
    _, _, unten = h.servo_z(C)
    return unten + C["rolle"][1] / 2 + C["hebel"]


def stift_x(C):
    return C["palm"][0] + C["bock"] + C["glied_h"] / 2 + C["spiel_achse"]


def mass(C, f):
    if f == "daumen":
        return C["daumen_b"], C["daumen_h"]
    return C["finger"][f][2], C["glied_h"]


def basis(C, f):
    """Location des Grundgelenk-Stifts in Handkoordinaten."""
    if f == "daumen":
        p, (g, n, r) = C["daumen_lage"]
        return Pos(*p) * Rot(0, 0, g) * Rot(0, n, 0) * Rot(r, 0, 0)
    y, spreiz, _ = C["finger"][f]
    return Pos(stift_x(C), y, finger_z(C)) * Rot(0, 0, spreiz)


# ---------------- Glieder ----------------
def _y_scheibe(x, r, breite):
    return Pos(x, 0, 0) * Rot(90, 0, 0) * Cylinder(r, breite)


def glied(C, f, i):
    """Glied i (0 = Grund-, 1 = Mittel-, 2 = Endglied) in Glied-Koordinaten."""
    b, hh = mass(C, f)
    L = C["glied_l"][f][i]
    t, gs, ga = C["lasche"], C["spiel_seite"], C["spiel_achse"]
    bt = b - 2 * t - 2 * gs                                         # Zungenbreite
    r = hh / 2
    ende = i == 2
    # Zunge hinten: halbrund um den Stift
    s = _y_scheibe(0, r, bt) + Pos((r + ga) / 2, 0, 0) * Box(r + ga, bt, hh)
    # Koerper volle Breite
    x0 = r + ga
    x1 = L - (b / 2 if ende else r + ga)
    koerper = Pos((x0 + x1) / 2, 0, 0) * Box(x1 - x0, b, hh)
    koerper = fillet(koerper.edges().filter_by(lambda e: abs(e.tangent_at(0).X) > 0.9), 2.5)
    s += koerper
    if ende:                                                        # Kuppe: abgerundetes Ende
        rk = min(b, hh) / 2                                         # nur vordere Haelfte, sonst ragt sie in die Gabel davor
        s += Pos(x1, 0, 0) * Rot(90, 0, 0) * Cylinder(rk, b) - Pos(x1 - rk, 0, 0) * Box(2 * rk, b + 2, hh + 2)
    else:                                                           # Gabel vorne: zwei Laschen um den naechsten Stift
        g = Pos((x1 + L) / 2, 0, 0) * Box(L - x1, b, hh) + _y_scheibe(L, r, b)
        g -= Pos(L, 0, 0) * Box(2 * (r + ga) + 0.01, bt + 2 * gs, hh + 2)
        s += g
        s -= Pos(L, 0, 0) * Rot(90, 0, 0) * Cylinder(C["stift"][1] / 2, b + 2)
    if C.get("rund"):                                               # Optik: ovales Profil, runde Kuppe in der Draufsicht
        xe = L if ende else L + r + 1
        huelle = Pos((xe - (r + 1)) / 2, 0, 0) * Box(xe + r + 1, b, hh)
        huelle = fillet(huelle.edges().filter_by(lambda e: abs(e.tangent_at(0).X) > 0.9), C["rund"])
        if ende:                                                    # Kuppe auch in der Draufsicht halbrund
            huelle &= Pos((L - b / 2 - (r + 1)) / 2, 0, 0) * Box(L - b / 2 + r + 1, b + 2, hh + 2) + \
                Pos(L - b / 2, 0, 0) * Cylinder(b / 2, hh + 2)
        s &= huelle
    s -= Rot(90, 0, 0) * Cylinder(C["stift"][2] / 2, b + 2)        # Stiftloch der Zunge
    # Beugeanschlag: Fasen auf der Handflaechenseite an beiden Koerperenden
    fa = C["fase"]
    for xe, richtung in ((x0, -1), (x1, 1)):
        if ende and richtung == 1:
            continue
        s -= Pos(xe, 0, -hh / 2) * Rot(0, 45 * richtung, 0) * Box(fa * 1.4142, b + 2, fa * 1.4142)
    # Kanaele: Sehne unten, Gummi oben, durch das ganze Glied
    e, k = C["hebel"], C["kanal"]
    lang = L + hh
    if ende and C.get("knoten_unten"):                              # Optik: Knoten in einer Tasche, nur von der Handflaeche offen
        xt = L - 6.0
        for z in (-e, e):
            s -= Pos((xt - r - 2) / 2, 0, z) * Rot(0, 90, 0) * Cylinder(k / 2, xt + r + 2)
        s -= Pos(xt, 0, (-hh / 2 - 1 + e + 1.0) / 2) * Cylinder(1.6, e + 1.0 + hh / 2 + 1)   # oben 2.5 mm geschlossen
        return s
    for z in (-e, e):
        s -= Pos(L / 2, 0, z) * Rot(0, 90, 0) * Cylinder(k / 2, lang + 4)
    if ende:                                                        # Knoten: senkrechte Loecher zum Ruecken, Mulde oben
        for xa in (L - 5.5, L - 9.0):
            s -= Pos(xa, 0, 0) * Cylinder(k / 2, hh + 2)
            s -= Pos(xa, 0, hh / 2) * Cylinder(1.8, 3.0)
    return s


def pad_raum(C, f):
    """Bereich des Griffpads am Endglied (Glied-Koordinaten): Handflaechenseite, ab hinter der Fase bis zur Kuppe."""
    b, hh = mass(C, f)
    L = C["glied_l"][f][2]
    zo = -C["hebel"] - C["kanal"] / 2 - 0.4                         # unter dem Sehnenkanal bleiben
    return Pos(L / 2 + 3, 0, (zo - hh) / 2) * Box(L, b + 2, hh + zo)


def lagerbock(C, f):
    """Gabel fuer das Grundgelenk, in Grundgelenk-Koordinaten (Stift = Ursprung). Hinten an Handflaeche angeschlossen."""
    b, hh = mass(C, f)
    t, gs, ga = C["lasche"], C["spiel_seite"], C["spiel_achse"]
    bt = b - 2 * t - 2 * gs
    r = hh / 2
    tief = 12.0 if f == "daumen" else C["bock"] + 3.0               # Block reicht so weit in die Handflaeche
    xb = -(r + ga)
    s = Pos(xb - tief / 2, 0, 0) * Box(tief, b, hh)
    s += Pos(xb / 2, 0, 0) * Box(-xb, b, hh) + _y_scheibe(0, r, b)
    if C.get("rund"):
        huelle = Pos((xb - tief + r + 1) / 2, 0, 0) * Box(r + 1 - xb + tief, b, hh)
        s &= fillet(huelle.edges().filter_by(lambda e: abs(e.tangent_at(0).X) > 0.9), C["rund"])
    s -= Box(2 * (r + ga) + 0.01, bt + 2 * gs, hh + 2)
    s -= Rot(90, 0, 0) * Cylinder(C["stift"][1] / 2, b + 2)
    e, k = C["hebel"], C["kanal"]
    s -= Pos(xb - tief / 2, 0, -e) * Rot(0, 90, 0) * Cylinder((C["ptfe"] if f == "daumen" else k) / 2, tief + 2)
    s -= Pos(xb - 3.0, 0, e) * Cylinder(k / 2, hh)                  # Gummischnur: senkrecht durch den Bock, oben verknotet
    s -= Pos(xb - 3.0, 0, e) * Rot(0, 90, 0) * Cylinder(k / 2, 6.5)
    return s


def beuge_max(C, f):
    return C["beuge_max_daumen"] if f == "daumen" else C["beuge_max"]


def winkel(C, anteil, f="zeige"):
    """Gelenkwinkel bei 'anteil' der vollen Beugung (gleichmaessig verteilt, Naeherung fuer den Sehnenzug)."""
    return tuple(anteil * m for m in beuge_max(C, f))


def glied_lagen(C, f, w):
    """Location je Glied in Handkoordinaten bei Gelenkwinkeln w."""
    loc, out = basis(C, f), []
    for i, a in enumerate(w):
        loc = loc * Rot(0, a, 0)
        out.append(loc)
        loc = loc * Pos(C["glied_l"][f][i], 0, 0)
    return out


def finger_teile(C, f, w):
    """{name: Shape} eines Fingers in Handkoordinaten: Glieder und Stifte."""
    T = {}
    b, _ = mass(C, f)
    lagen = glied_lagen(C, f, w)
    for i, lo in enumerate(lagen):
        g = glied(C, f, i)
        if i == 2 and C.get("pad"):                                 # Griffpad (TPU, Akzentfarbe): untere Haut der Kuppe
            pad = (g - Pos(0, 0, C["pad"]) * g) & pad_raum(C, f)
            T[f"pad_{f}"] = lo * pad
            g -= pad
        T[f"glied_{f}_{i}"] = lo * g
        T[f"stift_{f}_{i}"] = lo * Rot(90, 0, 0) * Cylinder(C["stift"][0] / 2, b - 0.6)
    return T


FINGER = ("zeige", "mittel", "ring", "klein", "daumen")


def rollen_ebene(C):
    """Hoehe der Rollenrille und Rillengrund-Radius."""
    _, _, unten = h.servo_z(C)
    return unten + C["rolle"][1] / 2, (C["rolle"][0] - 3.0) / 2


def bock_eingang(C, f):
    """Hinteres Ende des Sehnenkanals im Lagerbock (Handkoordinaten) und vorderes Ende (am Gelenk)."""
    _, hh = mass(C, f)
    tief = 12.0 if f == "daumen" else C["bock"] + 3.0
    xb = -(hh / 2 + C["spiel_achse"])
    b = basis(C, f)
    return (np.array(tuple((b * Pos(xb - tief, 0, -C["hebel"])).position)),
            np.array(tuple((b * Pos(xb, 0, -C["hebel"])).position)))


def tangente(C, f, ziel):
    """Ablaufpunkt der Sehne auf der Rolle von f zum Punkt ziel (xy-Ebene): die Tangente mit mehr Abstand zu den anderen Rollen."""
    zr, rg = rollen_ebene(C)
    c = np.array(h.wellenpunkt(C, f))
    d = np.array(ziel[:2]) - c
    L = float(np.linalg.norm(d))
    a, b = math.acos(min(1.0, rg / L)), math.atan2(d[1], d[0])
    andere = [np.array(h.wellenpunkt(C, g)) for g in FINGER if g != f]
    best = None
    for sg in (1, -1):
        t = c + rg * np.array((math.cos(b + sg * a), math.sin(b + sg * a)))
        ab = np.array(ziel[:2]) - t
        dm = min(float(np.linalg.norm(t + np.clip((q - t) @ ab / (ab @ ab), 0, 1) * ab - q)) for q in andere)
        if best is None or dm > best[0]:
            best = (dm, t)
    return np.array((best[1][0], best[1][1], zr))


def sehnen_pfad(C, f):
    """Polylinie der Sehne von der Rolle bis zum Gelenk (Handkoordinaten). Daumen: Stueck 1 liegt im PTFE-Schlauch."""
    hinten, vorne = bock_eingang(C, f)
    return [tangente(C, f, hinten), hinten, vorne]


def daumen_kanal(C):
    return sehnen_pfad(C, "daumen")


def _strecke(a, b, d):
    v = b - a
    L = float(np.linalg.norm(v))
    loc = Location((tuple((a + b) / 2)))
    n = v / L
    yaw = math.degrees(math.atan2(n[1], n[0]))
    pitch = math.degrees(math.atan2(-n[2], math.hypot(n[0], n[1])))
    return Pos(*((a + b) / 2)) * Rot(0, 0, yaw) * Rot(0, pitch + 90, 0) * Cylinder(d / 2, L + d)


def boecke(C, mit_daumen=True):
    s = None
    for f in FINGER:
        if f == "daumen" and not mit_daumen:
            continue
        b = basis(C, f) * lagerbock(C, f)
        s = b if s is None else s + b
    return s


def daumen_bock(C):
    """Eigenes Druckteil: Daumen-Lagerbock ausserhalb der Handflaeche + Montageplatte unter dem Boden, Einsaetze M2.5."""
    _, _, _, _, z0, _ = h.palm_grenzen(C)
    x0, x1, y0, y1, t = C["daumen_platte"]
    unter = h.box(-50, 200, -100, 100, z0 - 100, z0)                  # nur was unter der Bodenebene liegt: flache Anlage
    platte = h.box(x0, x1, y0, y1, z0 - t, z0)
    if C.get("rund"):                                               # Optik: Ecken der Platte rund
        platte = fillet(platte.edges().filter_by(lambda e: abs(e.tangent_at(0).Z) > 0.9), 5.0)
    s = (basis(C, "daumen") * lagerbock(C, "daumen") & unter) + platte
    P = sehnen_pfad(C, "daumen")
    for a, b in zip(P[:-1], P[1:]):
        s -= _strecke(a, b, C["ptfe"])
    d, tief = C["m25_einsatz"]
    for x, y in C["daumen_schrauben"]:
        s -= h.cyl_z(x, y, z0 - tief - 0.5, z0 + 1, d)
    return s


def schale2(C):
    """Schale aus Phase 1 + Lagerboecke, minus PTFE-Kanal des Daumens."""
    T = h.teile(C)
    s = T["schale_unten"]
    s += boecke(C, mit_daumen=False)
    _, _, _, _, z0, _ = h.palm_grenzen(C)
    s += basis(C, "daumen") * lagerbock(C, "daumen") & h.huelle(C) & h.box(-50, 200, -100, 100, z0, 100)   # Rest ueber dem Boden
    for x, y in C["daumen_schrauben"]:
        s -= h.cyl_z(x, y, z0 - 1, z0 + C["wand"] + 1, C["m25"])
    for f in FINGER:                                                # Sehnenweg durch Waende und Boecke frei schneiden
        a, b, _ = sehnen_pfad(C, f)
        s -= _strecke(a, b, C["ptfe"] if f == "daumen" else C["kanal"])
    return s, T


def teile(C=C2, anteil=0.0):
    schale, T = schale2(C)
    T = dict(T)
    T["schale_unten"] = schale
    T["daumen_bock"] = daumen_bock(C)
    for f in FINGER:
        T.update(finger_teile(C, f, winkel(C, anteil, f)))
    return T


DRUCK = ("schale_unten", "deckel", "rolle_", "glied_", "daumen_bock")
KAUF_G = {"servo_": C2["servo"]["g"], "elektronik": 8.0, "stift_": C2["stift_g"]}


def gewicht(T, C=C2):
    g = {}
    for n, s in T.items():
        if n.startswith(("schale_unten", "deckel")):
            g[n] = s.volume * C["petg"] * C["fuell"]
        elif n.startswith(("rolle_", "glied_", "daumen_bock")):
            g[n] = s.volume * C["petg"] * C["fuell_glied"]
        else:
            g[n] = next(v for k, v in KAUF_G.items() if n.startswith(k))
    g["schrauben"] = 4 * 0.9 + 8 * 0.5 + 10 * 0.3
    g["sehnen_gummi_ptfe"] = 4.0
    return g


if __name__ == "__main__":
    T = teile()
    for n, s in T.items():
        if n.startswith(("glied_zeige", "glied_daumen", "schale", "deckel")):
            bb = s.bounding_box()
            print(f"{n:16s} {s.is_valid} {len(s.solids())}  x {bb.min.X:6.1f}..{bb.max.X:6.1f}  y {bb.min.Y:6.1f}..{bb.max.Y:6.1f}  z {bb.min.Z:6.1f}..{bb.max.Z:6.1f}")
    g = gewicht(T)
    finger = sum(v for k, v in g.items() if k.startswith(("glied_", "stift_")))
    print("Finger g:", round(finger, 1), " Summe g:", round(sum(g.values()), 1))
