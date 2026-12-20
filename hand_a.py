"""Konzept A (ANTHRO), Phase 1: Adapterflansch + Handflaechen-Schale mit 5 MG90S, Seilrollen, Sehnenloecher.

Hand-Koordinaten: Ursprung = Mitte Servohorn des Roll-Abtriebs (Hornflaeche), +X = Roll-Achse nach aussen,
+Y = Daumenseite, -Z = Handflaeche (Greifseite), +Z = Handruecken.
Am Arm-CAD gemessen (arm.brep, Koerper #743/#744/#759, siehe docs/phase1.md):
  Achse y -0.88, z 346.06, Hornflaeche x 228.7; Horn O19.2 mit 4 x M3-Gewinde auf Quadrat 9.9;
  Mittelschraube M3, Kopf O5.5 steht 2.8 mm ueber; feste Gabel des Handgelenks endet bei x 227.4.
Der Original-Greifer (Platte #744 mit 4 Schrauben, Greiferservo, Backe) wird abgebaut, die Mittelschraube bleibt.

Aufbau:
  schale_unten  Handflaeche + Seitenwaende + Hals mit Flanschplatte (ein Druckteil)
  deckel        Handruecken, mit 6 x M2.5 auf die Schale geschraubt
  servo_*       5 x MG90S (Kaufteil), Welle zeigt zur Handflaeche (-Z), Laschen liegen auf Stegen
  rolle_*       Seilrollen O16 auf den Servowellen (Druckteil), 180 Grad = 25 mm Sehnenweg
  elektronik    Platzhalter fuer Servo-Steuerung (ESP32-C3 + PCA9685, offen)
Masse in C, Teile in teile(C). Check: hand_a_check.py, Bilder: hand_a_bild.py.
"""
import math

from build123d import Box, Cylinder, Pos, Rot, fillet, Compound

# ---------------- Masse ----------------
C = {
    # Arm (gemessen)
    "horn_achse": (228.7, -0.88, 346.06),        # Hornflaeche im Arm-CAD (L-Stellung)
    "horn_d": 19.2, "horn_quadrat": 9.9, "horn_gewinde_tief": 2.5,
    "mittelschraube": (5.5, 2.8),                # Kopf O, Kopfhoehe ueber Hornflaeche
    "gabel_ende_x": -1.3,                        # feste Teile enden 1.3 mm hinter der Hornflaeche
    # Druck (PETG)
    "wand": 2.6, "spiel": 0.25, "m3": 3.4, "m3_kopf": (5.8, 3.2), "m25": 2.9, "m25_einsatz": (3.6, 4.0),
    # Flansch und Hals
    "flansch_t": 3.5, "hals_d": 30.0, "hals_l": 9.0, "mitte_loch": 11.0,
    # Handflaeche
    "palm": (84.0, 68.0, 38.0),                  # Laenge ab Hornflaeche bis Vorderkante (x), Breite (y), Dicke (z)
    "palm_r": 6.0, "palm_z": -0.5,               # Rundung, Mitte der Dicke relativ zur Roll-Achse
    "deckel_t": 6.0,                             # Deckel = oberste 6 mm (Wand + Rand)
    # MG90S laut Datenblatt; Laschenhoehe und Wellenlage MESSEN
    "servo": {"l": 22.8, "b": 12.2, "h": 22.7, "laschen_l": 32.2, "laschen": (15.9, 18.4), "welle_h": 28.5,
              "welle_x": 5.9, "dom_d": 11.8, "dom_h": 25.5, "loch_abstand": 27.8, "g": 13.4},
    "rolle": (16.0, 5.5, 0.5, 2.5),              # O, Dicke, Luft zum Dom, Ueberstand unter dem Wellenende (Schraubenkopf)
    "servo_luft": 1.2,                           # Steg zwischen den Servos
    # Lage der Servos: Fingerservos in einer Reihe quer, abwechselnd gedreht (Rollen versetzt)
    "finger_x": 63.5,                            # Mitte der Fingerservos
    "daumen_servo": (30.0, 19.0),                # Mitte Daumenservo (x, y)
    "elektronik": ((29.5, -11.0), (28.0, 24.0, 10.0)),   # Mitte (x, y), Groesse
    # Sehnen: Austritt vorne je Finger (y), Daumen seitlich (x)
    "finger_y": {"zeige": 21.5, "mittel": 7.0, "ring": -7.5, "klein": -21.0}, "daumen_aus_x": 34.0,
    "sehne_d": 2.0,                              # Loch fuer Sehne (Dyneema 0.8) mit PTFE-Schlauch 2 mm
    # Deckelschrauben (x, y) im Schalenrand
    "deckel_schrauben": ((15.0, 28.5), (15.0, -28.5), (45.5, 29.0), (45.5, -29.0), (79.0, 27.5), (79.0, -27.5)),
    "petg": 1.27e-3, "fuell": 0.45,              # Druckteile mit 4 Waenden: ca. 45 % des Volumens
}


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cyl_z(x, y, z0, z1, d):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(d / 2, z1 - z0)


def cyl_x(x0, x1, y, z, d):
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(d / 2, x1 - x0)


def cyl_y(x, y0, y1, z, d):
    return Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(d / 2, y1 - y0)


def rbox(x0, x1, y0, y1, z0, z1, r):
    b = box(x0, x1, y0, y1, z0, z1)
    return fillet(b.edges(), r) if r > 0 else b


# ---------------- Lagen ----------------
def palm_grenzen(C):
    L, B, T = C["palm"]
    x0 = C["hals_l"]
    z0 = C["palm_z"] - T / 2
    return x0, L, -B / 2, B / 2, z0, z0 + T


def servos(C):
    """Lage je Servo: name -> (Mitte x, Mitte y, Welle vorne?, Finger). Welle zeigt nach -Z."""
    S, a = C["servo"], C["servo_luft"]
    ys = [(1.5 - i) * (S["b"] + a) for i in range(4)]
    out = {}
    for i, (f, y) in enumerate(zip(("zeige", "mittel", "ring", "klein"), ys)):
        out[f] = (C["finger_x"], y, i % 2 == 0, f)
    out["daumen"] = (*C["daumen_servo"], True, "daumen")
    return out


def servo_z(C):
    """z der Servo-Rueckseite (Boden), Laschen-Unterseite und Rollen-Unterkante. Welle nach -Z.
    Die Rolle steckt auf der Wellenverzahnung: Oberkante Rolle = Dom + Luft, Wellenende liegt in der Rolle."""
    x0, x1, y0, y1, z0, z1 = palm_grenzen(C)
    S, (rd, rt, rl, ru) = C["servo"], C["rolle"]
    unten = z0 + C["wand"] + 0.5                       # Rollen-Unterkante, 0.5 mm ueber der Handflaechen-Wand
    boden = unten + rt + rl + S["dom_h"]               # Servo-Rueckseite
    return boden, boden - S["laschen"][1], unten


def wellenpunkt(C, name):
    """(x, y) der Servowelle."""
    x, y, vorne, _ = servos(C)[name]
    S = C["servo"]
    return x + (S["l"] / 2 - S["welle_x"]) * (1 if vorne else -1), y


# ---------------- Teile ----------------
def servo_koerper(C, name):
    """MG90S als einfache Huelle: Gehaeuse, Laschen, Dom + Welle (zeigt nach -Z)."""
    S = C["servo"]
    x, y, vorne, _ = servos(C)[name]
    boden, _, _ = servo_z(C)
    wx, wy = wellenpunkt(C, name)
    k = box(x - S["l"] / 2, x + S["l"] / 2, y - S["b"] / 2, y + S["b"] / 2, boden - S["h"], boden)
    k += box(x - S["laschen_l"] / 2, x + S["laschen_l"] / 2, y - S["b"] / 2, y + S["b"] / 2, boden - S["laschen"][1], boden - S["laschen"][0])
    k += cyl_z(wx, wy, boden - S["dom_h"], boden - S["h"] + 0.01, S["dom_d"])
    k += cyl_z(wx, wy, boden - S["welle_h"], boden - S["dom_h"] + 0.01, 4.8)
    return k


def rolle(C, name):
    rd, rt, rl, ru = C["rolle"]
    _, _, unten = servo_z(C)
    wx, wy = wellenpunkt(C, name)
    r = cyl_z(wx, wy, unten, unten + rt, rd)
    if C.get("rille_v"):                                  # Phase 3: V-Rille, Flanken 50 Grad, ohne Ueberhang druckbar
        from build123d import Cone
        rg, grund, fl = rd / 2 - 1.5, 0.9, 1.8            # Rillengrund-Radius, Breite am Grund, Flankenhoehe
        za = unten + (rt - grund - 2 * fl) / 2
        kern = Pos(wx, wy, za + fl / 2) * Cone(rd / 2, rg, fl) + cyl_z(wx, wy, za + fl, za + fl + grund, 2 * rg)
        kern += Pos(wx, wy, za + fl + grund + fl / 2) * Cone(rg, rd / 2, fl)
        r -= cyl_z(wx, wy, za, za + 2 * fl + grund, rd + 1) - kern
        # Sehnen-Anker: Querloch vom Rillengrund nach innen, Laengsloch durch die Rolle, unten verknoten
        r -= cyl_z(wx + 5.0, wy, unten - 1, unten + rt + 1, 1.2)
        r -= cyl_x(wx + 4.4, wx + rd / 2 + 1, wy, za + fl + grund / 2, 1.2)
        r -= cyl_z(wx + 5.0, wy, unten - 1, unten + 2.0, 2.8)          # Knoten versenkt (unter der Rolle nur 0.5 mm Luft)
        r -= cyl_z(wx, wy, unten - 1, unten + 1.8, 4.2)                # Kopf der Wellenschraube M2 versenkt; Steg zur Verzahnung 0.7
    else:
        r -= cyl_z(wx, wy, unten + 1.6, unten + rt - 1.6, rd + 1) - cyl_z(wx, wy, unten, unten + rt, rd - 3.0)   # Rille fuer die Sehne
    r -= cyl_z(wx, wy, unten - 1, unten + rt + 1, 2.2)                                                         # Schraube M2 der Welle
    r -= cyl_z(wx, wy, unten + rt - 3.0, unten + rt + 1, 4.9)                                                  # Verzahnung, 3 mm tief
    return r


def elektronik(C):
    (x, y), (l, b, h) = C["elektronik"]
    _, _, _, _, z0, z1 = palm_grenzen(C)
    zt = z1 - C["deckel_t"] - 0.5
    return box(x - l / 2, x + l / 2, y - b / 2, y + b / 2, zt - h, zt)


def huelle(C):
    """Aussenform: Hals + Handflaeche, noch massiv."""
    x0, x1, y0, y1, z0, z1 = palm_grenzen(C)
    s = rbox(x0, x1, y0, y1, z0, z1, C["palm_r"]) + cyl_x(0, x0 + C["palm_r"], 0, 0, C["hals_d"])
    if C.get("hals_kegel"):                              # Optik: Hals weitet sich zur Handflaeche (Handgelenk)
        from build123d import Cone
        xa, r1 = C["hals_kegel"]
        s += Pos((xa + x0 + 0.5) / 2, 0, 0) * Rot(0, 90, 0) * Cone(C["hals_d"] / 2, r1, x0 + 0.5 - xa)
    return s


def innenraum(C):
    w = C["wand"]
    x0, x1, y0, y1, z0, z1 = palm_grenzen(C)
    raum = rbox(x0 + w, x1 - w, y0 + w, y1 - w, z0 + w, z1 - w, C["palm_r"] - w)
    raum += cyl_x(C["flansch_t"], x0 + C["palm_r"], 0, 0, C["hals_d"] - 2 * w)      # Hals hohl, Flanschplatte bleibt
    return raum


def stege(C):
    """Auflagen fuer die Servolaschen und Schraubdome M2 (Servoschrauben von hinten)."""
    S = C["servo"]
    _, _, _, _, z0, _ = palm_grenzen(C)
    boden, lasche, _ = servo_z(C)
    out = []
    for n, (x, y, vorne, _) in servos(C).items():
        for s in (-1, 1):
            xe = x + s * (S["laschen_l"] / 2 - 2.4)
            st = box(xe - 2.4, xe + 2.4, y - S["b"] / 2, y + S["b"] / 2, z0 + 1, lasche)
            st -= cyl_z(x + s * S["loch_abstand"] / 2, y, lasche - 6, lasche + 1, 1.8)        # M2 x 8, selbstschneidend
            out.append(st)
    return out


def schale_und_deckel(C):
    w = C["wand"]
    x0, x1, y0, y1, z0, z1 = palm_grenzen(C)
    s = huelle(C) - innenraum(C)
    for st in stege(C):
        s += st
    for x, y in C["deckel_schrauben"]:                                     # Dome fuer Einschmelzmuttern M2.5
        s += cyl_z(x, y, z0 + 1, z1 - C["deckel_t"], 6.6) & huelle(C)
    # Flansch: 4 x M3 auf Quadrat, Mittelloch fuer den Schraubenkopf
    q = C["horn_quadrat"] / 2
    for sy in (-q, q):
        for sz in (-q, q):
            s -= cyl_x(-1, C["flansch_t"] + 1, sy, sz, C["m3"])
    s -= cyl_x(-1, C["flansch_t"] + 1, 0, 0, C["mitte_loch"])
    # Servos und Rollen frei machen (Spiel), Sehnen nach vorne und zum Daumen
    for n in servos(C):
        s -= servo_tasche(C, n)
        s -= rollen_raum(C, n)
    for f, y in C["finger_y"].items():
        _, _, unten = servo_z(C)
        s -= cyl_x(x1 - w - 8, x1 + 1, y, unten + C["rolle"][1] / 2, C["sehne_d"])
    _, _, unten = servo_z(C)
    if C.get("daumen_seitenloch", True):                                 # Phase 2: Daumen-Sehne im PTFE-Kanal statt Seitenloch
        s -= cyl_y(C["daumen_aus_x"], y1 - w - 8, y1 + 1, unten + C["rolle"][1] / 2, C["sehne_d"])
    # Deckel abtrennen
    zt = z1 - C["deckel_t"]
    deckel = s & box(x0 + C["palm_r"], 200, -100, 100, zt, 100)              # Hals gehoert zur Schale
    hals_r = max(C["hals_d"] / 2, C["hals_kegel"][1] if C.get("hals_kegel") else 0)
    deckel += s & box(x0, x0 + C["palm_r"], -100, 100, max(zt, hals_r + 0.01), 100)
    schale = s - deckel
    for x, y in C["deckel_schrauben"]:
        schale -= cyl_z(x, y, zt - C["m25_einsatz"][1], zt + 1, C["m25_einsatz"][0])
        if not C.get("deckel_von_unten"):
            deckel -= cyl_z(x, y, zt - 1, z1 + 1, C["m25"])
            deckel -= cyl_z(x, y, z1 - 1.6, z1 + 1, 5.0)                 # Kopf versenkt
    return schale, deckel


def servo_tasche(C, n):
    """Ausschnitt fuer ein Servo: Gehaeuse, Laschen und Dom einzeln, je mit Spiel (nicht die ganze Bounding-Box)."""
    S, sp = C["servo"], C["spiel"]
    x, y, vorne, _ = servos(C)[n]
    boden, _, _ = servo_z(C)
    wx, wy = wellenpunkt(C, n)
    t = box(x - S["l"] / 2 - sp, x + S["l"] / 2 + sp, y - S["b"] / 2 - sp, y + S["b"] / 2 + sp, boden - S["h"] - sp, boden + sp)
    t += box(x - S["laschen_l"] / 2 - sp, x + S["laschen_l"] / 2 + sp, y - S["b"] / 2 - sp, y + S["b"] / 2 + sp,
             boden - S["laschen"][1] - sp, boden + sp)                     # Laschen von hinten einschiebbar
    t += cyl_z(wx, wy, boden - S["welle_h"] - sp, boden - S["h"] + 0.1, S["dom_d"] + 2 * sp)
    return t


def rollen_raum(C, n):
    rd, rt, _, _ = C["rolle"]
    _, _, unten = servo_z(C)
    wx, wy = wellenpunkt(C, n)
    return cyl_z(wx, wy, unten - 0.3, unten + rt + 0.5, rd + 2 * C["spiel"] + 0.5)


def _aufweiten(bb, s):
    return (bb.min.X - s, bb.max.X + s, bb.min.Y - s, bb.max.Y + s, bb.min.Z - s, bb.max.Z + s)


def teile(C=C):
    schale, deckel = schale_und_deckel(C)
    T = {"schale_unten": schale, "deckel": deckel, "elektronik": elektronik(C)}
    for n in servos(C):
        T[f"servo_{n}"] = servo_koerper(C, n)
        T[f"rolle_{n}"] = rolle(C, n)
    return T


DRUCK = ("schale_unten", "deckel", "rolle_")
KAUF_G = {"servo_": C["servo"]["g"], "elektronik": 8.0}


def gewicht(T, C=C):
    g = {}
    for n, s in T.items():
        if n.startswith(DRUCK):
            g[n] = s.volume * C["petg"] * (C["fuell"] if not n.startswith("rolle_") else 1.0)
        else:
            g[n] = next(v for k, v in KAUF_G.items() if n.startswith(k))
    g["schrauben"] = 4 * 0.9 + 6 * 0.5 + 10 * 0.3
    return g


if __name__ == "__main__":
    T = teile()
    for n, s in T.items():
        bb = s.bounding_box()
        print(f"{n:16s} {s.is_valid}  x {bb.min.X:6.1f}..{bb.max.X:6.1f}  y {bb.min.Y:6.1f}..{bb.max.Y:6.1f}  z {bb.min.Z:6.1f}..{bb.max.Z:6.1f}")
    g = gewicht(T)
    print("Gewicht g:", {k: round(v, 1) for k, v in g.items()}, "Summe", round(sum(g.values())))
