"""Konzept C, Phase 3: Daumen-Modul (2 x ES9051, Direktantrieb, keine Stangen).

Kinematik bleibt wie Phase 0 (hand_c.daumen_punkte): Wurzel dreht um die schraege Achse a durch p (Opposition, CMC),
Mittelgelenk beugt um n = a x u in p1 = p + L0 u.
  Bock      - eigenes Druckteil aussen am Handballen (2 x M2 an die Seitenwand). Haelt den CMC-Servo: Welle auf der Achse a,
              Koerper nach aussen (+a), Laengsrichtung e zeigt weg vom Schwenkbereich des Daumens.
  Grundglied- Nabe auf dem CMC-Horn (um DELTA entlang a nach aussen versetzt, damit sie die Handflaeche nicht streift),
              Steg zum Rahmen um den MCP-Servo (Welle auf n in p1, seitlich eingeschoben).
  Endglied  - Platte auf dem MCP-Horn, Bruecke ausserhalb des Servo-Rahmens, Kapsel bis zur Spitze (einseitig gelagert:
              Servowelle traegt, Last im Stand ca. 0.5 N).
Aufruf: python hand_c3.py [zahlen|bild|stand|step] [--schnell]
"""
import math
import sys

import numpy as np
from build123d import Box, Compound, Cylinder, Location, Plane, Pos, Rot, export_step

import hand_c as c
import hand_c2 as c2

C = c.CC
DELTA = 13.4                  # Nabe entlang a nach aussen (mm): frei an der Wange vorbei bis CMC 90
NABE = (7.0, 5.0)             # Radius, Dicke entlang a
HORN = 1.5
STEG = (7.0, 9.0)             # Querschnitt Steg Nabe -> Rahmen
END = {"start": 11.5, "b": 13.0, "h": 15.0, "platte_r": 8.0}
BOCK_ARM = (10.0, 6.0)        # Arm vom Bock zur Wand: ab e = 10, reicht bis a = -DELTA - 6


def _achsen(cmc=0.0, mcp=0.0):
    d = C["daumen"]
    p = np.array(d["p"], float)
    a = np.asarray(d["achse"], float)
    a /= np.linalg.norm(a)
    u0 = np.asarray(d["start"], float)
    u0 /= np.linalg.norm(u0)
    u = c._rot(a, math.radians(cmc)) @ u0
    u /= np.linalg.norm(u)
    n = np.cross(a, u)
    p1 = p + d["laengen"][0] * u
    u2 = c._rot(n, math.radians(mcp)) @ u
    return p, a, u, n, p1, u2


def _lage(o, x, z):
    return Location(Plane(origin=tuple(map(float, o)), x_dir=tuple(map(float, x)), z_dir=tuple(map(float, z))))


def _e():
    """Laengsrichtung des CMC-Servos: weg vom Schwenkbereich u(0..90) (senkrecht zu a)."""
    p, a, u0, *_ = _achsen(0.0)
    _, _, u90, *_ = _achsen(90.0)
    e = -(u0 + u90)
    e -= (e @ a) * a
    return e / np.linalg.norm(e)


def _box(x, y, z):
    return c2._box(x, y, z)


def _stab(p, q, b, h):
    v = np.asarray(q, float) - np.asarray(p, float)
    return Pos(*((np.asarray(p) + np.asarray(q)) / 2)) * c._ausrichten(v) * Box(float(np.linalg.norm(v)), b, h)


# ---------------- Teile ----------------
def bock():
    """Statisch (Hand-Koordinaten). Lokal: x = e, z = a, Ursprung Nabenmitte p + DELTA a."""
    s, w, sp = C["servo"], C["wand"], C["spiel"]
    p, a, *_ = _achsen()
    L = _lage(p + DELTA * a, _e(), a)
    z_welle = NABE[1] / 2 + HORN
    zk0, zk1 = z_welle + s["h_welle"] - s["h_koerper"], z_welle + s["h_welle"]
    x0, x1 = -s["welle_x"], s["l"] - s["welle_x"]
    k = _box((x0 - sp - w, x1 + sp + w), (-s["b"] / 2 - sp - w, s["b"] / 2 + sp + w), (zk0 - w, zk1))
    k -= _box((x0 - sp, x1 + sp), (-s["b"] / 2 - sp, s["b"] / 2 + sp), (zk0, zk1 + 1))                  # unten offen: Servo von aussen
    k -= Pos(0, 0, zk0 - w / 2) * Cylinder(3.5, w + 1)                                                     # Dom/Welle
    k += _box((BOCK_ARM[0], x1 + sp + w), (-s["b"] / 2 - sp - w, s["b"] / 2 + sp + w), (-DELTA - BOCK_ARM[1], zk0))
    k = (L * k) - c2.huelle()                                                                              # liegt an der Wand an
    for x, z in c2.BOCK_M2:                                                                                # M2 selbstschneidend
        k -= Pos(x, 46.0, z) * Rot(90, 0, 0) * Cylinder(0.85, 9.0)
    return k


def servo_cmc():
    s = C["servo"]
    p, a, *_ = _achsen()
    L = _lage(p + DELTA * a, _e(), a)
    z_welle = NABE[1] / 2 + HORN
    zk0, zk1 = z_welle + s["h_welle"] - s["h_koerper"], z_welle + s["h_welle"]
    k = _box((-s["welle_x"], s["l"] - s["welle_x"]), (-s["b"] / 2, s["b"] / 2), (zk0, zk1)) + Pos(0, 0, (z_welle + 0.3 + zk0) / 2) * Cylinder(3.0, zk0 - z_welle - 0.3)
    return L * k


def daumen(cmc, mcp):
    """Bewegte Teile bei (cmc, mcp) in Grad: Grundglied (Nabe+Steg+Rahmen), MCP-Servo, Endglied, Hoerner."""
    s, w, sp = C["servo"], C["wand"], C["spiel"]
    p, a, u, n, p1, u2 = _achsen(cmc, mcp)
    L0 = C["daumen"]["laengen"][0]
    T = {}
    # --- Grundglied lokal: x = u, z = n, y = n x u = -a; Ursprung p
    Lg = _lage(p, u, n)
    zt = 10.0                                                                                # Wellenende (Horn-Unterseite) ueber p1 entlang n
    zk0, zk1 = zt - s["h_welle"], zt - s["h_welle"] + s["h_koerper"]
    xs0, xs1 = L0 - (s["l"] - s["welle_x"]), L0 + s["welle_x"]
    rahmen = _box((xs0 - sp - w, xs1 + sp + w), (-s["b"] / 2 - sp - w, s["b"] / 2 + sp + w), (zk0 - sp - w, zk1 + sp + w))
    rahmen -= _box((xs0 - sp, xs1 + sp), (-s["b"] / 2 - sp, s["b"] / 2 + sp + 10), (zk0 - sp, zk1 + sp))   # seitlich offen (-a)
    rahmen -= Pos(L0, 0, zk1 + w / 2) * Cylinder(3.5, w + 2)
    nabe = Pos(0, -DELTA, 0) * Rot(90, 0, 0) * Cylinder(NABE[0], NABE[1])
    steg = _stab((0, -DELTA, 0), (xs0 - sp - w + 2.0, 0, (zk0 + zk1) / 2), *STEG)
    T["daumen_grund"] = Lg * (nabe + steg + rahmen)
    T["servo_daumen_mcp"] = Lg * (_box((xs0, xs1), (-s["b"] / 2, s["b"] / 2), (zk0, zk1)) + Pos(L0, 0, (zk1 + zt - 0.3) / 2) * Cylinder(3.0, zt - 0.3 - zk1))
    T["horn_cmc"] = _lage(p + DELTA * a, u, a) * Pos(0, 0, NABE[1] / 2 + HORN / 2) * Cylinder(5.0, HORN)
    # --- Endglied lokal: x = u2, z = n; Ursprung p1
    Le = _lage(p1, u2, n)
    platte = Pos(0, 0, zt + HORN + w / 2) * Cylinder(END["platte_r"], w)
    platte += _box((0.0, END["start"] + 4.5), (-END["b"] / 2 + 1, END["b"] / 2 - 1), (zt + HORN, zt + HORN + w))   # Platte -> Bruecke
    bruecke = _box((END["start"] - 1.0, END["start"] + 4.5), (-END["b"] / 2 + 1, END["b"] / 2 - 1), (-END["h"] / 2, zt + HORN + w))
    l_end = C["daumen"]["laengen"][1] - END["start"]
    koerper = Pos(END["start"] + l_end / 2, 0, 0) * c._glied(l_end, END["b"], END["h"], spitze=True)
    T["daumen_end"] = Le * (platte + bruecke + koerper)
    T["horn_daumen_mcp"] = Le * Pos(0, 0, zt + HORN / 2) * Cylinder(4.5, HORN)
    return T


# ---------------- Gewicht ----------------
def gewicht():
    rho = C["petg"]
    g = c2.gewicht()
    t = dict(g["teile"])
    alt = t.pop("daumen_glieder_phase0") + t.pop("daumen_sockel_schaetzung")
    D = daumen(0.0, 0.0)
    t["daumen_bock"] = round(bock().volume * rho * c2.FUELL["schale"], 1)
    t["daumen_grund"] = round(D["daumen_grund"].volume * rho * c2.FUELL["finger"], 1)
    t["daumen_end"] = round(D["daumen_end"].volume * rho * c2.FUELL["finger"], 1)
    neu = t["daumen_bock"] + t["daumen_grund"] + t["daumen_end"]
    d = neu - alt
    return {"druck_g": round(g["druck_g"] + d, 1), "kauf_g": g["kauf_g"], "am_arm_g": round(g["am_arm_g"] + d, 1),
            "abgedockt_g": round(g["abgedockt_g"] + d, 1), "daumen_alt_g": round(alt, 1), "daumen_neu_g": round(neu, 1), "teile": t}


def zahlen():
    c2.laden()
    print(gewicht())


# ---------------- Bild / STEP ----------------
def stil(n):
    if n.startswith("servo"):
        return dict(color="#2b4a7a", rough=0.5)
    if n.startswith("horn"):
        return dict(color="#c8ccd2", rough=0.25, metal=0.9)
    if n == "daumen_bock":
        return dict(color="#dfe2e6", rough=0.4)
    return dict(color="#17191d", rough=0.38, metal=0.1)


def szene(cmc=55.0, mcp=0.0, stand=False):
    c2.laden()
    T = c2.szene_teile(explosion=False)
    T = {k: x for k, x in T.items() if not k.startswith("magnet_a") and k != "kupplung_arm"}
    if stand:
        import hand_c1 as c1
        st = c.stand_pose(C)
        cmc, mcp = st["daumen"]
        for f in c.FINGER4:
            for k, x in c1.modul(f, st[f]["mcp"], st[f]["pip"]).items():
                if not k.startswith("servo"):
                    T[f"c1_{k}_{f}"] = c1.finger_lage(f) * x
    T["daumen_bock"] = bock()
    T["servo_cmc"] = servo_cmc()
    T.update(daumen(cmc, mcp))
    return T


def bild(schnell=False, stand=False):
    import hand_c1 as c1
    import hand_konzepte as hk
    import studio
    T = szene(stand=stand)
    boden = min(x.bounding_box().min.Z for x in T.values()) if stand else -70.0
    out = []
    for k, x in T.items():
        if k == "deckel" and not stand:
            continue                                                                         # offen, damit man hineinsieht
        mm = hk.netz(Pos(0, 0, -boden) * x, 0.1)
        if k.startswith("c1_"):
            st = c1.stil(k[3:].rsplit("_", 1)[0])
        elif k in ("daumen_bock", "daumen_grund", "daumen_end", "servo_cmc", "servo_daumen_mcp", "horn_cmc", "horn_daumen_mcp"):
            st = stil(k)
        else:
            st = c2.stil(k)
        out.append((studio.prepare(mm), st))
    fok = np.array((50.0, 20.0, 62.0))
    rich = np.array((0.55, 0.85, 0.35) if stand else (-0.35, 0.85, 0.55))
    if stand:
        fok = np.array((65.0, 5.0, 38.0))
    name = "c3_stand.png" if stand else "c3_daumen.png"
    studio.render(out, str(hk.OUT / name), tuple(fok + 300 * rich / np.linalg.norm(rich)), focal=tuple(fok), fov=36,
                  n=12 if schnell else 40, size=(1600, 1000))
    print("Bild:", hk.OUT / name)


def step(pfad="export/hand_c3.step"):
    T = szene()
    teile = []
    for k, x in T.items():
        x.label = k
        teile.append(x)
    export_step(Compound(children=teile, label="hand_c3"), pfad)
    print(pfad, len(teile), "Teile")


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "zahlen")
    {"zahlen": zahlen, "bild": lambda: bild("--schnell" in sys.argv), "stand": lambda: bild("--schnell" in sys.argv, True), "step": step}[wahl]()
