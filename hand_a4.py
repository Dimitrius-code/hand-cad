"""Konzept A, Optik "organisch, schwarz + Akzent" (Konzeptstufe). Mechanik wie Phase 3, nur Form und Akzentteile.

Aenderungen gegenueber C2 (alles ueber Schalter, C2 bleibt unveraendert):
  rund 5.0         Glieder und Lagerboecke mit ovalem Profil, Endglied mit runder Kuppe in der Draufsicht
  Endglieder       in Akzentfarbe gedruckt (farbige Fingerspitzen, keine Extrateile)
  palm_r 9         weichere Schale
  hals_kegel       Hals weitet sich zur Handflaeche (Handgelenk)
  Kuppel           gewoelbter Handruecken, 4 mm hoch, mit Akzentstreifen (eingelegt, 1 mm)
  ring             Akzentring am Handgelenk
  deckel_von_unten Deckelschrauben nicht mehr oben sichtbar (Umsetzung von unten: Phase-4-Integration)

Aufruf: python hand_a4.py [bild|zahlen] [--schnell]  ->  bilder/a4_*.png
"""
import copy
import sys

import numpy as np
from build123d import Box, Pos, Sphere, scale

import hand_a as h
import hand_a2 as m

C4 = copy.deepcopy(m.C2)
C4.update({"rund": 5.0, "palm_r": 9.0, "hals_kegel": (7.0, 18.0), "deckel_von_unten": True,
           "kuppel_h": 6.0, "knoten_unten": True, "streifen_b": 5.0, "ring": (1.0, 6.5, 35.0)})
SCHWARZ = dict(color="#1a1c20", rough=0.55)
AKZENT = dict(color="#ff5a1f", rough=0.45)


def kuppel(C):
    """Gewoelbter Handruecken auf dem Deckel: Kappe eines Ellipsoids, endet innerhalb der flachen Deckelflaeche."""
    x0, x1, y0, y1, z0, z1 = h.palm_grenzen(C)
    r = C["palm_r"]
    ax, by = (x1 - x0) / 2 - r - 1, (y1 - y0) / 2 - r - 1
    cz = 12.0
    dz = cz - C["kuppel_h"]
    f = (1 - (dz / cz) ** 2) ** 0.5
    ell = Pos((x0 + x1) / 2, 0, z1 + C["kuppel_h"] - cz) * scale(Sphere(1.0), (ax / f, by / f, cz))
    return ell & h.box(x0, x1, y0, y1, z1 - 0.5, z1 + 20)            # 0.5 mm in den Deckel hinein: sicher verbunden


def akzent_streifen(C, k):
    _, _, _, _, _, z1 = h.palm_grenzen(C)
    haut = k - Pos(0, 0, -1.0) * k
    return haut & h.box(-50, 200, -C["streifen_b"] / 2, C["streifen_b"] / 2, z1 + 0.6, 100)   # laeuft zum Rand hin aus


def ring(C):
    xa, xe, d = C["ring"]
    return h.cyl_x(xa, xe, 0, 0, d) - h.cyl_x(xa - 1, xe + 1, 0, 0, C["hals_d"] + 0.4)


def teile(C=C4, pose=None):
    T = m.teile(C, 0.0)
    if pose:
        T = {n: s for n, s in T.items() if not n.startswith(("glied_", "stift_", "pad_"))}
        for f, a in pose.items():
            T.update(m.finger_teile(C, f, m.winkel(C, a, f)))
    k = kuppel(C)
    st = akzent_streifen(C, k)
    T["deckel"] = T["deckel"] + k - st
    T["akzent_streifen"] = st
    T["akzent_ring"] = ring(C)
    return T


def stil(n):
    if n.startswith(("pad_", "akzent_")) or (n.startswith("glied_") and n.endswith("_2")):
        return AKZENT
    if n.startswith("stift_"):
        return dict(color="#9aa3ad", rough=0.25, metal=0.9)
    if n.startswith(("servo_", "rolle_", "elektronik")):
        return dict(color="#2d5fb0", rough=0.5)
    return SCHWARZ


def netze(T, dz=0.0):
    import hand_konzepte as hk
    out = []
    for n, s in T.items():
        x = hk.netz(s, 0.12)
        x.points = np.asarray(x.points) + (0, 0, dz)
        out.append((x, stil(n)))
    return out


POSEN = {"offen": {f: 0.0 for f in m.FINGER},
         "spitzgriff": {"zeige": 0.6, "mittel": 0.75, "ring": 0.85, "klein": 0.9, "daumen": 0.2}}


def bild(schnell):
    import hand_a_bild as b1
    import hand_konzepte as hk                                     # setzt den Pfad zu nova-cad/nova (studio)
    import studio
    n = 12 if schnell else 40
    ansichten = {
        "a4_ruecken": ("offen", (100.0, 5.0, 80.0), (-0.35, 0.55, 0.75), 330, 30),
        "a4_seite": ("spitzgriff", (100.0, 5.0, 75.0), (0.62, 0.70, 0.30), 360, 30),
        "a4_vorne": ("spitzgriff", (100.0, 5.0, 75.0), (0.95, -0.15, 0.35), 360, 30),
    }
    for name, (pose, fok, rich, abst, fov) in ansichten.items():
        szene = [(studio.prepare(x), st) for x, st in netze(teile(C4, POSEN[pose]), 95.0)]
        rich = np.array(rich)
        cam = tuple(np.array(fok) + abst * rich / np.linalg.norm(rich))
        studio.render(szene, str(hk.OUT / f"{name}.png"), cam, focal=fok, fov=fov, n=n, size=(1400, 1000))
        print("Bild:", hk.OUT / f"{name}.png")
    # am Arm
    q = hk.POSE
    hk.FLANSCH = h.C["horn_achse"]
    tr = hk.pose_trafo(q, 0.0)
    szene = [(x, b1.ARM) for x in hk.arm_netze(q)]
    for x, st in netze(teile_arm()):
        x.points = tr(np.asarray(x.points))
        szene.append((x, st))
    szene = [(studio.prepare(x), st) for x, st in szene]
    mitte = tr(np.array([[80.0, 0.0, -10.0]]))[0]
    cam = tuple(mitte + 480 * np.array((0.55, 0.72, 0.30)) / np.linalg.norm((0.55, 0.72, 0.30)))
    studio.render(szene, str(hk.OUT / "a4_arm.png"), cam, focal=tuple(mitte), fov=26, n=n, size=(1500, 1000))
    print("Bild:", hk.OUT / "a4_arm.png")


def teile_arm():
    return teile(C4, POSEN["spitzgriff"])


def zahlen():
    T = teile(C4)
    T2 = m.teile(m.C2, 0.0)
    g4, g2 = m.gewicht({k: v for k, v in T.items() if not k.startswith(("akzent_", "pad_"))}, C4), m.gewicht(T2, m.C2)
    akz = sum(v.volume for k, v in T.items() if k.startswith(("akzent_", "pad_"))) * 1.2e-3
    print("gueltig:", all(s.is_valid for s in T.values()), " ein Koerper:",
          [k for k, s in T.items() if len(s.solids()) != 1] or "alle")
    print(f"Gewicht vorher {sum(g2.values()):.0f} g, nachher {sum(g4.values()) + akz:.0f} g (Akzentteile {akz:.1f} g)")


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "bild")
    if wahl == "zahlen":
        zahlen()
    else:
        bild("--schnell" in sys.argv)
