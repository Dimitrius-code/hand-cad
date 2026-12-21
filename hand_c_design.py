"""Design-Renderings Konzept C (abdockbare Laufhand) aus dem CAD von hand_c.py. Nur Bilder, keine Rechnung.

Szenen:
  arm      - am RoArm-M3-Pro, greift
  andocken - Arm setzt die Hand am Boden ab (Armstellung so gesucht, dass der Flansch waagrecht auf Standhoehe steht)
  laufen   - Hand allein, Zeigefinger als Bein gehoben, flache Kamera
  nah      - Nahaufnahme Handruecken mit Leuchtstreifen und Kupplung
Aufruf: python hand_c_design.py [alle|arm|andocken|laufen|nah] [--schnell]   -> bilder/design_*.png
"""
import sys

import numpy as np

import hand_a as h
import hand_a_bild as b1
import hand_c as c
import hand_c1 as c1
import hand_konzepte as hk
import studio

C = c.CC
DOCK_Q = (0, 65, 75, -50)                 # Armstellung: Flansch waagrecht, 71.5 mm ueber Boden (Suche)
ABSTAND = 28.0                            # Hand ist so weit vom Arm weggelaufen (mm)
GROESSE = (1600, 1000)


def teile(pose):
    """Design-Teile mit dem echten Phase-1-Fingermodul (Glieder, Hebel, Stangen) statt der Kapsel-Finger.
    Servos und Hoerner liegen verdeckt in der Handflaeche und werden weggelassen. Daumen bleibt Phase 0."""
    T = {k: x for k, x in c.teile(C, pose).items()
         if not (k.startswith(("glied_", "akzent_")) and any(f in k for f in c.FINGER4))}
    for f in c.FINGER4:
        q = pose.get(f, {"mcp": 0.0, "pip": 0.0})
        lage = c1.finger_lage(f)
        for k, x in c1.modul(f, q["mcp"], q["pip"]).items():
            if not k.startswith(("servo", "horn")):
                T[f"c1_{k}_{f}"] = lage * x
    return T


def _stil(k):
    return c1.stil(k[3:].rsplit("_", 1)[0]) if k.startswith("c1_") else c.stil(k)


def _netze(T, tr, weg=()):
    out = []
    for k, x in T.items():
        if k in weg:
            continue
        mm = hk.netz(x, 0.08)
        mm.points = tr(np.asarray(mm.points))
        out.append((studio.prepare(mm), _stil(k)))
    return out


def _arm(q):
    hk.FLANSCH = h.C["horn_achse"]
    return [(studio.prepare(x), b1.ARM) for x in hk.arm_netze(q)]


def _heben():
    F = c.fuesse(C)
    boden = min(P[-1][2] for P in F.values())
    return lambda v: v - (0, 0, boden - 4.0)


def lauf_pose():
    """Standpose, Zeigefinger gehoben und nach vorne (Schritt)."""
    p = c.stand_pose(C)
    p["zeige"] = {"mcp": 55.0, "pip": 55.0}
    return p


def _kamera(fok, rich, dist):
    rich = np.asarray(rich, float)
    return tuple(np.asarray(fok) + dist * rich / np.linalg.norm(rich)), tuple(fok)


def _render(name, szene, fok, rich, dist, fov, n):
    cam, fok = _kamera(fok, rich, dist)
    studio.render(szene, str(hk.OUT / f"design_{name}.png"), cam, focal=fok, fov=fov, n=n, size=GROESSE)
    print("Bild:", hk.OUT / f"design_{name}.png")


def arm(n):
    hk.FLANSCH = h.C["horn_achse"]
    tr = hk.pose_trafo(hk.POSE, 0.0)
    szene = _arm(hk.POSE) + _netze(teile(c.POSEN["greifen"]), tr)
    mitte = tr(np.array([[55.0, 0.0, -5.0]]))[0]
    _render("arm", szene, mitte, (0.45, 0.80, 0.22), 420, 28, n)


def andocken(n):
    hk.FLANSCH = h.C["horn_achse"]
    tr = hk.pose_trafo(DOCK_Q, 0.0)
    T = teile(c.stand_pose(C))
    ex = tr(np.array([[1.0, 0, 0]]))[0] - tr(np.array([[0.0, 0, 0]]))[0]
    weg = lambda v: tr(v) + ABSTAND * ex
    szene = _arm(DOCK_Q) + _netze({k: T[k] for k in C["arm_seite"] if k in T}, tr) + _netze(T, weg, weg=C["arm_seite"])
    hand = tr(np.array([[60.0, 0.0, 0.0]]))[0] + ABSTAND * ex
    fok = (hand[0] - 90.0, hand[1], 95.0)
    _render("andocken", szene, fok, (0.55, 0.85, 0.32), 620, 30, n)


def laufen(n):
    szene = _netze(teile(lauf_pose()), _heben(), weg=C["arm_seite"])
    _render("laufen", szene, (50.0, 5.0, 45.0), (0.75, 0.70, 0.30), 360, 28, n)


def nah(n):
    szene = _netze(teile(c.stand_pose(C)), _heben())
    _render("nah", szene, (30.0, 0.0, 72.0), (-0.60, 0.55, 0.55), 330, 21, n)


SZENEN = {"arm": arm, "andocken": andocken, "laufen": laufen, "nah": nah}

if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "alle")
    n = 12 if "--schnell" in sys.argv else 48
    for k in (SZENEN if wahl == "alle" else [wahl]):
        SZENEN[k](n)
