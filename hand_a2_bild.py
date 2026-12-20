"""Bilder Konzept A Phase 2: Finger offen / Spitzgriff / Faust, Detail Gelenk, am Arm. Plus STEP.

Aufruf: python hand_a2_bild.py [posen|arm|step|alle] [--schnell]  ->  bilder/a2_*.png, export/hand_a_phase2.step
"""
import sys

import numpy as np

import hand_a as h
import hand_a2 as m
import hand_a_bild as b1
import hand_konzepte as hk

b1.FARBE.update({"glied_": dict(color="#f4f5f7", rough=0.45), "stift_": dict(color="#9aa3ad", rough=0.25, metal=0.9)})
# Posen: (Anteil Finger, Anteil Daumen) - Spitzgriff aus dem Check (Daumen 20 %, Zeige 60 %)
POSEN = {"offen": {f: 0.0 for f in m.FINGER},
         "spitzgriff": {"zeige": 0.6, "mittel": 0.75, "ring": 0.85, "klein": 0.9, "daumen": 0.2},
         "faust": {"zeige": 1.0, "mittel": 1.0, "ring": 1.0, "klein": 1.0, "daumen": 0.6}}


def teile_pose(pose):
    T = m.teile(m.C2, 0.0)
    T = {n: s for n, s in T.items() if not n.startswith(("glied_", "stift_"))}
    for f, a in pose.items():
        T.update(m.finger_teile(m.C2, f, m.winkel(m.C2, a, f)))
    return T


def posen(schnell):
    import studio
    n = 12 if schnell else 40
    for name, pose in POSEN.items():
        teile = b1.welt(teile_pose(pose))
        for x, _ in teile:                                          # Studio-Boden liegt bei z 0: Hand darueber stellen
            x.points = np.asarray(x.points) + (0, 0, 95)
        teile = [(studio.prepare(x), st) for x, st in teile]
        fok = (100.0, 5.0, 80.0)
        rich = np.array((0.62, 0.62, 0.48))                       # von vorne-Daumenseite, leicht von oben
        cam = tuple(np.array(fok) + 380 * rich / np.linalg.norm(rich))
        studio.render(teile, str(hk.OUT / f"a2_{name}.png"), cam, focal=fok, fov=28, n=n, size=(1400, 1000))
        print("Bild:", hk.OUT / f"a2_{name}.png")


def arm(schnell):
    import studio
    q = hk.POSE
    hk.FLANSCH = h.C["horn_achse"]
    tr = hk.pose_trafo(q, 0.0)
    teile = [(x, b1.ARM) for x in hk.arm_netze(q)]
    for x, st in b1.welt(teile_pose(POSEN["spitzgriff"])):
        x.points = tr(np.asarray(x.points))
        teile.append((x, st))
    teile = [(studio.prepare(x), st) for x, st in teile]
    mitte = tr(np.array([[80.0, 0.0, -10.0]]))[0]
    cam = tuple(mitte + 480 * np.array((0.55, 0.72, 0.30)) / np.linalg.norm((0.55, 0.72, 0.30)))
    studio.render(teile, str(hk.OUT / "a2_arm.png"), cam, focal=tuple(mitte), fov=26, n=12 if schnell else 40, size=(1500, 1000))
    print("Bild:", hk.OUT / "a2_arm.png")


def step():
    from build123d import Compound, Rot, export_step
    T = m.teile(m.C2, 0.0)
    teile = []
    for n, s in T.items():
        s = Rot(-90, 0, 0) * s                                     # SolidWorks: Y oben
        s.label = n
        teile.append(s)
    pfad = hk.OUT.parent / "export" / "hand_a_phase2.step"
    export_step(Compound(children=teile), str(pfad))
    print("STEP:", pfad)


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "alle")
    s = "--schnell" in sys.argv
    if wahl in ("posen", "alle"):
        posen(s)
    if wahl in ("arm", "alle"):
        arm(s)
    if wahl in ("step", "alle"):
        step()
