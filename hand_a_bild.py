"""Bilder Konzept A Phase 1: Explosion (Deckel abgehoben) und Handflaeche am Arm.

Aufruf: python hand_a_bild.py [explosion|arm|alle] [--schnell]  ->  bilder/a1_*.png
"""
import sys

import numpy as np

import hand_a as h
import hand_konzepte as hk

FARBE = {"schale_unten": dict(color="#e9ecef", rough=0.42), "deckel": dict(color="#dfe3e8", rough=0.42),
         "servo_": dict(color="#2d5fb0", rough=0.5), "rolle_": dict(color="#c9a24a", rough=0.35, metal=0.4),
         "elektronik": dict(color="#1f6b3a", rough=0.5)}
ARM = dict(color="#20242a", rough=0.38, metal=0.35)


def stil(n):
    return next(v for k, v in FARBE.items() if n.startswith(k))


def welt(T, auseinander=0.0):
    """Hand-Teile -> Liste (Netz in Hand-Koordinaten, Stil); Deckel und Kaufteile fuer die Explosion versetzt."""
    out = []
    for n, s in T.items():
        m = hk.netz(s, 0.15)
        if auseinander:
            dz = {"deckel": 2.6, "elektronik": 1.4}.get(n, 1.0 if n.startswith("servo_") else 0.0)
            m.points = np.asarray(m.points) + (0, 0, dz * auseinander)
        out.append((m, stil(n)))
    return out


def bild(art, schnell):
    import studio
    T = h.teile()
    n = 12 if schnell else 40
    if art == "explosion":
        teile = welt(T, 22.0)
        for m, _ in teile:                                            # Hand stehend auf den Boden, Handflaeche unten
            m.points = np.asarray(m.points) + (0, 0, 25)
        teile = [(studio.prepare(m), st) for m, st in teile]
        fok = (45.0, 0.0, 45.0)
        cam = tuple(np.array(fok) + 330 * np.array((-0.55, -0.62, 0.56)) / np.linalg.norm((-0.55, -0.62, 0.56)))
        studio.render(teile, str(hk.OUT / "a1_explosion.png"), cam, focal=fok, fov=30, n=n, size=(1500, 1000))
    else:
        q = hk.POSE
        hk.FLANSCH = h.C["horn_achse"]
        tr = hk.pose_trafo(q, 0.0)
        teile = [(m, ARM) for m in hk.arm_netze(q)]
        for m, st in welt(T):
            m.points = tr(np.asarray(m.points))
            teile.append((m, st))
        teile = [(studio.prepare(m), st) for m, st in teile]
        mitte = tr(np.array([[45.0, 0.0, 0.0]]))[0]
        cam = tuple(mitte + 420 * np.array((0.55, 0.72, 0.42)) / np.linalg.norm((0.55, 0.72, 0.42)))
        studio.render(teile, str(hk.OUT / "a1_arm.png"), cam, focal=tuple(mitte), fov=24, n=n, size=(1500, 1000))
    print("Bild:", hk.OUT / f"a1_{art}.png")


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "alle")
    for a in (("explosion", "arm") if wahl == "alle" else (wahl,)):
        bild(a, "--schnell" in sys.argv)
