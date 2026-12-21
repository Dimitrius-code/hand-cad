"""Check Konzept C, Phase 0 (Machbarkeit). Unter 60 s, Exit 1 bei Fehler.

Prueft: Gewicht am Arm <= Grenze, Stehen (Schwerpunkt im Stuetzpolygon auch mit einem Bein in der Luft, Rand >= 3 mm;
Gelenkmoment-Reserve >= 1.5 gegen 50 % Datenblatt-Moment), Spitzgriff Daumen-Zeige/Mittel <= 2 mm, 8 Finger-Servos stehen in der
Handflaeche (Hoehe, Raster, Wand), Daumen nie durch die Handflaeche.
Aufruf: python hand_c0_check.py [gegenprobe]
gegenprobe = Grenze 150 g, Servo 0.2 kg cm, Daumenachse um 90 Grad verdreht, Handflaeche 10 mm duenner (muss FEHLER geben).
"""
import copy
import math
import sys
import time

import numpy as np

import hand_c as c


def pruefen(C):
    t0 = time.time()
    r, ok = {}, True

    def setze(k, v, gut):
        nonlocal ok
        r[k] = (v, "ok" if gut else "FEHLER")
        ok &= bool(gut)

    g = c.gewicht(C)
    setze("gewicht_am_arm_g", f"{g['am_arm_g']} (Druck {g['druck_g']}, Kauf {g['kauf_g']}, abgedockt {g['abgedockt_g']}; Grenze {C['max_g']})",
          g["am_arm_g"] <= C["max_g"])
    s = c.stand(C)
    rand = min(s["rand_mm_je_bein_weg"].values())
    setze("stehen_5_beine", f"am Boden {s['am_boden']}, Bodenfreiheit {s['bodenfreiheit_mm']} mm", len(s["am_boden"]) == 5)
    setze("stehen_rand_mm", f"{rand} (je Bein weg {s['rand_mm_je_bein_weg']}, >= 3)", rand >= 3.0)
    setze("stehen_moment_reserve", f"{s['reserve']} (max {s['moment_max_Nmm']} Nmm, Servo dauer {s['servo_dauer_Nmm']} Nmm, >= 1.5)", s["reserve"] >= 1.5)
    gr = c.griff(C)
    setze("spitzgriff_mm", f"{gr['abstand_mm']} bei {gr['bei']}, Kuppenkraft {gr['kuppenkraft_N']} N", gr["abstand_mm"] <= 2.0)
    sp = c.servo_platz(C)
    setze("servos_in_handflaeche", sp, sp["luft_oben_mm"] >= 0 and sp["luft_unten_mm"] >= 0 and sp["paar_breite_mm"] <= sp["raster_mm"] - 0.5
          and sp["rand_aussen_mm"] >= -1.5)                       # aussen darf das Paar 1.5 mm nach innen ruecken (Stange schraeg)
    x0, x1, yb, z0, z1 = C["palm"]
    pts = np.array([c.daumen_punkte(C, a, m) for a in np.linspace(*C["grenzen"]["cmc"], 10) for m in np.linspace(*C["grenzen"]["daumen_mcp"], 9)]).reshape(-1, 3)
    innen = int(((pts[:, 0] > x0) & (pts[:, 0] < x1) & (np.abs(pts[:, 1]) < yb - 2) & (pts[:, 2] > z0 - 6)).sum())
    setze("daumen_frei", f"{innen} Punkte in der Handflaeche", innen == 0)
    r["zeit_s"] = (round(time.time() - t0, 1), "info")
    return ok, r


if __name__ == "__main__":
    gegen = "gegenprobe" in sys.argv
    C = copy.deepcopy(c.CC)
    if gegen:
        C["max_g"] = 150.0
        C["servo"]["kgcm"] = 0.2
        a = np.asarray(C["daumen"]["achse"])
        C["daumen"]["achse"] = tuple(c._rot((0, 0, 1), math.radians(90)) @ a)
        x0, x1, yb, z0, z1 = C["palm"]
        C["palm"] = (x0, x1, yb, z0 + 10, z1)
    ok, r = pruefen(C)
    for k, (v, s_) in r.items():
        print(f"{s_:6s} {k:24s} {v}")
    print("alles_ok:", ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if ok != gegen else 1)
