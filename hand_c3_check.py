"""Check Konzept C, Phase 3 (Daumen-Modul). Unter 60 s (Handflaeche aus export/cache_c2), Exit 1 bei Fehler.

Prueft: Gewicht mit echtem Daumen <= Grenze; Daumen (Grundglied, Endglied, MCP-Servo, Hoerner) frei gegen Unterschale,
Deckel, Bock und CMC-Servo im ganzen Bereich CMC 0..90 x MCP -45..80; Endglied frei gegen Grundglied/MCP-Servo; Bock frei und
an der Wand anliegend, CMC-Servo frei; im Stand beruehrt nur die Daumenspitze den Boden (Bock, Grundglied, Handflaeche >= 2 mm
darueber); Daumen-Grundglied >= 0.5 mm Luft zur Hand, Daumen frei gegen Zeige/Mittel/Ring (offen, Stand); Phase-0-Check bleibt gruen.
Aufruf: python hand_c3_check.py [gegenprobe]
gegenprobe = Grenze 150 g, Nabe ohne Versatz (DELTA 0), Finger 20 mm naeher, Schrauben 6 mm tiefer, MCP bis 120 Grad, Daumen 15 mm kuerzer im Stand (muss FEHLER geben).
"""
import copy
import sys
import time

import numpy as np
from build123d import Box, Cylinder, Pos, Rot

import hand_c as c
import hand_c0_check as c0
import hand_c1 as c1
import hand_c2 as c2
import hand_c3 as c3
from hand_a2_check import Ergebnis, schnitt

BEWEGT = ("daumen_grund", "daumen_end", "servo_daumen_mcp", "horn_daumen_mcp")


def pruefen(gegen=False):
    t0 = time.time()
    e = Ergebnis()
    c2.laden()
    C = copy.deepcopy(c.CC)
    mcp_max = 80.0
    if gegen:
        C["max_g"] = 150.0
        c3.DELTA = 0.0
        mcp_max = 120.0
    T = c2.teile()
    g = c3.gewicht()
    e.setze("gewicht_am_arm_g", f"{g['am_arm_g']} (Druck {g['druck_g']}, Kauf {g['kauf_g']}, abgedockt {g['abgedockt_g']}; "
            f"Daumen {g['daumen_alt_g']} -> {g['daumen_neu_g']} g; Grenze {C['max_g']})", g["am_arm_g"] <= C["max_g"])
    e.info("druckteile_g", g["teile"])

    B, S = c3.bock(), c3.servo_cmc()
    D0 = c3.daumen(0.0, 0.0)
    stk = {"daumen_bock": B, "daumen_grund": D0["daumen_grund"], "daumen_end": D0["daumen_end"], **T}
    if gegen:
        stk["daumen_end"] = stk["daumen_end"] + Pos(200, 0, 0) * Box(1, 1, 1)
    stk = {k: len(x.solids()) for k, x in stk.items()}
    e.setze("druckteile_ein_stueck", {k: n for k, n in stk.items() if n != 1} or f"{len(stk)} Teile", set(stk.values()) == {1})
    fest = {"unterschale": T["unterschale"], "deckel": T["deckel"], "daumen_bock": B, "servo_cmc": S}
    v = {f"bock/{k}": round(schnitt(B, T[k]), 2) for k in ("unterschale", "deckel")}
    v.update({f"servo_cmc/{k}": round(schnitt(S, x), 2) for k, x in fest.items() if k != "servo_cmc"})
    bad = {k: x for k, x in v.items() if x > 0.05}
    abst = round(B.distance_to(T["unterschale"]), 2)
    e.setze("bock_frei_anliegend", bad or f"0 mm3, Abstand zur Wand {abst} mm (<= 0.2)", not bad and abst <= 0.2)

    # --- Schrauben: 2 x M2x8 von innen, Kopf O4 innen frei, >= 75 % Material um das Gewinde (O4.1, 5 mm tief)
    v = {}
    for x, z in c2.BOCK_M2:
        if gegen:
            z -= 6.0                                                                                # neben dem Bock
        zyl = lambda r, y0, y1: Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(r, y1 - y0)
        ring = zyl(2.05, 43.5, 48.5) - zyl(0.85, 43.0, 49.0)
        v[f"{x:.0f}/{z:.0f}"] = (round(schnitt(ring, B) / ring.volume, 2), round(schnitt(zyl(1.0, 38.0, 48.0), T["unterschale"]), 2),
                                 round(schnitt(zyl(2.0, 36.0, 39.2), T["unterschale"]), 2))
    e.setze("bock_schrauben", f"(Material, Schaft in Wand mm3, Kopf in Wand mm3) {v}", all(a >= 0.75 and b_ <= 0.05 and k_ <= 0.05 for a, b_, k_ in v.values()))

    fenster = Pos(C["daumen"]["p"][0], C["daumen"]["p"][1] + 10.0, C["daumen"]["p"][2]) * Box(130.0, 110.0, 130.0)   # Kugel um die Wurzel: weiter
    nah = {k: (x & fenster if k in ("unterschale", "deckel") else x) for k, x in fest.items()}                          # reicht der Daumen nicht
    bad, n = {}, 0
    luft = {}
    for cmc in (0.0, 30.0, 60.0, 90.0):
        for mcp in (C["grenzen"]["daumen_mcp"][0], 0.0, mcp_max / 2, mcp_max):
            D = c3.daumen(cmc, mcp)
            for a in BEWEGT:
                for k, x in nah.items():
                    n += 1
                    vol = schnitt(D[a], x)
                    if vol > 0.05:
                        bad[f"{int(cmc)}/{int(mcp)} {a}/{k}"] = round(vol, 2)
            if mcp == 0.0:
                luft[int(cmc)] = round(D["daumen_grund"].distance_to(nah["unterschale"]), 2)
            if cmc == 0.0:
                for a, b in (("daumen_end", "daumen_grund"), ("daumen_end", "servo_daumen_mcp"), ("horn_daumen_mcp", "daumen_grund")):
                    n += 1
                    vol = schnitt(D[a], D[b])
                    if vol > 0.05:
                        bad[f"{int(cmc)}/{int(mcp)} {a}/{b}"] = round(vol, 2)
    e.setze("daumen_frei", bad or f"{n} Paare (CMC 0..90 x MCP {int(C['grenzen']['daumen_mcp'][0])}..{int(mcp_max)}), 0 mm3", not bad)

    e.setze("daumen_luft_zur_hand", f"Grundglied-Unterschale je CMC {luft} mm (>= 0.5)", min(luft.values()) >= 0.5)

    # --- Daumen gegen Zeige-/Mittel-/Ringfinger: offene Hand und Stand
    st, bad = c.stand_pose(C), {}
    for name, da in (("offen", (0.0, 0.0)), ("stand", st["daumen"])):
        D = {**c3.daumen(*da), "daumen_bock": B, "servo_cmc": S}
        for f in ("zeige", "mittel", "ring"):
            q = (0.0, 0.0) if name == "offen" else (st[f]["mcp"], st[f]["pip"])
            lage = Pos(0, 20.0 if gegen else 0.0, 0) * c1.finger_lage(f)                                 # Gegenprobe: 20 mm zum Daumen
            Z = {k: lage * x for k, x in c1.modul(f, *q).items() if k in ("grundglied", "mittelglied")}
            bad.update({f"{name} {a}/{f}_{k}": round(v_, 2) for a, y in D.items() for k, x in Z.items() if (v_ := schnitt(y, x)) > 0.05})
    e.setze("daumen_finger_frei", bad or "offen + Stand, 0 mm3", not bad)

    # --- Stand: nur Spitzen am Boden
    st = c.stand_pose(C)
    F = c.fuesse(C, st)
    boden = min(P[-1][2] for P in F.values())
    if gegen:
        boden = boden + 15.0                                                                  # als waere der Daumen 15 mm kuerzer
    D = c3.daumen(*st["daumen"])
    tief = {k: round(x.bounding_box().min.Z - boden, 1) for k, x in {**D, "daumen_bock": B, "servo_cmc": S, "unterschale": T["unterschale"]}.items()
            if k not in ("daumen_end",)}
    spitze = round(D["daumen_end"].bounding_box().min.Z - boden, 1)
    e.setze("stand_nur_spitzen", f"Daumenspitze {spitze} mm ueber Boden (|.| <= 1.5), Rest min {min(tief.values())} ({min(tief, key=tief.get)}, >= 2)",
            abs(spitze) <= 1.5 and min(tief.values()) >= 2.0)

    ok0, r0 = c0.pruefen(C if not gegen else c.CC)
    e.setze("phase0_check", "gruen" if ok0 else {k: v for k, (v, s_) in r0.items() if s_ == "FEHLER"}, ok0)
    e.info("zeit_s", round(time.time() - t0, 1))
    return e


if __name__ == "__main__":
    gegen = "gegenprobe" in sys.argv
    e = pruefen(gegen)
    for k, (v, s_) in e.r.items():
        print(f"{s_:6s} {k:24s} {v}")
    print("alles_ok:", e.ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if e.ok != gegen else 1)
