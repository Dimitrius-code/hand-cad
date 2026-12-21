"""Check Konzept C, Phase 1 (Finger-Modul). Unter 60 s, Exit 1 bei Fehler.

Prueft: beide Gestaenge-Stufen schliessen ueber den ganzen Bereich, monoton, Servo innerhalb +-85 Grad,
Momentverhaeltnis Gelenk/Servo >= 0.85, Uebertragungswinkel >= 15 Grad; Parallelogramm ohne Totpunkt (20..160 Grad);
keine Kollision der Teile (Glieder, Zwischenhebel, Stangen, Servos, Hoerner - auch Horn gegen Horn) in 12 Stellungen bis an
die Grenzen, fuer beide Bauformen (klein: Versatz 2.3; mittel: Versatz 1.15, gespiegelt); Hornlaenge im CAD konstant;
Phase-0-Check bleibt gruen (Gewicht, Stehen, Griff, Servo-Platz).
Aufruf: python hand_c1_check.py [gegenprobe]
gegenprobe = PIP-Grenze 120 Grad, MCP-Hebel 4 mm, Parallelogramm phi0 0 Grad; danach (Hebel wieder richtig) Hornarme
7 statt 3.5 mm breit, dann muss auch Horn gegen Horn anschlagen (muss FEHLER geben).
"""
import copy
import sys
import time

import numpy as np
from build123d import Box, Pos

import hand_a2_check as k
import hand_c as c
import hand_c0_check as c0
import hand_c1 as h


def pruefen(C, gegen=False):
    t0 = time.time()
    r, ok = {}, True

    def setze(n, v, gut):
        nonlocal ok
        r[n] = (v, "ok" if gut else "FEHLER")
        ok &= bool(gut)

    g = C["gestaenge"]
    for n in ("mcp", "pip"):
        for f in ("zeige", "mittel", "ring", "klein"):                  # je Finger mit echtem seitlichem Abstand (dy0)
            e = h.stufe_auswerten(h.stufe(f, n))
            gut = e["schliesst"] and e["monoton"] and max(abs(x) for x in e["servo"]) <= 85 and e["moment_ratio"][0] >= 0.85 \
                and e["uebertragung_min"] >= 15
            setze(f"gestaenge_{n}_{f}", e, gut)
    gr = C["grenzen"]
    pw = [h.parallel_winkel(m, p) for m in gr["mcp"] for p in gr["pip"]]
    setze("parallelogramm_grad", f"{min(pw)}..{max(pw)} (20..160)", min(pw) >= 20 and max(pw) <= 160)
    m0, m1 = gr["mcp"]
    p1 = gr["pip"][1]
    stell = [(m0, 0.0), (m0, p1), (30.0, 0.0), (30.0, 60.0), (60.0, 0.0), (60.0, 70.0), (90.0, 0.0), (90.0, 40.0),
             (m1, 0.0), (m1, gr["abs"][1] - m1), (0.0, p1), (25.0, p1)]
    stell = [(m, p) for m, p in stell if m + p <= gr["abs"][1] + 1e-6]
    if gegen:                                                            # Hebel wieder richtig, dafuer Hornarme zu breit
        g["mcp"]["r"] = 9.0
        h.HORN_B = 7.0
    gemeldet = True
    for f in ("klein", "mittel"):
        kol = h.kollisionen(f, stell, schnitt=k.schnitt)
        setze(f"kollision_{f}_{len(stell)}_stellungen", kol or "keine", not kol)
        if gegen:
            hh = [x for x in kol if x.endswith("horn_a/horn_b")]
            setze(f"gegenprobe_horn_horn_{f}", hh or "NICHT ERKANNT", not hh)
            gemeldet &= bool(hh)
    r["horn_pruefung_wirkt"] = (gemeldet, "info")
    stk = {f"{f}_{n}": len(x.solids()) for f in c.FINGER4 for n, x in h._starr(f).items()}
    if gegen:
        stk["klein_zwischenhebel"] = len((h._starr("klein")["zwischenhebel"] + Pos(50, 0, 0) * Box(1, 1, 1)).solids())
    setze("druckteile_ein_stueck", {n: v for n, v in stk.items() if v != 1} or f"{len(stk)} Teile", set(stk.values()) == {1})
    lang = []
    for f in c.FINGER4:
        for n in ("mcp", "pip"):
            st = h.stufe(f, n)
            for a in (st["bereich"][0], 40.0, st["bereich"][1]):
                lang.append(float(np.linalg.norm(h.horn(h.servo_winkel(a, st), st) - (st["xs"], st["dy0"], st["za"]))) - st["rh"])
    setze("hornlaenge_konstant", f"max. Abweichung {max(map(abs, lang)):.1e} mm", max(map(abs, lang)) < 1e-6)
    ok0, r0 = c0.pruefen(C)
    setze("phase0_gruen", {n: v[1] for n, v in r0.items() if v[1] != "info"} if not ok0 else "ja", ok0)
    r["zeit_s"] = (round(time.time() - t0, 1), "info")
    return ok, r


if __name__ == "__main__":
    gegen = "gegenprobe" in sys.argv
    if gegen:
        C = h.C
        C["grenzen"]["pip"] = (0.0, 120.0)
        C["gestaenge"]["mcp"]["r"] = 4.0
        C["gestaenge"]["parallel"]["phi0"] = 0.0
    ok, r = pruefen(h.C, gegen)
    for n, (v, s_) in r.items():
        print(f"{s_:6s} {n:24s} {v}")
    print("alles_ok:", ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if ok != gegen and r["horn_pruefung_wirkt"][0] else 1)
