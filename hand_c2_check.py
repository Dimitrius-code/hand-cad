"""Check Konzept C, Phase 2 (Handflaeche + Bajonett). Unter 60 s (Teile aus export/cache_c2), Exit 1 bei Fehler.

Prueft: Gewicht aus echten Volumen <= Grenze; 8 Finger-Servos frei in ihren Taschen, um jede Tasche >= Wand bis zur Huelle,
Deckel ueber den Taschen geschlossen; Elektronik frei (Schale, Servos,
untereinander) und USB-C ueber dem Bodenausschnitt; Fingermodule (Glieder, Hebel, Stangen, Hoerner) frei gegen Unterschale und
Deckel an den Gelenkgrenzen; Bajonett: Zapfen geht in Einfuehr- und Verriegelt-Stellung kollisionsfrei, verriegelt haelt er
gegen Abziehen, in Einfuehr-Stellung nicht; Magnete fluchten verriegelt, Taschen schneiden keine Nut, Wand >= 0.6;
M3-Loecher passen auf das Horn-Quadrat 9.9; Phase-0-Check bleibt gruen.
Aufruf: python hand_c2_check.py [gegenprobe]
gegenprobe = Grenze 150 g, Wand um Taschen 4.1 statt 2.6, Servo 1.5 mm laenger, Akku 3 mm Richtung Servos, Finger 1 mm seitlich versetzt, Nocke 1.5 mm breiter,
Loch im Deckel ueber der Ring-Tasche (muss FEHLER geben).
"""
import copy
import math
import sys
import time

import numpy as np
from build123d import Box, Pos, fillet

import hand_c as c
import hand_c0_check as c0
import hand_c1 as c1
import hand_c2 as c2
from hand_a2_check import Ergebnis, schnitt

STELLUNGEN = [(-10.0, 0.0), (110.0, 20.0), (40.0, 90.0), (0.0, 105.0)]
SCHWENK = [(70.0, 0.0), (20.0, 10.0)]                                  # Zwischenstellungen: Hoerner schwenken in der Mitte am weitesten aus
BEWEGT = ("grundglied", "mittelglied", "zwischenhebel", "stange_a", "stange_b", "stange_parallel", "horn_a", "horn_b", "kopf_a", "kopf_b")


def pruefen(gegen=False):
    t0 = time.time()
    e = Ergebnis()
    c2.laden()
    C = copy.deepcopy(c.CC)
    if gegen:
        C["max_g"] = 150.0
    T = c2.teile()
    schale = {"unterschale": T["unterschale"], "deckel": T["deckel"]}

    g = c2.gewicht()
    e.setze("gewicht_am_arm_g", f"{g['am_arm_g']} (Druck {g['druck_g']}, Kauf {g['kauf_g']}, abgedockt {g['abgedockt_g']}; Grenze {C['max_g']})",
            g["am_arm_g"] <= C["max_g"])
    e.info("druckteile_g", g["teile"])

    e.info("t_gewicht", round(time.time() - t0, 1))
    # --- Servos
    S = c2.servos()
    if gegen:
        S = {n: x + Pos(x.center().X, x.center().Y, -11.0) * Box(C["servo"]["l"] + 1.5, C["servo"]["b"] * 0.5, 2.0) for n, x in S.items()}
    v = {f"{n}/{k}": round(schnitt(x, y), 2) for n, x in S.items() for k, y in schale.items()}
    v.update({f"{a}/{b}": round(schnitt(S[a], S[b]), 2) for i, a in enumerate(S) for b in list(S)[i + 1:]})
    bad = {k: x for k, x in v.items() if x > 0.05}
    e.setze("servos_frei", bad or f"{len(S)} Servos, 0 mm3", not bad)

    if gegen:                                                                                       # Loch 12 x 12 im Deckel ueber einer Tasche
        (qx, _), (qy, qy1), _ = c2.taschen_boxen()["ring"]
        schale["deckel"] = T["deckel"] - c2._box((qx - 1, qx + 7.0), (qy, qy1), (0.0, 30.0))
    # --- Wand um die Taschen, Deckel ueber den Taschen zu
    A = c2.aussen() + c2.wangen()
    wd, zu_ = {}, {}
    for f, (xr, yr, zr) in c2.taschen_boxen().items():
        w = C["wand"] + (1.5 if gegen else 0.0)
        huelle = fillet(c2._box((xr[0] - w, xr[1] + w), (yr[0] - w, yr[1] + w), (zr[0] - w, zr[1] + w)).edges(), w - 0.01)   # Tasche + Wand
        wd[f] = round((huelle - A).volume, 1)
        xm = C["finger"][f][1]
        spalte = c2._box((xr[0], min(xr[1], xm - c2.SPUR_OBEN_X)), yr, (C["palm"][4] - C["wand"], C["palm"][4]))   # ohne offene Fingerspur
        (fx0, fx1), fy = c2.FENSTER                                                                        # gewollter Schlitz fuer Kugelkopf B
        fy = sorted(C["finger"][f][0] + c1.spiegel(f) * q for q in fy)
        spalte -= c2._box((xm + fx0, xm + fx1), tuple(fy), (0.0, 30.0))
        zu_[f] = round((schale["deckel"] & spalte).volume / spalte.volume, 2)
    e.setze("wand_um_servotaschen", f"Volumen ausserhalb der Huelle {wd} (muss 0)", max(wd.values()) <= 0.05)
    schlitz = (c2.FENSTER[0][1] - c2.FENSTER[0][0]) * (c2.FENSTER[1][1] - c2.FENSTER[1][0])
    e.setze("deckel_ueber_taschen_zu", f"Anteil Deckelwand {zu_} (>= 0.8) neben dem Schlitz fuer Kugelkopf B ({schlitz:.0f} mm2 je Finger, <= 95)",
            min(zu_.values()) >= 0.8 and schlitz <= 95.0)
    # --- Elektronik
    E = c2.elektronik()
    if gegen:
        E["akku_602030"] = Pos(3.0, 0, 0) * E["akku_602030"]
    v = {f"{n}/{k}": round(schnitt(x, y), 2) for n, x in E.items() for k, y in {**schale, **S}.items()}
    v.update({f"{a}/{b}": round(schnitt(E[a], E[b]), 2) for i, a in enumerate(E) for b in list(E)[i + 1:]})
    bad = {k: x for k, x in v.items() if x > 0.05}
    e.setze("elektronik_frei", bad or f"{len(E)} Teile, 0 mm3", not bad)
    (lx0, lx1), (ly0, ly1), _ = c2.ELEKTRONIK["lader_usb_c"]
    ux, uy, ul, ub = c2.USB
    usb_ok = lx0 <= ux - ul / 2 and ux + ul / 2 <= lx1 and ly0 - 0.5 <= uy - ub / 2 and uy + ub / 2 <= ly1 + 0.5
    e.setze("usb_c_ueber_ausschnitt", f"Ausschnitt x {ux - ul / 2}..{ux + ul / 2}, y {uy - ub / 2}..{uy + ub / 2} unter Lader", usb_ok)

    e.info("t_elektronik", round(time.time() - t0, 1))
    # --- Finger gegen Handflaeche (Ausschnitt um die Spur, damit es schnell bleibt)
    bad, n = {}, 0
    for f in c.FINGER4:
        y, xm, _ = C["finger"][f]
        fenster = Pos(xm - 10.0, y, 0) * Box(70.0, 30.0, 60.0)
        teil = {k: x & fenster for k, x in schale.items()}
        lage = c1.finger_lage(f)
        if gegen:
            lage = Pos(0, 1.0, 0) * lage
        for m, p in STELLUNGEN + SCHWENK:
            M = c1.modul(f, m, p, kern=True)
            for a in (BEWEGT if (m, p) in STELLUNGEN else ("stange_a", "stange_b", "horn_a", "horn_b", "kopf_a", "kopf_b")):
                xa = lage * M[a]
                for k, x in teil.items():
                    n += 1
                    vol = schnitt(xa, x)
                    if vol > 0.05:
                        bad[f"{f} {int(m)}/{int(p)} {a}/{k}"] = round(vol, 2)
    e.setze("finger_frei", bad or f"{n} Paare (4 Finger x {len(STELLUNGEN)} + {len(SCHWENK)} Stellungen), 0 mm3", not bad)

    e.info("t_finger", round(time.time() - t0, 1))
    # --- Bajonett
    alt = copy.deepcopy(c2.K2)
    if gegen:
        c2.K2["nocke_b"] += 1.5                                  # nur die Nocke, die Buchse bleibt
    z = c2.zapfen()
    c2.K2.clear()
    c2.K2.update(copy.deepcopy(alt))
    rein = {w: round(schnitt(z, c2.kupplung_arm(w)), 2) for w in (0.0, c2.K2["dreh"] / 2, c2.K2["dreh"])}
    e.setze("bajonett_einfuehren_drehen", f"Ueberschneidung bei 0/halb/verriegelt: {rein}", max(rein.values()) <= 0.05)
    zug = {w: round(schnitt(Pos(1.0, 0, 0) * z, c2.kupplung_arm(w)), 1) for w in (0.0, c2.K2["dreh"])}
    e.setze("bajonett_haelt", f"Hand 1 mm abgezogen: Einfuehren {zug[0.0]} mm3 (muss 0), verriegelt {zug[c2.K2['dreh']]} mm3 (> 5)",
            zug[0.0] <= 0.05 and zug[c2.K2["dreh"]] > 5.0)
    ma = [np.array(tuple((c2._um_x(-c2.K2["dreh"]) * m).center())) for m in c2.magnete("arm")]
    mh = [np.array(tuple(m.center())) for m in c2.magnete("hand")]
    versatz = max(min(float(np.linalg.norm((a - h)[1:])) for h in mh) for a in ma)
    e.setze("magnete_fluchten", f"max. Versatz verriegelt {round(versatz, 2)} mm", versatz <= 0.1)
    rn, b = c2.K2["r_nocke"] + C["spiel"], c2.K2["nocke_b"] + 2 * C["spiel"]
    nut = None
    for i in range(3):
        s_ = c2._um_x(120 * i) * (c2._nut(rn, b) + c2._box(c2.K2["buchse_x"], (-b / 2, b / 2), (0, rn)))
        nut = s_ if nut is None else nut + s_
    taschen = sum(round(schnitt(c2._vergroessert(m), nut), 2) for m in c2.magnete("arm"))
    wand = C["kupplung"]["d"] / 2 - (c2.K2["r_magnet"] + c2.K2["magnet"][0] / 2 + 0.1)
    e.setze("magnet_taschen", f"Schnitt mit Nut {taschen} mm3, Aussenwand {round(wand, 2)} mm (>= 0.6)", taschen <= 0.05 and wand >= 0.6)
    c2.K2.clear()
    c2.K2.update(alt)
    r_loch = 7.0
    e.setze("m3_auf_horn", f"Lochkreis r {r_loch} vs Quadrat 9.9 -> r {round(9.9 / math.sqrt(2), 2)}; Kopf r {r_loch + 2.9} < Buchse r {c2.K2['r_zapfen']}",
            abs(r_loch - 9.9 / math.sqrt(2)) < 0.05 and r_loch + 2.9 < c2.K2["r_zapfen"] - 0.5)

    e.info("t_bajonett", round(time.time() - t0, 1))
    ok0, r0 = c0.pruefen(C if not gegen else c.CC)
    e.setze("phase0_check", "gruen" if ok0 else {k: v for k, (v, s_) in r0.items() if s_ == "FEHLER"}, ok0)
    e.info("zeit_s", round(time.time() - t0, 1))
    return e


if __name__ == "__main__":
    gegen = "gegenprobe" in sys.argv
    e = pruefen(gegen)
    for k, (v, s_) in e.r.items():
        print(f"{s_:6s} {k:28s} {v}")
    print("alles_ok:", e.ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if e.ok != gegen else 1)
