"""Schneller Check Phase 1 (Konzept A): Flansch, Servo-Einbau, Wand, Gewicht. Unter 60 s, Exit 1 bei Fehler.

Aufruf: python hand_a_check.py [gegenprobe]
gegenprobe = Zeigefinger-Servo 3 mm zur Seite und Flansch 1 mm zu tief: der Check muss dann scheitern.
"""
import copy
import itertools
import math
import sys
import time

import hand_a as h

MAX_G = 200.0          # Nutzlast RoArm-M3 laut Waveshare (pruefen), die ganze Hand muss darunter bleiben
FINGER_G = 48.0        # Finger aus dem Konzept (5 Finger, 3 Glieder, Stifte, Sehnen), wird in Phase 2 genau


def pruefen(C):
    t0 = time.time()
    T = h.teile(C)
    r, ok = {}, True

    def setze(name, wert, gut):
        nonlocal ok
        r[name] = (wert, "ok" if gut else "FEHLER")
        ok &= bool(gut)

    # 1. Alle Koerper gueltig
    setze("gueltig", [n for n, s in T.items() if not s.is_valid] or "alle", all(s.is_valid for s in T.values()))
    stuecke = {n: len(T[n].solids()) for n in T if n.startswith(h.DRUCK)}
    setze("ein_koerper_je_druckteil", stuecke, all(v == 1 for v in stuecke.values()))

    # 2. Flansch: liegt auf der Hornflaeche, nichts ragt nach hinten in die feste Gabel
    xmin = min(s.bounding_box().min.X for s in T.values())
    setze("flansch_auf_horn_mm", round(xmin, 2), abs(xmin) < 0.01)
    setze("luft_zur_gabel_mm", round(xmin - C["gabel_ende_x"], 2), xmin - C["gabel_ende_x"] >= 1.0)
    kd, kh = C["mittelschraube"]
    setze("mittelschraube_kopf", f"Loch {C['mitte_loch']} fuer Kopf {kd}, Platte {C['flansch_t']} fuer {kh}",
          C["mitte_loch"] >= kd + 1.0 and C["flansch_t"] >= kh + 0.3)
    gew = C["flansch_t"] + C["horn_gewinde_tief"]
    setze("flanschschraube", f"M3 x 6: {6 - C['flansch_t']:.1f} mm im Horn (Gewinde {C['horn_gewinde_tief']})",
          6 - C["flansch_t"] >= 2.0 and 6 <= gew)

    # 3. Kaufteile und Rollen kollidieren nicht mit der Schale, dem Deckel oder untereinander
    huelle = h.huelle(C)
    fest = {"schale_unten": T["schale_unten"], "deckel": T["deckel"]}
    lose = {n: s for n, s in T.items() if n.startswith(("servo_", "rolle_", "elektronik"))}
    treffer = {}
    for (a, sa), (b, sb) in itertools.product(lose.items(), fest.items()):
        v = (sa & sb).volume
        if v > 0.5:
            treffer[f"{a}/{b}"] = round(v, 1)
    for (a, sa), (b, sb) in itertools.combinations(lose.items(), 2):
        if a.split("_")[-1] == b.split("_")[-1] and {a.split("_")[0], b.split("_")[0]} == {"servo", "rolle"}:
            continue                                    # Rolle steckt absichtlich auf ihrer Welle
        v = (sa & sb).volume
        if v > 0.05:
            treffer[f"{a}/{b}"] = round(v, 2)
    setze("kollisionen_mm3", treffer or "keine", not treffer)
    raus = {n: round((s - huelle).volume, 1) for n, s in lose.items() if (s - huelle).volume > 0.05}
    setze("ragt_aus_der_hand_mm3", raus or "nichts", not raus)

    # 4. Rollen: Abstand untereinander (O16 drehen frei)
    P = {n: h.wellenpunkt(C, n) for n in h.servos(C)}
    rd = C["rolle"][0]
    dmin = min(math.dist(P[a], P[b]) - rd for a, b in itertools.combinations(P, 2))
    setze("rollen_luft_mm", round(dmin, 2), dmin >= 1.0)

    # 5. Wand: kein Servo-Ausschnitt naeher als 'wand' an der Aussenseite
    rand = huelle.faces()
    taschen = [h.servo_tasche(C, n) for n in h.servos(C)] + [h.rollen_raum(C, n) for n in h.servos(C)] + [T["elektronik"]]
    wmin = min(min(f.distance_to(s) for f in rand) for s in taschen)      # ab Ausschnitt, nicht ab Kaufteil
    setze("wand_min_mm", round(wmin, 2), wmin >= C["wand"])

    # 6. Gewicht und Moment am Roll-Flansch
    g = h.gewicht(T, C)
    summe = sum(g.values()) + FINGER_G
    setze("gewicht_g", f"{sum(g.values()):.0f} Handflaeche + {FINGER_G:.0f} Finger = {summe:.0f} (max {MAX_G:.0f})", summe <= MAX_G)
    xs = sum(g[n] * T[n].center().X for n in g if n in T) / sum(g[n] for n in g if n in T)
    x_finger = C["palm"][0] + 30.0
    m = (sum(g.values()) * xs + FINGER_G * x_finger) * 9.81e-3
    r["moment_flansch_Nmm"] = (round(m), "info")
    r["zeit_s"] = (round(time.time() - t0, 1), "info")
    return ok, r


if __name__ == "__main__":
    C = copy.deepcopy(h.C)
    gegen = "gegenprobe" in sys.argv
    if gegen:
        C["servo_luft"] = -1.8                         # Fingerservos ueberlappen
        C["flansch_t"] = 2.0                           # Kopf der Mittelschraube passt nicht
    ok, r = pruefen(C)
    for k, (v, s) in r.items():
        print(f"{s:6s} {k:24s} {v}")
    print("alles_ok:", ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if ok != gegen else 1)
