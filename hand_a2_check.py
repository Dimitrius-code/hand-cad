"""Schneller Check Phase 2 (Finger). Unter 60 s je Teil, Exit 1 bei Fehler.

Aufruf: python hand_a2_check.py [alles|phase1|bewegung|sehne|griffe|gewicht] [gegenprobe]
gegenprobe = Beugung 125 Grad (ueber dem Anschlag), Hebel 7 mm (Sehnenweg zu lang), Finger enger (Nachbarn kollidieren).
"""
import copy
import itertools
import math
import sys
import time

import numpy as np
from build123d import Cylinder, Pos, Rot

import hand_a as h
import hand_a2 as m
import hand_a_check

MAX_G = 200.0
MU = 0.15                 # Reibwert Dyneema auf PETG (Literatur 0.1-0.2, nicht gemessen)
ZYL_D = 32.0              # Zylindergriff: Durchmesser wie der Labyrinth-Knopf


def bb_nah(a, b, luft=0.5):
    A, B = a.bounding_box(), b.bounding_box()
    return not (A.min.X > B.max.X + luft or B.min.X > A.max.X + luft or A.min.Y > B.max.Y + luft or B.min.Y > A.max.Y + luft
                or A.min.Z > B.max.Z + luft or B.min.Z > A.max.Z + luft)


def schnitt(a, b):
    return (a & b).volume if bb_nah(a, b) else 0.0


class Ergebnis:
    def __init__(self):
        self.r, self.ok = {}, True

    def setze(self, name, wert, gut):
        self.r[name] = (wert, "ok" if gut else "FEHLER")
        self.ok &= bool(gut)

    def info(self, name, wert):
        self.r[name] = (wert, "info")


def phase1(C, E):
    ok, r = hand_a_check.pruefen(C)
    schlecht = {k: v for k, (v, s) in r.items() if s == "FEHLER" and k != "gewicht_g"}
    E.setze("phase1_checks", schlecht or "alle ok (Sehnenloecher an neuer Fingerlage)", not schlecht)


def bewegung(C, E):
    schale, _ = m.schale2(C)
    deckel = h.teile(C)["deckel"] + m.daumen_bock(C)                # fest: Deckel und angeschraubter Daumenbock
    # 1. Beugeanschlag: jedes Gelenk allein, groesster Winkel ohne Ueberschneidung der Glieder
    anschlag = {}
    for f in ("zeige", "daumen"):
        for j in range(3):
            lo, hi = 0.0, 160.0
            for _ in range(9):
                a = (lo + hi) / 2
                w = [0.0, 0.0, 0.0]
                w[j] = a
                T = m.finger_teile(C, f, w)
                vor = T[f"glied_{f}_{j - 1}"] if j > 0 else schale
                if schnitt(vor, T[f"glied_{f}_{j}"]) > 0.5:
                    hi = a
                else:
                    lo = a
            anschlag[f"{f}_{j}"] = round(lo, 1)
    knapp = {k: v for k, v in anschlag.items() if v < m.beuge_max(C, k.split("_")[0])[int(k[-1])]}
    E.setze("beugeanschlag_grad", anschlag, not knapp)
    # 2. Ganze Hand bei 0, 50, 100 % Beugung: Glieder gegen Schale, Deckel, Nachbarglieder, Nachbarfinger
    treffer = {}
    for anteil in (0.0, 0.5, 1.0):
        G = {}
        for f in m.FINGER:
            G.update({n: s for n, s in m.finger_teile(C, f, m.winkel(C, anteil, f)).items() if n.startswith("glied_")})
        for n, s in G.items():
            for name, fest in (("schale", schale), ("deckel", deckel)):
                v = schnitt(s, fest)
                if v > 0.5:
                    treffer[f"{int(anteil * 100)}% {n}/{name}"] = round(v, 1)
        for (a, sa), (b, sb) in itertools.combinations(G.items(), 2):
            fa, fb = a.split("_")[1], b.split("_")[1]
            if "daumen" in (fa, fb) and fa != fb and anteil == 1.0:
                continue                                            # voll geschlossen darf der Daumen die Finger beruehren (Greifen)
            v = schnitt(sa, sb)
            if v > 0.5:
                treffer[f"{int(anteil * 100)}% {a}/{b}"] = round(v, 1)
    E.setze("kollisionen_bewegung_mm3", treffer or "keine (0, 50, 100 %)", not treffer)


def sehne(C, E):
    rg = (C["rolle"][0] - 3.0) / 2
    weg_rolle = math.pi * rg                                        # MG90S: 180 Grad
    weg = C["hebel"] * math.radians(max(sum(C["beuge_max"]), sum(C["beuge_max_daumen"])))
    E.setze("sehnenweg_mm", f"{weg:.1f} gebraucht, Rolle {weg_rolle:.1f} (180 Grad, Rille r {rg})", weg <= weg_rolle)
    # Sehne (Dyneema O0.8) von der Rolle zum Lagerbock: Abstand zu fremden Rollen und Kaufteilen, Winkel, Daumen-Knick
    T = h.teile(C)
    schale, _ = m.schale2(C)
    winkel, luft, wand = {}, {}, {}
    for f in m.FINGER:
        P = m.sehnen_pfad(C, f)
        v, w = P[1] - P[0], P[2] - P[1]
        winkel[f] = math.degrees(math.acos(np.clip(v @ w / np.linalg.norm(v) / np.linalg.norm(w), -1, 1)))
        seil = m._strecke(P[0] + v / np.linalg.norm(v) * 0.6, P[1], 0.8)    # erst 0.6 mm nach dem Ablaufpunkt
        huelle = m._strecke(P[0] + v / np.linalg.norm(v) * 0.6, P[1], 0.8 + 2 * 1.0)   # Sehne + 1 mm Luft
        zu_nah = {n: round(schnitt(huelle, x), 2) for n, x in T.items()
                  if n.startswith(("servo_", "rolle_", "elektronik")) and n != f"rolle_{f}"}
        zu_nah = {n: v for n, v in zu_nah.items() if v > 0}
        luft[f] = zu_nah or ">= 1 mm"
        wand[f] = round(schnitt(seil, schale), 2)
    # Knick der Sehne am Eingang des Lagerbocks: Reibverlust nach Seilreibung 1 - exp(-mu * Winkel), mu 0.15 Dyneema auf PETG
    verlust = {f: round(100 * (1 - math.exp(-MU * math.radians(wi))), 1) for f, wi in winkel.items()}
    E.setze("sehne_knick_grad_verlust_%", {f: (round(winkel[f], 1), verlust[f]) for f in winkel}, max(verlust.values()) <= 10)
    E.setze("sehne_luft_1mm", luft, all(v == ">= 1 mm" for v in luft.values()))
    E.setze("sehne_durch_wand_frei_mm3", wand, max(wand.values()) <= 0.01)
    # Lagerboecke und Kanaele duerfen keine Kaufteile oder Rollenraeume treffen
    stoer = {}
    _, _, _, _, z0, _ = h.palm_grenzen(C)
    nur_boecke = m.boecke(C) + m.daumen_bock(C)
    for x, y in C["daumen_schrauben"]:                              # Schraubenkoepfe M2.5 innen auf dem Boden (O4.5 x 2 + Luft)
        nur_boecke += h.cyl_z(x, y, z0 + C["wand"], z0 + C["wand"] + 2.5, 5.5)
    for n, x in list(T.items()) + [(f"rollenraum_{k}", h.rollen_raum(C, k)) for k in h.servos(C)]:
        if n.startswith(("servo_", "rolle_", "elektronik", "rollenraum_")):
            v = schnitt(nur_boecke, x)
            if v > 0.05:
                stoer[n] = round(v, 2)
    E.setze("boecke_frei", stoer or "frei", not stoer)
    # Kraft (nur Info): MG90S 2.2 kg cm bei 4.8 V
    F = 0.216 / (rg / 1000)
    E.info("sehnenkraft_N", round(F))
    E.info("kuppenkraft_N_ca", round(F * C["hebel"] / sum(C["glied_l"]["zeige"]), 1))


def kuppe(C, f, a):
    return m.finger_teile(C, f, m.winkel(C, a, f))[f"glied_{f}_2"]


def griffe(C, E):
    # Spitzgriff: Daumen- und Zeigefingerkuppe. Grob suchen (Kuppenmitte), dann am Koerper messen.
    Dk = {a: kuppe(C, "daumen", a) for a in np.linspace(0, 1, 6)}
    Zk = {a: kuppe(C, "zeige", a) for a in np.linspace(0, 1, 6)}
    paar = min(itertools.product(Dk, Zk), key=lambda p: (Dk[p[0]].center() - Zk[p[1]].center()).length)
    D, Z = Dk[paar[0]], Zk[paar[1]]
    d = 0.0 if schnitt(D, Z) > 0 else D.distance_to(Z)
    E.setze("spitzgriff", f"Abstand {d:.1f} mm bei Daumen {paar[0]:.0%}, Zeige {paar[1]:.0%}", d <= 1.0)
    # Zylindergriff O32 vor der Handflaeche: wie beim Sehnenzug beugt erst das Grundgelenk bis zum Kontakt,
    # dann das Mittel-, dann das Endgelenk. Umschlossen = mindestens 2 Glieder am Zylinder, Zylinder trifft die Hand nicht.
    hh = C["glied_h"]
    zyl = Pos(m.stift_x(C) + 12.0, 0, m.finger_z(C) - hh / 2 - ZYL_D / 2 - 3.0) * Rot(90, 0, 0) * Cylinder(ZYL_D / 2, 120)
    ergebnis = {}
    for f in ("zeige", "mittel", "ring", "klein"):
        w, an = [0.0, 0.0, 0.0], []
        for j in range(3):
            def trifft(a):
                w[j] = a
                return schnitt(m.finger_teile(C, f, w)[f"glied_{f}_{j}"], zyl) > 0
            hi = m.beuge_max(C, f)[j]
            if not trifft(hi):
                continue                                            # Anschlag erreicht ohne Kontakt, naechstes Gelenk
            lo = 0.0
            for _ in range(5):                                      # auf 1/32 des Bereichs, ca. 2 Grad
                mi = (lo + hi) / 2
                lo, hi = (lo, mi) if trifft(mi) else (mi, hi)
            w[j] = lo
            an.append(j)
        ergebnis[f] = (an, [round(x) for x in w])
    schale, _ = m.schale2(C)
    E.setze("zylindergriff_d32", ergebnis, all(len(v[0]) >= 2 for v in ergebnis.values()) and schnitt(zyl, schale) < 0.5)


def gewicht(C, E):
    T = m.teile(C)
    g = m.gewicht(T, C)
    s = sum(g.values())
    fi = sum(v for k, v in g.items() if k.startswith(("glied_", "stift_")))
    E.setze("gewicht_g", f"{s:.0f} (davon Finger {fi:.0f}), max {MAX_G:.0f}", s <= MAX_G)
    E.setze("ein_koerper_je_druckteil", [n for n, x in T.items() if n.startswith(m.DRUCK) and len(x.solids()) != 1] or "ja",
            all(len(x.solids()) == 1 for n, x in T.items() if n.startswith(m.DRUCK)))
    E.setze("gueltig", [n for n, x in T.items() if not x.is_valid] or "alle", all(x.is_valid for x in T.values()))


TEILE = {"phase1": phase1, "bewegung": bewegung, "sehne": sehne, "griffe": griffe, "gewicht": gewicht}

if __name__ == "__main__":
    C = copy.deepcopy(m.C2)
    gegen = "gegenprobe" in sys.argv
    if gegen:
        C["beuge_max"] = (125.0, 125.0, 125.0)
        C["hebel"] = 7.0
        C["finger"]["mittel"] = (12.0, 0.0, 14.0)
        C["finger_y"] = {f: v[0] for f, v in C["finger"].items()}
    wahl = next((a for a in sys.argv[1:] if a in TEILE or a == "alles"), "alles")
    E = Ergebnis()
    for name, fn in TEILE.items():
        if wahl in ("alles", name):
            t0 = time.time()
            fn(C, E)
            E.info(f"zeit_{name}_s", round(time.time() - t0, 1))
    for k, (v, s) in E.r.items():
        print(f"{s:6s} {k:26s} {v}")
    print("alles_ok:", E.ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if E.ok != gegen else 1)
