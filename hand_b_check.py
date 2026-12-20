"""Check Konzept B (schlanke Hand). Liest das Modell aus dem Cache (hand_b_cache.py), jeder Teil unter 60 s, Exit 1 bei Fehler.

Aufruf: python hand_b_check.py [alles|teile|bewegung|faust|nachbarn|sehne|griffe|gewicht] [gegenprobe]
  alles laeuft alle Teile nacheinander (zusammen ca. 2.5 min); einzeln je unter 60 s.
gegenprobe (muss je Teil FEHLER geben, nutzt denselben Cache):
  teile    Mittelfinger-Servo 3 mm naeher an die Wand -> Wand unter 2.6 mm; Sensordraht 3 mm versetzt, FSR 0.8 dick
  bewegung Daumenwurzel 8 mm hoeher (in der Handflaeche) -> trifft Ballen und Schale schon gestreckt
  faust, nachbarn  Beugung 125 Grad je Gelenk -> Glieder treffen Hand und sich gegenseitig
  sehne    Reibwert 0.6 statt 0.15 -> Knickverlust ueber 10 %
  griffe   Daumen beugt nur 10 Grad -> kein Spitzgriff
  gewicht  Grenze 150 g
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
import hand_b as b
import hand_b_cache as cache
from hand_a2_check import Ergebnis, schnitt

MAX_G = 200.0
MU = 0.15                 # Reibwert Dyneema auf PETG (Literatur 0.1-0.2, nicht gemessen)
ZYL_D = 32.0              # Zylindergriff wie in Phase 2
FEST = ("schale_unten", "deckel", "akzent_streifen", "daumen_bock")
KAUF = ("servo_", "rolle_", "elektronik")
DRUCKTEILE = ("schale_unten", "deckel", "daumen_bock", "akzent_", "rolle_")


def teile(C, G, E):
    E.setze("gueltig", [n for n, x in G.items() if not x.is_valid] or "alle", all(x.is_valid for x in G.values()))
    mehr = {n: len(x.solids()) for n, x in G.items() if n.startswith(DRUCKTEILE + ("g_",)) and len(x.solids()) != 1}
    E.setze("ein_koerper_je_druckteil", mehr or "ja", not mehr)
    # Druckteile untereinander und gegen Kaufteile
    druck = [n for n in FEST + ("akzent_ring",)]
    kauf = [n for n in G if n.startswith(KAUF)]
    treffer = {}
    for a, c in itertools.combinations(druck, 2):
        v = schnitt(G[a], G[c])
        if v > 0.05:
            treffer[f"{a}/{c}"] = round(v, 2)
    for a in druck:
        for c in kauf:
            v = schnitt(G[a], G[c])
            if v > 0.05:
                treffer[f"{a}/{c}"] = round(v, 2)
    for a, c in itertools.combinations(kauf, 2):
        if a.split("_")[-1] != c.split("_")[-1]:                       # Servo und eigene Rolle sitzen aufeinander
            v = schnitt(G[a], G[c])
            if v > 0.05:
                treffer[f"{a}/{c}"] = round(v, 2)
    E.setze("teile_frei", treffer or "keine Ueberschneidung", not treffer)
    luecken = b.wand_luecken(C)
    E.setze("wand_2.6_um_kaufteile_mm3", luecken or "ueberall", not luecken)
    # Einschmelzmuttern sitzen in vollem Material: Ring 1.2 mm um das Loch, so tief wie der Einsatz
    x0, x1, y0, y1, z0, z1 = b.grenzen(C)
    zt = z1 - C["deckel_t"]
    d_e, t_e = C["m25_einsatz"]
    voll = {}
    for x, y in C["deckel_schrauben_b"]:
        r = h.cyl_z(x, y, zt - t_e, zt, d_e + 2.4) - h.cyl_z(x, y, -50, 50, d_e)
        voll[f"deckel {x:.0f}/{y:.0f}"] = round(100 * schnitt(r, G["schale_unten"]) / r.volume)
    for x, y in C["ballen_schrauben"]:
        r = h.cyl_z(x, y, z0, z0 + t_e, d_e + 2.4) - h.cyl_z(x, y, -50, 50, d_e)
        voll[f"ballen {x:.0f}/{y:.0f}"] = round(100 * schnitt(r, G["schale_unten"]) / r.volume)
    E.setze("einsatz_im_material_%", voll, min(voll.values()) >= 99)
    sensor(C, G, E)


def sensor(C, G, E):
    """Kraftsensor: Pad frei vom Glied, Spalt = FSR-Dicke; Drahtweg offen durch Schale/Ballen und 0.5 mm weg von Kaufteilen."""
    pad_ok, weg = {}, {}
    kauf = {n: x for n, x in G.items() if n.startswith(KAUF)}
    for f in C["sensor_finger"]:
        P, g = G[f"p_{f}"], G[f"g_{f}_2"]
        zs = -C["glied_h"] / 2 + C["fsr_sitz"]
        pad_ok[f] = (round(schnitt(P, g), 3), round(zs - P.bounding_box().max.Z, 2), round(P.distance_to(g), 2))
        d_, _ = C["draht"]
        pf = b.draht_pfad(C, f)
        for p, q in zip(pf[:-1], pf[1:]):
            draht = m._strecke(p, q, d_ - 0.8)                            # Litzenbuendel O1.2 im Kanal O2
            huelle = m._strecke(p, q, d_ - 0.8 + 1.0)
            w = sum(schnitt(draht, G[k]) for k in FEST)
            k_ = {n: round(schnitt(huelle, x), 2) for n, x in kauf.items()}
            if w > 0.01 or any(v > 0 for v in k_.values()):
                weg[f] = {"wand": round(w, 2), **{n: v for n, v in k_.items() if v > 0}}
    t_f = C["fsr"][1]
    E.setze("pad_frei_spalt_fsr_seite", pad_ok, all(v[0] == 0 and abs(v[1] - t_f) < 0.02 and v[2] >= 0.15 for v in pad_ok.values()))
    E.setze("sensordraht_frei", weg or "offen, >= 0.5 mm zu Servos/Rollen", not weg)


def bewegung(C, G, E, stellungen=(0.0, 0.5)):
    """Glieder gegen Handflaeche, Deckel, Streifen und Ballen (bewegung: 0 und 50 %, faust: 100 %, getrennt wegen 60 s)."""
    treffer = {}
    for a in stellungen:
        for n, x in cache.finger_alle(C, G, a).items():
            v = sum(schnitt(x, G[k]) for k in FEST)
            if v > 0.5:
                treffer[f"{int(a * 100)}% {n}/hand"] = round(v, 1)
    E.setze("kollision_hand_" + "_".join(f"{int(a * 100)}" for a in stellungen), treffer or "keine", not treffer)


def nachbarn(C, G, E):
    """Glieder untereinander bei 0/50/100 % (bei 100 % darf der Daumen auf den Fingern liegen)."""
    treffer = {}
    for a in (0.0, 0.5, 1.0):
        F = cache.finger_alle(C, G, a)
        for (p, sp), (q, sq) in itertools.combinations(F.items(), 2):
            fp, fq = p.split("_")[1], q.split("_")[1]
            if "daumen" in (fp, fq) and fp != fq and a == 1.0:
                continue                                                # Faust: Daumen darf auf den Fingern liegen
            v = schnitt(sp, sq)
            if v > 0.5:
                treffer[f"{int(a * 100)}% {p}/{q}"] = round(v, 1)
    E.setze("kollision_glieder_0_50_100", treffer or "keine", not treffer)


def sehne(C, E, mu=MU):
    rg = C["rolle"][0] / 2 - 1.5
    weg_rolle = math.pi * rg                                            # MG90S: 180 Grad
    weg = C["hebel"] * math.radians(max(sum(C["beuge_max"]), sum(C["beuge_max_daumen"])))
    E.setze("sehnenweg_mm", f"{weg:.1f} gebraucht, Rolle {weg_rolle:.1f} (180 Grad)", weg <= weg_rolle)
    verlust, luft = {}, {}
    T = {n: x for n, x in cache.laden().items() if n.startswith(KAUF)}
    for f in m.FINGER:
        P = b.sehnen_pfad(C, f)
        knick = 0.0
        for p, q, r in zip(P, P[1:], P[2:]):
            u, v = q - p, r - q
            knick += math.acos(np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1))
        verlust[f] = (round(math.degrees(knick), 1), round(100 * (1 - math.exp(-mu * knick)), 1))
        zu_nah = {}
        for p, q in zip(P[:-1], P[1:]):
            v = q - p
            huelle = m._strecke(p + v / np.linalg.norm(v) * 0.6, q, 0.8 + 2 * 1.0)   # Sehne O0.8 + 1 mm Luft
            for n, x in T.items():
                if n != f"rolle_{f}":
                    w = schnitt(huelle, x)
                    if w > 0:
                        zu_nah[n] = round(w, 2)
        luft[f] = zu_nah or ">= 1 mm"
    E.setze("knick_grad_verlust_%", verlust, max(v[1] for v in verlust.values()) <= 10)
    E.setze("sehne_luft_1mm", luft, all(v == ">= 1 mm" for v in luft.values()))
    F = 0.216 / (rg / 1000)                                             # MG90S 2.2 kg cm bei 4.8 V
    E.info("sehnenkraft_N", round(F))
    E.info("kuppenkraft_N_ca", round(F * C["hebel"] / sum(C["glied_l"]["zeige"]), 1))


def sehne_frei(C, G, E):
    """Sehne O0.8 laeuft nirgends durch Schale, Deckel oder Ballen (Kanaele sind offen)."""
    wand = {}
    for f in m.FINGER:
        P = b.sehnen_pfad(C, f)
        for p, q in zip(P[:-1], P[1:]):
            v = q - p
            seil = m._strecke(p + v / np.linalg.norm(v) * 0.6, q - v / np.linalg.norm(v) * 0.6, 0.8)
            w = sum(schnitt(seil, G[k]) for k in FEST)
            if w > 0.01:
                wand[f] = round(w, 2)
    E.setze("sehne_durch_wand_frei", wand or "alle frei", not wand)


def griffe(C, G, E):
    def kuppe(f, a):
        T = cache.finger(C, G, f, b.winkel(C, a, f))
        return T.get(f"pad_{f}", T[f"glied_{f}_2"])                    # mit Sensor: das Pad greift
    Dk = {a: kuppe("daumen", a) for a in np.linspace(0, 1, 11)}
    Zk = {a: kuppe("zeige", a) for a in np.linspace(0, 1, 11)}
    paar = min(itertools.product(Dk, Zk), key=lambda p: (Dk[p[0]].center() - Zk[p[1]].center()).length)
    D, Z = Dk[paar[0]], Zk[paar[1]]
    d = 0.0 if schnitt(D, Z) > 0 else D.distance_to(Z)
    E.setze("spitzgriff", f"Abstand {d:.1f} mm bei Daumen {paar[0]:.0%}, Zeige {paar[1]:.0%}", d <= 1.0)
    # Zylinder O32 vor der Handflaeche: erst Grund-, dann Mittel-, dann Endgelenk beugen bis Kontakt; >= 2 Glieder am Zylinder
    hh = C["glied_h"]
    zf = min(b.finger_z(C, f) for f in ("zeige", "mittel", "ring", "klein"))
    zyl = Pos(b.stift_x(C) + 12.0, 0, zf - hh / 2 - ZYL_D / 2 - 3.0) * Rot(90, 0, 0) * Cylinder(ZYL_D / 2, 120)
    ergebnis = {}
    for f in ("zeige", "mittel", "ring", "klein"):
        w, an = [0.0, 0.0, 0.0], []
        for j in range(3):
            def trifft(a):
                w[j] = a
                return schnitt(cache.finger(C, G, f, w)[f"glied_{f}_{j}"], zyl) > 0
            hi = m.beuge_max(C, f)[j]
            if not trifft(hi):
                continue
            lo = 0.0
            for _ in range(5):
                mi = (lo + hi) / 2
                lo, hi = (lo, mi) if trifft(mi) else (mi, hi)
            w[j] = lo
            an.append(j)
        ergebnis[f] = (an, [round(x) for x in w])
    hand = sum(schnitt(zyl, G[k]) for k in FEST)
    E.setze("zylindergriff_d32", ergebnis, all(len(v[0]) >= 2 for v in ergebnis.values()) and hand < 0.5)


def gewicht(C, G, E, max_g=MAX_G):
    T = {n: x for n, x in G.items() if not n.startswith(("g_", "p_", "akzent_"))}
    T["deckel"] = G["deckel"]
    for f in m.FINGER:
        for i in range(3):
            T[f"glied_{f}_{i}"] = G[f"g_{f}_{i}"]
    g = m.gewicht(T, C)
    for n in ("akzent_streifen", "akzent_ring"):                       # orange PETG, klein: wie Glieder gerechnet
        g[n] = G[n].volume * C["petg"] * C["fuell_glied"]
    for f in C["sensor_finger"]:
        g[f"pad_{f}"] = G[f"p_{f}"].volume * C["tpu"]                  # TPU, 100 %
    g["sensorik"] = 2.0                                                 # 2 FSR 0.5 g, Litzen ca. 1 g, 10 R + 2 C 0.5 g (Schaetzung, MESSEN)
    g["schrauben"] = 4 * 0.9 + 5 * 0.5 + 5 * 0.3                        # B: 4 M3, 5 M2.5, 5 Einsaetze, keine Servoschrauben (Laschen ab)
    g["stifte"] = 15 * C["stift_g"]                                    # 15 Stifte O2 wie in Phase 2
    s = sum(g.values())
    E.setze("gewicht_g", f"{s:.1f} (Grenze {max_g:.0f})", s <= max_g)
    E.info("gewicht_teile_g", {k: round(v, 1) for k, v in g.items() if k in ("schale_unten", "deckel", "daumen_bock")})


if __name__ == "__main__":
    gegen = "gegenprobe" in sys.argv
    wahl = next((a for a in sys.argv[1:] if a in ("alles", "teile", "bewegung", "faust", "nachbarn", "sehne", "griffe", "gewicht")), "alles")
    t0 = time.time()
    G = cache.laden()
    E = Ergebnis()
    E.info("cache_s", round(time.time() - t0, 1))
    C = copy.deepcopy(b.CB)
    schritte = {
        "teile": lambda: teile(C, G, E),
        "bewegung": lambda: bewegung(C, G, E),
        "faust": lambda: bewegung(C, G, E, (1.0,)),
        "nachbarn": lambda: nachbarn(C, G, E),
        "sehne": lambda: (sehne(C, E, 0.6 if gegen else MU), sehne_frei(C, G, E)),
        "griffe": lambda: griffe(C, G, E),
        "gewicht": lambda: gewicht(C, G, E, 150.0 if gegen else MAX_G),
    }
    if gegen:
        r, s_, yb = C["servo_lage"]["mittel"]
        C["servo_lage"]["mittel"] = (r, s_, yb + 3.0)
        C["beuge_max"] = (125.0, 125.0, 125.0)
        C["beuge_max_daumen"] = (10.0, 10.0, 10.0)
        C["draht"] = (C["draht"][0], C["draht"][1] + 3.0)              # Sensordraht 3 mm weiter innen -> durch die Wand
        C["fsr"] = (C["fsr"][0], 0.8, *C["fsr"][2:])                     # FSR 0.8 dick: Spalt am Pad passt nicht
        (px, py, pz), wdr = C["daumen_lage"]
        C["daumen_lage"] = ((px, py, pz + 8.0), wdr)                    # Daumenwurzel 8 mm in die Handflaeche
    for name, fn in schritte.items():
        if wahl in ("alles", name):
            t1 = time.time()
            fn()
            E.info(f"zeit_{name}_s", round(time.time() - t1, 1))
    for k, (v, s) in E.r.items():
        print(f"{s:6s} {k:28s} {v}")
    print("alles_ok:", E.ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if E.ok != gegen else 1)
