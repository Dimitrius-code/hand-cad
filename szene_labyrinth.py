"""Szene: RoArm-M3 mit Hand A (Phase 1 + Konzept-Finger) dreht den Knopf eines Kugel-Labyrinths.

Idee: Die Hand greift den Knopf von vorne (Spitzgriff), die Roll-Achse des Handgelenks liegt auf der Knopfachse.
Dann dreht das Roll-Servo den Knopf, der Arm selbst bleibt still.
Einschraenkung: Die Hand zeigt in der Draufsicht immer radial vom Armsockel weg. Ein Arm erreicht deshalb nur EINEN
Knopf so; fuer den zweiten (an der Seite) braucht es einen zweiten Arm oder Umgreifen.
Labyrinth: generisches Kugel-Labyrinth, Masse geschaetzt (MESSEN am echten Spiel).

Aufruf: python szene_labyrinth.py [check|bild|step|alle] [--schnell]
Welt: Z oben, Tisch z = 0, Armsockel-Achse bei x = 0, y = 0, Hand zeigt nach +X.
"""
import math
import pathlib
import re
import sys

import numpy as np
from build123d import Box, Color, Compound, Cylinder, Location, Pos, Rot, Sphere, export_step

import hand_a as h
import hand_konzepte as hk

ag = hk.ag
OUT = pathlib.Path(__file__).resolve().parent

L = {
    "kiste": (270.0, 310.0, 90.0), "wand": 10.0,           # Tiefe (x), Breite (y), Hoehe; Front zeigt zum Arm (-X)
    "brett": (240.0, 280.0, 8.0, 62.0),                    # Spielbrett: Tiefe, Breite, Dicke, Hoehe Unterkante
    "knopf": (32.0, 18.0, 8.0, 26.0, 45.0),                # O, Laenge Knopf, O Welle, Wellenlaenge ausserhalb, Hoehe Mitte
    "kugel": 12.0, "loch": 15.0,
    "griff_x": 50.0,                                       # Knopfmitte vor der Handflaechen-Vorderkante (bei 30 passt der Mittelfinger nicht)
    "roll": 20.0,                                          # Handgelenk-Roll im Bild (= Knopf gedreht)
    "podest": 95.0,                                        # Unterlage (z. B. Buecherstapel): ohne kommt das Handgelenk an den Anschlag
    "r_max": 300.0,                                        # Horn hoechstens so weit vom Sockel (nicht ganz gestreckt)
}


# ---------------- Labyrinth ----------------
def labyrinth(x_front):
    """{name: Shape} in Welt. x_front = Vorderwand aussen."""
    T, B, H = L["kiste"]
    w = L["wand"]
    x0, x1 = x_front, x_front + T
    kiste = Pos((x0 + x1) / 2, 0, H / 2) * Box(T, B, H) - Pos((x0 + x1) / 2, 0, H / 2 + w) * Box(T - 2 * w, B - 2 * w, H)
    pz = L["podest"]
    bt, bb, bd, bz = L["brett"]
    neig = Rot(0, 0, 0)
    brett = Pos((x0 + x1) / 2, 0, bz + bd / 2) * Box(bt, bb, bd)
    rng = np.random.default_rng(7)
    waende = []
    for i in range(16):                                    # Irrgarten: zufaellige Stege, fest gesaet
        lang = rng.uniform(40, 110)
        quer = rng.random() < 0.5
        cx = rng.uniform(x0 + 30, x1 - 30)
        cy = rng.uniform(-bb / 2 + 30, bb / 2 - 30)
        waende.append(Pos(cx, cy, bz + bd + 5) * Box(8 if quer else lang, lang if quer else 8, 10))
    for cx, cy in zip(rng.uniform(x0 + 25, x1 - 25, 18), rng.uniform(-bb / 2 + 25, bb / 2 - 25, 18)):
        brett -= Pos(cx, cy, bz + bd / 2) * Cylinder(L["loch"] / 2, bd + 2)
    rand = Pos((x0 + x1) / 2, 0, bz + bd + 6) * (Box(bt, bb, 12) - Box(bt - 12, bb - 12, 14))
    kd, kl, wd, wl, kz = L["knopf"]
    welle = Pos(x0 - wl / 2 + w / 2, 0, kz) * Rot(0, 90, 0) * Cylinder(wd / 2, wl + w)
    knopf = Pos(x0 - wl + kl / 2 - 2, 0, kz) * Rot(0, 90, 0) * Cylinder(kd / 2, kl)
    seite = Pos((x0 + x1) / 2, B / 2 + wl - kl / 2 + 2, kz) * Rot(90, 0, 0) * Cylinder(kd / 2, kl)
    seite_w = Pos((x0 + x1) / 2, B / 2 + wl / 2 - w / 2, kz) * Rot(90, 0, 0) * Cylinder(wd / 2, wl + w)
    kugel = Pos(x0 + 70, 40, bz + bd + L["kugel"] / 2) * Sphere(L["kugel"] / 2)
    ay, az = L.get("achse_yz", (0.0, pz + kz))
    hoch = Pos(0, ay, az - kz)                                             # Knopfachse = Roll-Achse
    teile = {"kiste": kiste, "brett": neig * brett, "irrgarten": Compound(children=waende), "rand": rand,
             "welle_vorne": welle, "knopf_vorne": knopf, "welle_seite": seite_w, "knopf_seite": seite, "kugel": kugel}
    teile = {n: hoch * t for n, t in teile.items()}
    if pz > 0:
        ph = az - kz
        teile["podest"] = Pos((x0 + x1) / 2, ay, ph / 2) * Box(T + 20, B + 20, ph)
    return teile
    return {"kiste": kiste, "brett": neig * brett, "irrgarten": Compound(children=waende), "rand": rand,
            "welle_vorne": welle, "knopf_vorne": knopf, "welle_seite": seite_w, "knopf_seite": seite, "kugel": kugel}


# ---------------- Finger ----------------
def finger_basis(C):
    """Fingerwurzeln an der Vorderkante der Handflaeche (Hand-Koordinaten)."""
    x1 = C["palm"][0] - 4                                               # Vorderkante der Handflaeche bei x = palm[0]
    return {f: (x1, y, -2.0) for f, y in C["finger_y"].items()} | {"daumen": (67.0, C["palm"][1] / 2 - 4, -16.0)}   # Daumen vorne: gegenueber den Fingern


def finger_lage(basis, gier, nick):
    return Pos(*basis) * Rot(0, 0, gier) * Rot(0, nick, 0)


def spitze(laengen, beugung, lage):
    loc = lage
    for Lg, a in zip(laengen, beugung):
        loc = loc * Rot(0, a, 0) * Pos(Lg, 0, 0)
    return np.array(tuple(loc.position))


def glied_punkte(laengen, beugung, lage, n=4):
    """Punkte entlang der Fingermittellinie (fuer die Straffunktion)."""
    loc, P = lage, []
    for Lg, a in zip(laengen, beugung):
        loc = loc * Rot(0, a, 0)
        for t in np.linspace(0, 1, n, endpoint=False):
            P.append(np.array(tuple((loc * Pos(Lg * t, 0, 0)).position)))
        loc = loc * Pos(Lg, 0, 0)
    P.append(np.array(tuple(loc.position)))
    return np.array(P)


def griff(C):
    """Spitzgriff am Knopfumfang: jeder Finger beugt zur Knopfachse hin (Rollwinkel der Wurzel = Richtung zur Achse),
    Spitzen auf Radius Knopf + Fingerradius, kein Punkt der Fingermitte im Knopf. Kleine Optimierung, nur Optik."""
    from scipy.optimize import minimize
    xk = C["palm"][0] + L["griff_x"]
    kd, kl = L["knopf"][0], L["knopf"][1]
    x_knopf = (xk - kl / 2, xk + kl / 2)                                  # Knopf in Hand-x (siehe labyrinth())
    winkel = {"zeige": 15, "mittel": 70, "ring": 115, "klein": 165, "daumen": 275}
    B, out = finger_basis(C), {}
    for f, wi in winkel.items():
        Lg = hk.FINGER[f]
        d = 15.0 if f != "daumen" else 16.5
        rz = kd / 2 + d * 0.42 + 1.5                                      # Spitze beruehrt den Knopf (Glieder sind dicker als die Kuppe)
        ziel = np.array((x_knopf[0] + 6, rz * math.cos(math.radians(wi)), rz * math.sin(math.radians(wi))))
        roll = wi + 270.0                                                 # Beugerichtung (lokal -Z) zeigt vom Ziel zur Achse

        def lage(p):
            g, n = p[:2]
            return Pos(*B[f]) * Rot(0, 0, g) * Rot(0, n, 0) * Rot(roll, 0, 0)

        def beug(p):
            return (p[2], p[3], 0.8 * p[3])                               # Grundglied darf strecken (Krallengriff)

        def fehler(p):
            P = glied_punkte(Lg, beug(p), lage(p))
            r = np.hypot(P[:, 1], P[:, 2])
            drin = (P[:, 0] > x_knopf[0] - 4) & (P[:, 0] < x_knopf[1] + 4)
            straf = np.clip(kd / 2 + d * 0.5 + 1.0 - r[drin][:-1], 0, None).sum()
            wand = x_knopf[1] + L["knopf"][3] - L["knopf"][1] + 2            # Kistenwand in Hand-x
            vorn = np.clip(P[:, 0] + d * 0.6 + 1.0 - wand, 0, None).sum()     # Gelenke (Radius ~0.55 d) nicht an die Wand
            return np.linalg.norm(P[-1] - ziel) + 2 * straf + 10 * vorn + 0.01 * abs(p[3])
        best = None
        for start in ((0, 0, -20, 40), (0, 0, 0, 50), (0, 0, -40, 70), (0, 10, -10, 30)):
            res = minimize(fehler, start, method="Nelder-Mead", options={"maxiter": 900, "xatol": 0.05})
            if best is None or res.fun < best.fun:
                best = res
        out[f] = (lage(best.x), beug(best.x), best.fun)
    return out


def knopf_hand(C):
    """Knopf in Hand-Koordinaten (Achse = Roll-Achse)."""
    xk = C["palm"][0] + L["griff_x"]
    return Pos(xk, 0, 0) * Rot(0, 90, 0) * Cylinder(L["knopf"][0] / 2, L["knopf"][1])


def finger_teile(C):
    """Finger aus griff(); danach je Finger die Beugung per Bisektion so, dass die Kuppe den Knopf gerade beruehrt."""
    T, knopf = {}, knopf_hand(C)
    for f, (lage, beug, fe) in griff(C).items():
        d = 15.0 if f != "daumen" else 16.5

        def bau(k):
            g, j = hk.finger(hk.FINGER[f], d, (beug[0], beug[1] * k, beug[2] * k))
            return Compound(children=[lage * s for s in g]), Compound(children=[lage * s for s in j])
        lo, hi = 0.5, 1.5                                                     # Faktor auf die Beugung
        for _ in range(12):
            k = (lo + hi) / 2
            g, _j = bau(k)
            if (g & knopf).volume > 0.01 or g.distance_to(knopf) < 0.1:
                hi = k                                                        # schon im Knopf: weniger beugen
            else:
                lo = k
        g, j = bau(lo)
        if g.distance_to(knopf) > 1.0:                                        # erreicht den Knopf nicht durch Beugen
            g, j = bau(min(1.5, lo))
        T[f"finger_{f}"], T[f"gelenke_{f}"] = g, j
    return T


# ---------------- Pose ----------------
def pose(H):
    """Armwinkel so, dass die Hornmitte bei H = (r, z) liegt und die Hand waagrecht zeigt."""
    S0, E0, W0, G0 = ag.gelenke(0, 90, 0)
    d = np.array((h.C["horn_achse"][0], h.C["horn_achse"][2])) - W0
    W = np.array(H) - d
    G = W + np.array((ag.ARM["hand"], -ag.ARM["hand_versatz"]))
    loes = ag.ik(G[0], G[1], 90)
    return loes


def hand_in_welt(q, roll, hand):
    """Hand-Koordinaten -> Welt (build123d-Location), wie Glied 'greifer'."""
    return ag.ort("greifer", q, (0, 0, 0)) * Pos(*h.C["horn_achse"]) * Rot(roll, 0, 0)


def aufbau():
    C = h.C
    xk_hand = C["palm"][0] + L["griff_x"]                # Knopfmitte in Hand-x
    # Hornmitte waagrecht auf Knopfhoehe; Abstand zum Sockel so waehlen, dass IK loesbar ist und nichts kollidiert
    best = None
    kz = L["podest"] + L["knopf"][4]
    for r_h in np.arange(100, L["r_max"] + 0.1, 2.0):
        for q3 in pose((r_h, kz)):
            q = (0.0, *q3)
            x_front = r_h + xk_hand + L["knopf"][3] - L["knopf"][1] / 2 + 2      # Knopfmitte -> Vorderwand aussen
            luft = kollision(q, ag.kapseln(q, np.zeros(3)), x_front)
            if luft["min"] > 10 and (best is None or abs(q3[2]) < abs(best[1][3])):   # Handgelenk weg vom Anschlag
                best = (r_h, q, x_front, luft)
    if best is None:
        sys.exit("Keine Pose ohne Kollision gefunden")
    # Labyrinth genau auf die echte Roll-Achse setzen (Arm hat 0.88 mm Seitenversatz, IK rundet auf 0.1 Grad)
    a0 = np.array(tuple((hand_in_welt(best[1], 0, None) * Pos(0, 0, 0)).position))
    L["achse_yz"] = (float(a0[1]), float(a0[2]))
    return best


def kollision(q, kaps, x_front):
    """Abstand der Arm-Kapseln (ohne Greifer, der ist abgebaut) zu Tisch und Labyrinth-Kiste, in mm."""
    T, B, H = L["kiste"]
    lo, hi = np.array((x_front - 10, -B / 2 - 10, 0)), np.array((x_front + T + 10, B / 2 + 10, L["podest"] + H))
    out = {}
    for n, (A, Bp, r) in kaps.items():
        if n in ("greifer", "kamera", "sockel"):
            continue
        P = A + np.linspace(0, 1, 30)[:, None] * (Bp - A)
        d_box = np.linalg.norm(np.maximum(np.maximum(lo - P, P - hi), 0), axis=1).min() - r
        d_tisch = P[:, 2].min() - r
        out[n] = round(float(min(d_box, d_tisch)), 1)
    out["min"] = min(out.values())
    return out


# ---------------- Ausgabe ----------------
FARBEN = {"schale_unten": "#e9ecef", "deckel": "#dfe3e8", "servo_": "#2d5fb0", "rolle_": "#c9a24a", "elektronik": "#1f6b3a",
          "finger_": "#e9ecef", "gelenke_": "#2a2e35", "kiste": "#d9b98a", "brett": "#e6cc9f", "rand": "#d9b98a",
          "irrgarten": "#5a3a22", "podest": "#4a4f57", "welle_": "#2b2b2b", "knopf_": "#1c1c1c", "kugel": "#c9ced6", "arm_": "#b4b9c0"}


def farbe(n):
    return next(v for k, v in FARBEN.items() if n.startswith(k))


def alle_teile():
    r_h, q, x_front, luft = aufbau()
    lage = hand_in_welt(q, L["roll"], None)
    hand = {**h.teile(), **finger_teile(h.C)}
    welt = {f"hand_{n}": lage * s for n, s in hand.items()}
    welt.update(labyrinth(x_front))
    return welt, q, r_h, x_front, luft


def check():
    welt, q, r_h, x_front, luft = alle_teile()
    ok = True
    print("Pose (dreh, Schulter, Ellbogen, Handgelenk):", tuple(round(v, 1) for v in q), " Horn bei r =", r_h)
    print("Podest mm:", L["podest"], " Luft Arm-Kapseln zu Kiste/Podest/Tisch mm:", luft)
    ok &= luft["min"] > 3
    # Roll-Achse = Knopfachse?
    lage = hand_in_welt(q, 0, None)
    a0 = np.array(tuple((lage * Pos(0, 0, 0)).position))
    a1 = np.array(tuple((lage * Pos(100, 0, 0)).position))
    kz = L["knopf"][4] + L["podest"]
    achse = (a1 - a0) / np.linalg.norm(a1 - a0)
    fehl_w = math.degrees(math.acos(min(1, abs(achse[0]))))
    fehl_z = abs(a0[2] - welt["knopf_vorne"].center().Z)
    fehl_y = abs(a0[1] - welt["knopf_vorne"].center().Y)
    print(f"Roll-Achse: Winkel zur Knopfachse {fehl_w:.2f} Grad, Versatz hoch {fehl_z:.2f} mm, seitlich {fehl_y:.2f} mm")
    ok &= fehl_w < 1 and fehl_z < 0.2 and fehl_y < 0.2
    # Hand gegen Kiste und Tisch (Volumen), Finger gegen Knopf
    kiste = welt["kiste"]
    for n, s in welt.items():
        if not n.startswith("hand_"):
            continue
        v_k = (s & kiste).volume + ((s & welt["podest"]).volume if "podest" in welt else 0)
        bb = s.bounding_box()
        if v_k > 0.5 or bb.min.Z < 0:
            print("FEHLER", n, "trifft Kiste", round(v_k, 1), "mm3 oder Tisch, z min", round(bb.min.Z, 1))
            ok = False
    knopf = welt["knopf_vorne"]
    for f in ("zeige", "mittel", "ring", "klein", "daumen"):
        v = (welt[f"hand_finger_{f}"] & knopf).volume
        d = welt[f"hand_finger_{f}"].distance_to(knopf)
        print(f"  {f:7s} Spitze am Knopf: Abstand {d:.1f} mm, Ueberschneidung {v:.1f} mm3")
        ok &= v < 0.5 and d < 1.5
    print("alles_ok:", ok)
    return ok


def bild(schnell):
    import studio
    welt, q, *_ = alle_teile()
    parts = [(m, dict(color="#20242a", rough=0.38, metal=0.35)) for m in hk.arm_netze(q)]
    for n, s in welt.items():
        m = hk.netz(s, 0.2)
        st = dict(color=farbe(n.removeprefix("hand_")), rough=0.45)
        if n == "kugel":
            st.update(metal=0.9, rough=0.15)
        parts.append((m, st))
    parts = [(studio.prepare(m), st) for m, st in parts]
    for art, blick, ab, fok, fov in (("gesamt", (-0.55, -0.80, 0.55), 1500, (300, 0, 110), 30),
                                     ("nah", (-0.25, -0.85, 0.35), 560, None, 26)):
        if fok is None:
            fok = tuple((hand_in_welt(q, 0, None) * Pos(100, 0, 0)).position)
        cam = tuple(np.array(fok) + ab * np.array(blick) / np.linalg.norm(blick))
        p = OUT / "bilder" / f"labyrinth_{art}.png"
        studio.render(parts, str(p), cam, focal=fok, fov=fov, n=12 if schnell else 40, size=(1600, 1000),
                      floor="#3a3f47")
        print("Bild:", p)


def drop_overrides(text):
    """Wie nova-cad/tools/solidworks_step.py: Override-Farben raus, sonst zeigt SolidWorks alles grau."""
    pat = re.compile(r"(#\d+) = OVER_RIDING_STYLED_ITEM\([^;]*;\s*")
    ids = set(pat.findall(text))
    text = pat.sub("", text)

    def clean(m):
        refs = [r for r in re.findall(r"#\d+", m.group(2)) if r not in ids]
        return m.group(1) + "(" + ",".join(refs) + ")"
    text = re.sub(r"(MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION\(\s*'[^']*',\s*)\(([^)]*)\)", clean, text)
    if ids & set(re.findall(r"#\d+", text)):
        sys.exit("FEHLER: Verweise auf entfernte Farben uebrig")
    return text


def step():
    welt, q, *_ = alle_teile()
    arm = {f"arm_{n}": Compound(children=[s for s in k if s.bounding_box().diagonal > 12.0])
           for n, k in ag.koerper(q, (0, 0, 0)).items() if n not in ("greifer", "backe")}
    rgb = lambda c: tuple(int(c[i:i + 2], 16) / 255 for i in (1, 3, 5))
    kids = []
    for n, s in {**arm, **welt}.items():
        solids = []
        for i, k in enumerate((Rot(-90, 0, 0) * s).solids()):          # Y oben fuer SolidWorks
            k.color = Color(*rgb(farbe(n.removeprefix("hand_"))))
            k.label = n if len(s.solids()) == 1 else f"{n}_{i + 1}"
            solids.append(k)
        if solids:
            kids.append(solids[0] if len(solids) == 1 else Compound(children=solids, label=n))
    p = OUT / "export" / "Hand_A_Labyrinth_SolidWorks.step"
    export_step(Compound(children=kids, label="Hand_A_Labyrinth"), str(p))
    p.write_text(drop_overrides(p.read_text(encoding="latin-1")), encoding="latin-1", newline="\n")
    print("STEP:", p, len(kids), "Teile")


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "check")
    if wahl in ("check", "alle"):
        ok = check()
        if not ok and wahl == "check":
            sys.exit(1)
    if wahl in ("bild", "alle"):
        bild("--schnell" in sys.argv)
    if wahl in ("step", "alle"):
        step()
