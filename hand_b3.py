"""Konzept B (schlank): Druckdateien, STEP, Stueckliste. Liest das Modell aus dem Cache (hand_b_cache.py).

Aufruf: python hand_b3.py [stl|step|liste|alle]
  stl    -> export/stl_b/*.stl (jedes Teil auf z 0, mittig, in Druckrichtung)
  step   -> export/hand_b_komplett.step (montiert, Y oben fuer SolidWorks)
  liste  -> STUECKLISTE_B.md
Check der STL: hand_b3_check.py. Montage: MONTAGE_B.md (von Hand).
"""
import math
import pathlib
import sys

import numpy as np
from build123d import Compound, Pos, Rot, export_step, export_stl

import hand_a2 as m
import hand_a3 as a3
import hand_b as b
import hand_b_cache as cache
import hand_b_check as chk
from hand_a2_check import Ergebnis

C = b.CB
HIER = pathlib.Path(__file__).parent
STL = HIER / "export" / "stl_b"
STL_TOL = (0.01, 0.1)                      # feiner als Phase 3: Deckel und Ballen sind gross und rund (Volumen sonst 1.7 % zu klein)

# Drehung, Stuetzen, Lage. Glieder auf der Seite wie in Phase 3 (Stiftloecher senkrecht, Laschen in der Schichtebene).
DRUCK = {
    "schale_unten": ((0, 0, 0), "ab Platte unter der Knoechel-Kappe", "Oeffnung nach oben, Haken stehen nach oben"),
    "deckel": ((0, 0, 0), "innen unter der Deckelflaeche (Baumstuetzen)", "Rand auf der Platte, Kuppel oben"),
    "daumen_bock": ((180, 0, 0), "ab Platte unter dem schraegen Bock", "flache Seite (an der Handflaeche) auf der Platte"),
    "akzent_streifen": ((0, 0, 0), "unter dem Bogen", "wie eingebaut"),
    "akzent_ring": ((0, 90, 0), "keine", "stehend"),
    "rolle_": ((90, 0, 0), "keine", "flach, Rille seitlich"),
    "pad_": ((180, 0, 0), "keine", "flache Seite (zum Sensor) auf der Platte"),
    "glied_": ((90, 0, 0), "nur unter der Zunge (ab Platte)", "auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt"),
}
EINSTELLUNG = {
    "schale_unten": "PETG weiss, 0.2 mm, 4 Waende, 25 % Gyroid",
    "deckel": "PETG weiss, 0.2 mm, 4 Waende, 25 % Gyroid",
    "daumen_bock": "PETG weiss, 0.12 mm, 3 Waende, 40 % Gyroid",
    "akzent_": "PETG orange, 0.12 mm, 100 %",
    "rolle_": "PETG, 0.12 mm, 100 %",
    "glied_": "PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid",
    "pad_": "TPU 95A schwarz, 0.12 mm, 100 %, langsam (20 mm/s)",
}


def druckteile_roh():
    """{name: (Shape gedreht, Verschiebung auf die Platte)}."""
    G = cache.laden()
    out = {n: G[n] for n in ("schale_unten", "deckel", "daumen_bock", "akzent_streifen", "akzent_ring")}
    out.update({n: x for n, x in G.items() if n.startswith("rolle_")})
    for f in m.FINGER:
        for i in range(3):
            out[f"glied_{f}_{i}"] = G[f"g_{f}_{i}"]
    for f in C["sensor_finger"]:
        out[f"pad_{f}"] = G[f"p_{f}"]
    fertig = {}
    for n, s in out.items():
        if n.startswith("glied_"):                                     # Glied ist verjuengt: groesste -Y-Flaeche exakt nach unten
            from build123d import GeomType
            fl = min((f for f in s.faces() if f.geom_type == GeomType.PLANE and f.normal_at(f.center()).Y < -0.99 and f.area > 20),
                     key=lambda f: f.center().Y)                           # aeusserste Seitenflaeche, nicht die Gabel-Innenseite
            nv = fl.normal_at(fl.center())
            s = Rot(0, 0, -math.degrees(math.atan2(nv.X, -nv.Y))) * s
        s = Rot(*a3.regel(n, DRUCK)[0]) * s
        bb = s.bounding_box()
        fertig[n] = (s, (-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z))
    return fertig


def druckteile():
    return {n: Pos(*v) * s for n, (s, v) in druckteile_roh().items()}


def stl():
    import pyvista as pv
    STL.mkdir(parents=True, exist_ok=True)
    for alt in STL.glob("*.stl"):
        alt.unlink()
    for n, (s, v) in druckteile_roh().items():
        pfad = str(STL / f"{n}.stl")                                     # erst exportieren, dann Netz verschieben (Phase 3)
        for k in (1.0, 0.8, 1.2, 0.6):                                  # selten ein Mikro-Splitter (3 um) in der Vernetzung: dann feiner/grober neu
            export_stl(s, pfad, tolerance=STL_TOL[0] * k, angular_tolerance=STL_TOL[1])
            netz = pv.read(pfad)
            if not netz.extract_feature_edges(boundary_edges=True, non_manifold_edges=True, feature_edges=False,
                                              manifold_edges=False).n_cells:
                break
        netz.points = netz.points + np.array(v)
        netz.save(pfad, binary=True)
    print("STL:", len(list(STL.glob("*.stl"))), "Dateien in", STL)


def step():
    G = cache.laden()
    teile = []
    for n, x in G.items():
        if n.startswith(("g_", "p_")):                                   # Glieder und Pads kommen gleich in Einbaulage
            continue
        s = Rot(-90, 0, 0) * x
        s.label = n
        teile.append(s)
    for n, x in cache.finger_alle(C, G, 0.0).items():
        s = Rot(-90, 0, 0) * x
        s.label = n
        teile.append(s)
    pfad = HIER / "export" / "hand_b_komplett.step"
    export_step(Compound(children=teile), str(pfad))
    print("STEP:", pfad)


def stifte():
    """Stift je Gelenk: Gelenkbreite minus 0.6 Spiel minus die geschlossene Haut (Stift von einer Seite eingepresst)."""
    return {f: [round(w - C["stift_haut"] - 0.6, 1) for w in C["breiten"][f][:3]] for f in m.FINGER}


def sehnen_laenge():
    rg = C["rolle"][0] / 2 - 1.5
    out = {}
    for f in m.FINGER:
        P = b.sehnen_pfad(C, f)
        weg = sum(float(np.linalg.norm(q - p)) for p, q in zip(P[:-1], P[1:]))
        out[f] = round(weg + sum(C["glied_l"][f]) + 2 * 2 * math.pi * rg + 80, -1)
    return out


KAUF = [
    ("Servo MG90S (Metallgetriebe)", "5", 16.0, "5er-Set. Befestigungslaschen abschneiden (Servos liegen flach in Taschen)"),
    ("ESP32-C3 SuperMini", "1", 4.0, "5 x PWM direkt (LEDC), WLAN/BLE"),
    ("Step-down 12 V -> 5 V, 3 A (z. B. LM2596-Modul)", "1", 3.0, "am Arm-Fuss, 5 V ueber 2 x 0.5 mm2 nach vorne"),
    ("PETG weiss / schwarz / orange", "ca. {g} g", None, "20 EUR/kg; orange nur ca. 3 g"),
    ("Silberstahl O2 h9, 500 mm", "1", 4.0, "15 Stifte abtrennen, Laengen siehe unten"),
    ("Dyneema-Schnur 0.8 mm (geflochten, >= 40 kg)", "5 m", 6.0, "Sehnen"),
    ("PTFE-Schlauch 1 x 2 mm", "0.3 m", 3.0, "nur Daumen"),
    ("Gummischnur O1 mm", "2 m", 2.0, "Rueckstellung auf dem Fingerruecken"),
    ("Kraftsensor FSR 400 (rund, Kopf O7.6)", "2", 12.0, "Zeige- und Daumenkuppe; Fahnenlaenge MESSEN, ggf. kuerzen"),
    ("Widerstand 10 k + 20 k (0805 oder 1/8 W)", "je 5", 0.5, "Spannungsteiler fuer die 5 Servo-Potis (5 V -> 3.3 V)"),
    ("Widerstand 1 k + Kondensator 100 nF", "je 2", 0.3, "RC-Messung der 2 FSR an Digital-Pins"),
    ("Silikonlitze 0.08 mm2 (28 AWG), 2 Farben", "3 m", 3.0, "Poti-Abgriffe und Sensordraehte"),
    ("Einschmelzmutter M2.5 x 4", "5", 1.0, "3 Deckel, 2 Ballen; aus 50er-Set"),
    ("Schraube M2.5 x 8 ISO 7380 (Linsenkopf)", "3", 0.3, "Deckel, Kopf versenkt"),
    ("Schraube M2.5 x 6 ISO 4762 (Zylinderkopf, Inbus)", "2", 0.3, "Ballen, von unten durch den Tunnel"),
    ("Schraube M3 x 6 ISO 4762", "4", 0.5, "Flansch auf das Roll-Horn (Laenge MESSEN)"),
    ("Kabel 2 x 0.5 mm2 + 3 Adern, ca. 0.8 m", "1", 3.0, "am Arm entlang, Weg MESSEN"),
    ("TPU-Filament 95A", "ca. 5 g", 1.0, "2 Sensor-Pads (im Modell), Rest fuer Reibbelaege"),
    ("Schrumpfschlauch, Kabelbinder", "-", 1.0, ""),
]


def liste():
    G = cache.laden()
    E = Ergebnis()
    chk.gewicht(C, G, E)
    T = {n: x for n, x in G.items() if not n.startswith(("g_", "p_"))}
    for f in C["sensor_finger"]:
        T[f"pad_{f}"] = G[f"p_{f}"]
    for f in m.FINGER:
        for i in range(3):
            T[f"glied_{f}_{i}"] = G[f"g_{f}_{i}"]
    g_druck = {}
    for n, x in T.items():
        if n.startswith(tuple(k for k in DRUCK)):
            if n.startswith("pad_"):
                g_druck[n] = x.volume * C["tpu"]
                continue
            fuell = C["fuell"] if n in ("schale_unten", "deckel") else C["fuell_glied"]
            g_druck[n] = x.volume * C["petg"] * fuell
    gesamt_druck = sum(g_druck.values())
    filament = math.ceil(gesamt_druck * 1.25 / 10) * 10                 # + 25 % Stuetzen (Kappe, Deckel innen), Rand, Fehldruck
    z = ["# Stueckliste Hand B, schlank (generiert von hand_b3.py, nicht von Hand aendern)", "",
         "Preise sind Richtwerte (Online-Shops Dez. 2026, nicht einzeln geprueft).", "",
         "## Kaufteile", "", "| Teil | Menge | ca. EUR | Hinweis |", "|---|---|---:|---|"]
    summe = 0.0
    for teil, menge, preis, hinweis in KAUF:
        if preis is None:
            preis = filament * 0.02
            menge = menge.format(g=filament)
        summe += preis
        z.append(f"| {teil} | {menge} | {preis:.2f} | {hinweis} |")
    z += [f"| **Summe** | | **{summe:.0f}** | |", "",
          "## Druckteile", "", "| Datei | Gewicht g | Druckrichtung | Stuetzen | Einstellung |", "|---|---:|---|---|---|"]
    for n, v in g_druck.items():
        _, stuetz, lage = a3.regel(n, DRUCK)
        z.append(f"| stl_b/{n}.stl | {v:.1f} | {lage} | {stuetz} | {a3.regel(n, EINSTELLUNG)} |")
    z += [f"| **Summe {len(g_druck)} Teile** | **{gesamt_druck:.0f}** | | | |", "",
          f"Gewicht der fertigen Hand: **{E.r['gewicht_g'][0]}**. Arm-Nutzlast laut Waveshare 200 g bei 0.5 m;",
          "mit der Hand bleiben ausgestreckt grob 100-140 g fuer Gegenstaende (Schaetzung, am Arm MESSEN).", "",
          "## Stifte (Silberstahl O2), je Finger Grund-, Mittel-, Endgelenk", "", "| Finger | Laengen mm |", "|---|---|"]
    for f, L in stifte().items():
        z.append(f"| {f} | {' / '.join(str(x) for x in L)} |")
    z += ["", "## Sehnen (Dyneema 0.8)", "", "| Finger | Zuschnitt mm |", "|---|---:|"]
    for f, L in sehnen_laenge().items():
        z.append(f"| {f} | {L:.0f} |")
    z += ["", "Gummischnur: je Finger Fingerlaenge + 60 mm.", ""]
    (HIER / "STUECKLISTE_B.md").write_text("\n".join(z), encoding="utf-8")
    print("Stueckliste:", HIER / "STUECKLISTE_B.md", f"Kaufteile ca. {summe:.0f} EUR, Druck {gesamt_druck:.0f} g, {E.r['gewicht_g'][0]}")


if __name__ == "__main__":
    wahl = sys.argv[1] if len(sys.argv) > 1 else "alle"
    for name, fn in (("stl", stl), ("step", step), ("liste", liste)):
        if wahl in (name, "alle"):
            fn()
