"""Konzept A, Phase 3: Druckdateien (STL je Teil, in Druckrichtung), STEP der ganzen Hand, Stueckliste, Montage.

Aufruf: python hand_a3.py [stl|step|liste|alle]
  stl    -> export/stl/*.stl (jedes Teil auf z 0, mittig, so wie es auf die Druckplatte kommt)
  step   -> export/hand_a_komplett.step (montiert, Y oben fuer SolidWorks)
  liste  -> STUECKLISTE.md (Kaufteile mit Preisen, Druckteile mit Gewicht und Einstellungen, Stiftlaengen, Sehnenlaengen)
Check: hand_a3_check.py. Die Montageanleitung steht in MONTAGE.md (von Hand geschrieben).
"""
import math
import pathlib
import sys

import numpy as np
from build123d import Compound, Pos, Rot, export_step, export_stl

import hand_a as h
import hand_a2 as m

C = m.C2
HIER = pathlib.Path(__file__).parent
STL = HIER / "export" / "stl"
STL_TOL = (0.02, 0.15)                     # Sehne und Winkel der Dreiecke: fein genug fuer Stiftloecher O1.9/O2.2

# Druckrichtung je Teil: Drehung, Stuetzen, Hinweis. Glieder auf der Seite: Stiftloecher stehen senkrecht (rund),
# die Laschen liegen in der Schichtebene und tragen die Stiftkraft in der Ebene statt zwischen den Schichten.
DRUCK = {
    "schale_unten": ((0, 0, 0), "nur unter dem Daumenbock", "Oeffnung nach oben"),
    "deckel": ((180, 0, 0), "nur an der Rundkante R6 (ab Platte)", "Aussenseite auf der Platte"),
    "rolle_": ((0, 0, 0), "keine", "flach, Rille seitlich"),
    "daumen_bock": ((180, 0, 0), "ab Platte unter dem schraegen Bock", "Montageplatte auf der Platte"),
    "glied_": ((90, 0, 0), "nur unter der Zunge (ab Platte)", "auf der Seite, Stiftloecher senkrecht"),
}
EINSTELLUNG = {
    "schale_unten": "0.2 mm, 4 Waende, 25 % Gyroid",
    "deckel": "0.2 mm, 4 Waende, 25 % Gyroid",
    "rolle_": "0.12 mm, 100 %",
    "glied_": "0.12 mm, 3 Waende, 40 % Gyroid",
    "daumen_bock": "0.12 mm, 3 Waende, 40 % Gyroid",
}


def regel(n, tab):
    return next(v for k, v in tab.items() if n.startswith(k))


def druckteile_roh():
    """{name: (Shape gedreht, Verschiebung auf die Platte)}. Glieder in Glied-Koordinaten (nicht gebeugt)."""
    T = m.teile(C, 0.0)
    out = {}
    for n in ("schale_unten", "deckel", "daumen_bock"):
        out[n] = T[n]
    for n, s in T.items():
        if n.startswith("rolle_"):
            out[n] = s
    for f in m.FINGER:
        for i in range(3):
            out[f"glied_{f}_{i}"] = m.glied(C, f, i)
    fertig = {}
    for n, s in out.items():
        s = Rot(*regel(n, DRUCK)[0]) * s
        bb = s.bounding_box()
        fertig[n] = (s, (-(bb.min.X + bb.max.X) / 2, -(bb.min.Y + bb.max.Y) / 2, -bb.min.Z))
    return fertig


def druckteile():
    """{name: Shape in Druckrichtung, auf z 0, mittig}."""
    return {n: Pos(*v) * s for n, (s, v) in druckteile_roh().items()}


def stl():
    STL.mkdir(parents=True, exist_ok=True)
    for alt in STL.glob("*.stl"):
        alt.unlink()
    import pyvista as pv
    for n, (s, v) in druckteile_roh().items():
        # erst exportieren, dann das Netz verschieben: ein verschobenes Shape vernetzt OCC hier mit offenen Kanten (Daumenbock)
        pfad = str(STL / f"{n}.stl")
        export_stl(s, pfad, tolerance=STL_TOL[0], angular_tolerance=STL_TOL[1])
        netz = pv.read(pfad)
        netz.points = netz.points + np.array(v)
        netz.save(pfad, binary=True)
    print("STL:", len(list(STL.glob("*.stl"))), "Dateien in", STL)


def step():
    teile = []
    for n, s in m.teile(C, 0.0).items():
        s = Rot(-90, 0, 0) * s
        s.label = n
        teile.append(s)
    pfad = HIER / "export" / "hand_a_komplett.step"
    export_step(Compound(children=teile), str(pfad))
    print("STEP:", pfad)


# ---------------- Stueckliste ----------------
def stifte():
    """Stiftlaenge je Finger: Breite minus 0.3 je Seite, steckt in beiden Gabel-Laschen. 3 je Finger."""
    return {f: round(m.mass(C, f)[0] - 0.6, 1) for f in m.FINGER}


def sehnen_laenge():
    """Sehne: Rolle bis Gelenk + Fingerlaenge + 2 Wicklungen auf der Rolle + 80 mm zum Knoten und Spannen."""
    rg = (C["rolle"][0] - 3.0) / 2
    out = {}
    for f in m.FINGER:
        P = m.sehnen_pfad(C, f)
        weg = sum(float(np.linalg.norm(b - a)) for a, b in zip(P[:-1], P[1:]))
        out[f] = round(weg + sum(C["glied_l"][f]) + 2 * 2 * math.pi * rg + 80, -1)
    return out


KAUF = [  # (Teil, Menge, Preis gesamt EUR ca., Hinweis)
    ("Servo MG90S (Metallgetriebe)", "5", 16.0, "5er-Set; Schrauben M2 und Wellenschrauben liegen bei"),
    ("ESP32-C3 SuperMini", "1", 4.0, "5 x PWM direkt (LEDC), WLAN/BLE"),
    ("Step-down 12 V -> 5 V, 3 A Dauer (z. B. LM2596-Modul)", "1", 3.0, "passt nicht in die Hand: am Arm-Fuss, 5 V ueber 2 x 0.5 mm2 nach vorne"),
    ("PETG-Filament", "ca. {g} g", None, "20 EUR/kg"),
    ("Silberstahl O2 h9, 500 mm", "1", 4.0, "15 Stifte abtrennen, Laengen siehe unten"),
    ("Dyneema-Schnur 0.8 mm (geflochten, >= 40 kg)", "5 m", 6.0, "Sehnen"),
    ("PTFE-Schlauch 1 x 2 mm (innen x aussen)", "0.3 m", 3.0, "nur Daumen"),
    ("Gummischnur O1 mm", "2 m", 2.0, "Rueckstellung auf dem Fingerruecken"),
    ("Einschmelzmutter M2.5 x 4", "8", 1.0, "6 Deckel, 2 Daumenbock; aus 50er-Set"),
    ("Schraube M2.5 x 6 ISO 7380 (Linsenkopf, flach)", "2", 0.3, "Daumenbock, von innen; Kopf max. 2 mm hoch"),
    ("Schraube M2.5 x 8 Senkkopf / Linsenkopf", "6", 0.5, "Deckel"),
    ("Schraube M3 x 6 ISO 4762", "4", 0.5, "Flansch auf das Roll-Horn (Original-Greiferschrauben gehen auch, Laenge MESSEN)"),
    ("Kabel 2 x 0.5 mm2 (5 V) + 3 Adern fuer Signal, ca. 0.8 m", "1", 3.0, "am Arm entlang, Weg MESSEN"),
    ("Schrumpfschlauch, Kabelbinder", "-", 1.0, ""),
]


def liste():
    T = m.teile(C, 0.0)
    g = m.gewicht(T, C)
    druck = {n: v for n, v in g.items() if n.startswith(m.DRUCK)}
    gesamt_druck = sum(druck.values())
    filament = math.ceil(gesamt_druck * 1.15 / 10) * 10             # + 15 % Stuetzen, Rand, Fehldruck
    z = ["# Stueckliste Hand A (generiert von hand_a3.py, nicht von Hand aendern)", "",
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
          "## Druckteile (PETG)", "", "| Datei | Anzahl | Gewicht g | Druckrichtung | Stuetzen | Einstellung |",
          "|---|---:|---:|---|---|---|"]
    for n, v in druck.items():
        _, stuetz, lage = regel(n, DRUCK)
        z.append(f"| stl/{n}.stl | 1 | {v:.1f} | {lage} | {stuetz} | {regel(n, EINSTELLUNG)} |")
    z += [f"| **Summe** | {len(druck)} | **{gesamt_druck:.0f}** | | | |", "",
          f"Gewicht der fertigen Hand: **{sum(g.values()):.0f} g** (Grenze Arm-Nutzlast 200 g).", "",
          "## Stifte (Silberstahl O2, 3 je Finger)", "", "| Finger | Laenge mm | Anzahl |", "|---|---:|---:|"]
    for f, L in stifte().items():
        z.append(f"| {f} | {L} | 3 |")
    z += ["", "## Sehnen (Dyneema 0.8)", "", "| Finger | Zuschnitt mm |", "|---|---:|"]
    for f, L in sehnen_laenge().items():
        z.append(f"| {f} | {L:.0f} |")
    z += ["", "Gummischnur: je Finger Fingerlaenge + 60 mm.", ""]
    (HIER / "STUECKLISTE.md").write_text("\n".join(z), encoding="utf-8")
    print("Stueckliste:", HIER / "STUECKLISTE.md", f"Kaufteile ca. {summe:.0f} EUR, Druck {gesamt_druck:.0f} g")


if __name__ == "__main__":
    wahl = sys.argv[1] if len(sys.argv) > 1 else "alle"
    for name, fn in (("stl", stl), ("step", step), ("liste", liste)):
        if wahl in (name, "alle"):
            fn()
