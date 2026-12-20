"""Konzepte einer 5-Finger-Hand fuer den RoArm-M3-Pro, NUR Optik + grobe Zahlen (Gewicht, Laenge, Moment).

Die Hand ersetzt Greiferservo und Backe und sitzt direkt am Roll-Abtrieb des Handgelenks.
Hand-Koordinaten: Ursprung = Mitte Roll-Flansch, +X = entlang der Roll-Achse nach aussen, +Y = Daumenseite, -Z = Handflaeche.
Im Arm-CAD (L-Stellung) liegt der Flansch bei x 229, y 0, z 346 (am Netz gemessen: hier endet "handgelenk", ab hier "greifer").
Lochbild des Roll-Abtriebs ist noch nicht gemessen (MESSEN), der Flansch ist deshalb nur angedeutet.

Aufruf: python hand_konzepte.py [a|b|c|alle] [--schnell]  ->  bilder/konzept_*.png und bilder/vergleich.png
"""
import math
import pathlib
import sys

import numpy as np
from build123d import Box, Cylinder, Sphere, Pos, Rot, Location, Compound, fillet, Axis

NOVA = pathlib.Path(__file__).resolve().parents[1] / "nova-cad"
sys.path[:0] = [str(NOVA / "nova"), str(NOVA)]
import arm_gelenke as ag          # noqa: E402  Vorwaertskinematik aus nova-cad (nur gelesen, nicht geaendert)

OUT = pathlib.Path(__file__).resolve().parent / "bilder"
FLANSCH = (229.0, 0.0, 346.0)     # Roll-Abtrieb im Arm-CAD, gemessen am Netz
POSE, ROLLE = (0, 20, 75, 40), 0.0   # Bildpose (dreh, Schulter, Ellbogen, Handgelenk) und Roll der Hand
SERVO = {"MG90S": (22.8, 12.2, 28.5, 13.4), "SG90": (22.5, 12.0, 27.0, 9.0)}   # L x B x H mm, Gramm (Datenblatt)
PETG = 1.27e-3                    # g/mm3
FUELL = 0.35                      # Anteil Material bei Druck mit Wand + Fuellung (Schaetzung)

# Fingerlaengen je Glied (Grund-, Mittel-, Endglied), etwa 0.8 x Erwachsenenhand
FINGER = {"zeige": (34, 21, 17), "mittel": (37, 24, 18), "ring": (34, 22, 17), "klein": (27, 17, 15), "daumen": (30, 24, 20)}

KONZEPTE = {
    "a": {"name": "A  ANTHRO", "text": "Servos in der Handflaeche, Sehnen, 3 Glieder je Finger",
          "servo": ("MG90S", 5), "farben": ("#e9ecef", "#2a2e35", "#1a1c20", "#c9a24a")},
    "b": {"name": "B  POWER-PACK", "text": "Servos im Antriebsblock am Handgelenk, flache Hand",
          "servo": ("MG90S", 5), "farben": ("#3a3f47", "#ff7a1a", "#15171a", "#ff7a1a")},
    "c": {"name": "C  FLEX", "text": "Fingerglieder mit Filmscharnier (TPU), 3 Servos, am leichtesten",
          "servo": ("SG90", 3), "farben": ("#d9dde2", "#14a3a3", "#1a1c20", "#14a3a3")},
}


def rbox(lx, ly, lz, r):
    """Box mit runden Kanten, zentriert."""
    b = Box(lx, ly, lz)
    return fillet(b.edges(), min(r, min(lx, ly, lz) / 2 - 0.3)) if r > 0 else b


def finger(laengen, d, beugung, flex=False):
    """Finger entlang +X, beugt um Y nach -Z. Liefert (Glieder, Gelenke) als Listen von Shapes."""
    glieder, gelenke = [], []
    loc = Location()
    for i, (L, a) in enumerate(zip(laengen, beugung)):
        loc = loc * Rot(0, a, 0)                                      # + = Richtung Handflaeche (-Z)
        dd = d * (1 - 0.08 * i)
        if flex:
            s = Pos(L / 2, 0, 0) * rbox(L - 3.0, dd, dd * 0.9, 2.5)      # Spalt = Filmscharnier
            gelenke.append(loc * Pos(0, 0, dd * 0.40) * Box(3.4, dd * 0.9, 1.2))
        else:
            s = Pos(L / 2, 0, 0) * Rot(0, 90, 0) * Cylinder(dd / 2, L - dd * 0.55)
            gelenke.append(loc * Rot(90, 0, 0) * Cylinder(dd / 2 + 0.6, dd * 1.04))
        glieder.append(loc * s)
        loc = loc * Pos(L, 0, 0)
    glieder.append(loc * Sphere(d * 0.40) if not flex else loc * Pos(-1, 0, 0) * Sphere(d * 0.42))
    return glieder, gelenke


def hand(k, greifen=0.6):
    """Teile eines Konzepts in Hand-Koordinaten: {rolle: [Shapes]}; rolle = schale, glied, gelenk, flansch, akzent."""
    T = {"schale": [], "glied": [], "gelenk": [], "flansch": [], "akzent": []}
    # Flansch am Roll-Abtrieb (Lochbild MESSEN)
    T["flansch"].append(Pos(3, 0, 0) * Rot(0, 90, 0) * Cylinder(21, 6))
    if k == "a":
        T["flansch"].append(Pos(12, 0, 0) * Rot(0, 90, 0) * Cylinder(17, 12))
        x0, pl, pb, pt, d = 18, 74, 70, 26, 15.0
        T["schale"].append(Pos(x0 + pl / 2, 0, 0) * rbox(pl, pb, pt, 9))
        for i in range(4):                                                    # Knoechel-Kappen auf dem Handruecken
            T["akzent"].append(Pos(x0 + pl - 7, (0.39 - 0.26 * i) * pb, pt / 2 - 3) * Rot(0, 90, 0) * Cylinder(6.5, 8))
    elif k == "b":
        T["schale"].append(Pos(36, 0, 0) * rbox(56, 54, 42, 7))                 # Antriebsblock, 5 Servos in 2 Reihen
        for y in (-27.2, 27.2):
            T["akzent"].append(Pos(36, y, 0) * Box(40, 0.8, 30))
        T["flansch"].append(Pos(70, 0, 0) * Rot(0, 90, 0) * Cylinder(14, 12))  # Kabel-/Sehnendurchgang
        x0, pl, pb, pt, d = 76, 70, 68, 16, 14.0
        T["schale"].append(Pos(x0 + pl / 2, 0, 0) * rbox(pl, pb, pt, 6))
        T["akzent"].append(Pos(x0 + pl / 2, 0, pt / 2) * Box(pl * 0.7, 3, 0.8))
    else:
        T["flansch"].append(Pos(10, 0, 0) * Rot(0, 90, 0) * Cylinder(16, 8))
        x0, pl, pb, pt, d = 14, 68, 64, 22, 14.0
        T["schale"].append(Pos(x0 + pl / 2, 0, 0) * rbox(pl, pb, pt, 10))
        T["akzent"].append(Pos(x0 + pl * 0.55, 0, -pt / 2) * rbox(pl * 0.6, pb * 0.7, 1.6, 0.7))
    flex = k == "c"
    xe = x0 + pl - 2
    for name, y in (("zeige", 0.39), ("mittel", 0.13), ("ring", -0.13), ("klein", -0.39)):
        b = 18 + 22 * greifen + (6 if name == "klein" else 0)
        bg = (b, b * 1.25, b * 0.9)
        spreiz = {"zeige": 4, "mittel": 0, "ring": -4, "klein": -9}[name]
        xs = xe - (6 if name == "klein" else 0)
        g, j = finger(FINGER[name], d, bg, flex)
        lage = Pos(xs, y * pb, 0) * Rot(0, 0, spreiz)
        T["glied"] += [lage * s for s in g]
        T["gelenk"] += [lage * s for s in j]
    # Daumen: an der Daumenseite, nach vorne gedreht und unter die Handflaeche gestellt (opponiert)
    b = 15 + 25 * greifen
    g, j = finger(FINGER["daumen"], d + 1.5, (b, b, b * 0.8), flex)
    lage = Pos(x0 + pl * 0.30, pb / 2 - 2, -pt * 0.15) * Rot(0, 0, 55) * Rot(-55, 0, 0) * Rot(0, 22, 0)
    T["glied"] += [lage * s for s in g]
    T["gelenk"] += [lage * s for s in j]
    return T


def zahlen(k, T):
    """Grobe Zahlen: Gewicht, Laenge, Moment am Roll-Flansch."""
    typ, n = KONZEPTE[k]["servo"]
    alle = [s for r in T.values() for s in r]
    c = Compound(alle)
    bb = c.bounding_box()
    druck = sum(s.volume for s in alle) * PETG * FUELL
    servos = SERVO[typ][3] * n
    sehnen = 6.0
    g = druck + servos + sehnen
    sx = sum(s.volume * s.center().X for s in alle) / sum(s.volume for s in alle)
    # Servos sitzen in der Schale: Schwerpunkt der Servos = Mitte der ersten Schale
    xs = T["schale"][0].center().X
    x_ges = (druck * sx + servos * xs + sehnen * sx) / g
    return {"gewicht_g": round(g), "druck_g": round(druck), "servos": f"{n} x {typ}", "laenge_mm": round(bb.max.X),
            "breite_mm": round(bb.size.Y), "schwerpunkt_mm": round(x_ges), "moment_Nmm": round(g * 9.81e-3 * x_ges)}


# ---------------- Bilder ----------------
def netz(shape, tol=0.25):
    import pyvista as pv
    v, f = shape.tessellate(tol, 0.3)
    v = np.array([(p.X, p.Y, p.Z) for p in v])
    f = np.hstack([[3, *t] for t in f]) if len(f) else np.array([], int)
    return pv.PolyData(v, f)


def pose_trafo(q, rolle=0.0):
    """Hand-Koordinaten -> Welt, wie das Glied 'greifer' in nova-cad/arm_gelenke.netze()."""
    w, p0, p1 = ag.lagen(*q[1:])["greifer"]
    c, s = math.cos(math.radians(q[0])), math.sin(math.radians(q[0]))
    cr, sr = math.cos(math.radians(rolle)), math.sin(math.radians(rolle))

    def f(v):
        v = v @ np.array([[1, 0, 0], [0, cr, sr], [0, -sr, cr]]) + FLANSCH     # Roll um X, dann an den Flansch
        rz = (v[:, (0, 2)] - p0) @ ag.kippen(w).T + p1
        x, y = rz[:, 0], v[:, 1]
        return np.c_[c * x - s * y, s * x + c * y, rz[:, 1]]
    return f


def arm_netze(q):
    """Arm ohne Greifer und Backe, als pyvista-Netze."""
    import pickle
    import pyvista as pv
    A = pickle.loads((NOVA / "export" / "cache_arm" / "arm_v2.pkl").read_bytes())
    c, s, out = math.cos(math.radians(q[0])), math.sin(math.radians(q[0])), []
    quelle = {"fuss": "sockel", "turm": "sockel"}
    for n, g in A.items():
        if n in ("greifer", "backe"):
            continue
        w, p0, p1 = ag.lagen(*q[1:])[quelle.get(n, n)]
        v = np.array(g["netz"].vertices)
        rz = (v[:, (0, 2)] - p0) @ ag.kippen(w).T + p1
        x, y = rz[:, 0], v[:, 1]
        P = np.c_[x, y, rz[:, 1]] if n == "fuss" else np.c_[c * x - s * y, s * x + c * y, rz[:, 1]]
        f = np.asarray(g["netz"].faces)
        out.append(pv.PolyData(P, np.hstack([np.full((len(f), 1), 3), f]).ravel()))
    return out


def bild(k, schnell=False):
    import studio
    OUT.mkdir(exist_ok=True)
    T = hand(k)
    schale, glied, gelenk, akzent = KONZEPTE[k]["farben"]
    stil = {"schale": dict(color=schale, rough=0.42), "glied": dict(color=schale if k != "b" else "#4a5059", rough=0.45),
            "gelenk": dict(color=gelenk if k != "a" else "#2a2e35", rough=0.35, metal=0.2),
            "flansch": dict(color="#1a1c20", rough=0.5, metal=0.3), "akzent": dict(color=akzent, rough=0.35, metal=0.3)}
    if k == "c":
        stil["glied"] = dict(color="#d9dde2", rough=0.5)
        stil["gelenk"] = dict(color="#14a3a3", rough=0.6)
    armstil = dict(color="#20242a", rough=0.38, metal=0.35)
    n = 12 if schnell else 40
    for art, q, rolle, blick, abstand, fov in (
            ("gesamt", POSE, ROLLE, (0.45, 0.85, 0.35), 1250, 24),
            ("nah", POSE, ROLLE, (0.75, 0.6, 0.25), 520, 22)):
        tr = pose_trafo(q, rolle)
        mitte = tr(np.array([[60.0, 0.0, -10.0]]))[0]                        # Handmitte in Welt
        fok = mitte if art == "nah" else (mitte + np.array((40.0, 0.0, 200.0))) / 2
        cam = tuple(np.array(fok) + abstand * np.array(blick) / np.linalg.norm(blick))
        fok = tuple(fok)
        parts = [(m, armstil) for m in arm_netze(q)]
        for rolle_t, shapes in T.items():
            for s in shapes:
                m = netz(s)
                m.points = tr(np.asarray(m.points))
                parts.append((m, stil[rolle_t]))
        parts = [(studio.prepare(m), st) for m, st in parts]
        p = OUT / f"konzept_{k}_{art}.png"
        studio.render(parts, str(p), cam, focal=fok, fov=fov, n=n, size=(1500, 1000))
        print("Bild:", p)


def vergleich():
    from PIL import Image, ImageDraw, ImageFont
    W, H = 1500, 1000
    s = 0.5
    bl = Image.new("RGB", (int(3 * W * s), int(2 * H * s + 230)), "#0b0d10")
    d = ImageDraw.Draw(bl)
    try:
        f1, f2 = ImageFont.truetype("arialbd.ttf", 34), ImageFont.truetype("arial.ttf", 22)
    except OSError:
        f1 = f2 = ImageFont.load_default()
    for i, k in enumerate("abc"):
        for j, art in enumerate(("gesamt", "nah")):
            im = Image.open(OUT / f"konzept_{k}_{art}.png").resize((int(W * s), int(H * s)))
            bl.paste(im, (int(i * W * s), int(j * H * s)))
        z = zahlen(k, hand(k))
        x, y = int(i * W * s) + 24, int(2 * H * s) + 18
        d.text((x, y), KONZEPTE[k]["name"], font=f1, fill="#ffffff")
        d.text((x, y + 46), KONZEPTE[k]["text"], font=f2, fill="#b8bec7")
        d.text((x, y + 82), f"ca. {z['gewicht_g']} g  ({z['servos']})", font=f2, fill="#e8e8e8")
        d.text((x, y + 112), f"Laenge {z['laenge_mm']} mm, Breite {z['breite_mm']} mm", font=f2, fill="#e8e8e8")
        d.text((x, y + 142), f"Moment am Handgelenk ca. {z['moment_Nmm'] / 1000:.2f} Nm", font=f2, fill="#e8e8e8")
    p = OUT / "vergleich.png"
    bl.save(p)
    print("Bild:", p)


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "alle")
    ks = "abc" if wahl == "alle" else wahl
    for k in ks:
        print(k, zahlen(k, hand(k)))
    if "--zahlen" in sys.argv:
        sys.exit(0)
    for k in ks:
        bild(k, "--schnell" in sys.argv)
    if wahl == "alle":
        vergleich()
