"""Konzept C, Phase 1: Finger-Modul (gleich fuer Zeige/Mittel/Ring/Klein, nur Laengen und y verschieden).

Antrieb je Finger: 2 x ES9051 stehend in der Handflaeche (Welle z), Horn dreht in der x-y-Ebene 5 mm ueber der MCP-Achse.
  Stufe MCP: Horn A -> Stange -> Hebel am Grundglied (Ohr an der Seite y -dy).
  Stufe PIP: Horn B -> Stange -> Zwischenhebel lose auf der MCP-Achse (Seite y +dy) -> Parallelogramm-Stange durch das
             Grundglied -> Hebel am Mittelglied. Das Mittelglied steht dadurch absolut im Winkel des Zwischenhebels:
             pip = Zwischenhebel - mcp (Firmware rechnet das um).
Mittel- und Endglied sind ein Teil (Endgelenk fest CC["dip_fest"]). Stifte O2 Stahl, Stangen O1.5 Stahl mit Kugelkoepfen.

Finger-Koordinaten (lokal): Ursprung MCP-Achse, +x Finger gestreckt, +z Handruecken, Drehachse y, Beugen = um +y.
Aufruf: python hand_c1.py [zahlen|bild] [--schnell]
"""
import math
import sys

import numpy as np
from build123d import Axis, Box, Cylinder, Plane, Pos, Rot, Sphere, fillet, mirror

import hand_c as c

C = c.CC
STANGE_D, STIFT_D, OHR_T = 1.5, 2.0, 2.0
HORN_NABE, HORN_B, HORN_T = 3.0, 3.5, 1.5             # Horn: Nabenradius, Armbreite, Dicke (MESSEN)


# ---------------- Gestaenge (numpy) ----------------
def hebel(a, r, delta):
    """Punkt eines Hebels auf der MCP-Achse, Gelenkwinkel a (Grad); bei a = delta zeigt der Hebel nach +z."""
    t = math.radians(a - delta)
    return np.array((r * math.sin(t), 0.0, r * math.cos(t)))


def spiegel(f):
    """-1, wenn das Modul an der Fingerebene gespiegelt eingebaut wird."""
    return -1 if f in C["gestaenge"].get("spiegel", ()) else 1


def versatz(f):
    """Seitlicher Versatz des Servopaars zur Fingerspur (Hand-y, mit Vorzeichen)."""
    return spiegel(f) * C["gestaenge"]["versatz"].get(f, 0.0)


def _servo_y_lokal(f, n):
    dy = C["gestaenge"]["servo_dy"]
    return (-dy if n == "mcp" else dy) + C["gestaenge"]["versatz"].get(f, 0.0)


def servo_y(f, n):
    """y der Servo-Achse relativ zur Fingerspur in Hand-Richtung (n = 'mcp' -> Servo A, 'pip' -> Servo B)."""
    return spiegel(f) * _servo_y_lokal(f, n)


def servo_mitte_x(st):
    """x der Servo-Koerpermitte relativ zur MCP-Achse."""
    s = C["servo"]
    return st["xs"] - st["richtung"] * (s["l"] / 2 - s["welle_x"])


def stufe(f, n):
    """Gestaenge-Stufe eines Fingers mit seitlichem Abstand Servo-Achse -> Hebel-Ebene (dy0)."""
    return {**C["gestaenge"][n], "dy0": _servo_y_lokal(f, n) - (Y_A if n == "mcp" else Y_B)}


# Horn: Welle fest bei (xs, dy0), Arm mit fester Laenge rh in Richtung phi (0 = +x), Kugelkopf auf Hoehe za.
def _phi(a, st):
    """Hornrichtung (rad) fuer Gelenkwinkel a, geschlossen geloest: |Hebelpunkt - Hornpunkt| = l. None = schliesst nicht."""
    d = np.array((st["xs"], st["dy0"], st["za"])) - hebel(a, st["r"], st["delta"])
    k = (st["l"] ** 2 - d @ d - st["rh"] ** 2) / (2 * st["rh"] * math.hypot(d[0], d[1]))
    return None if abs(k) > 1.0 else math.atan2(d[1], d[0]) + st["zweig"] * math.acos(k)


_MITTE = {}


def phi_mitte(st):
    """Hornrichtung (rad) bei Servo-Mittelstellung = Mitte des genutzten Bereichs; None, wenn das Gestaenge nicht ueberall schliesst."""
    key = tuple(sorted((k, v) for k, v in st.items()))
    if key not in _MITTE:
        P = [_phi(a, st) for a in np.linspace(*st["bereich"], 61)]
        if any(p is None for p in P):
            _MITTE[key] = None
        else:
            P = np.unwrap(P)
            _MITTE[key] = float(P.min() + P.max()) / 2
    return _MITTE[key]


def servo_winkel(a, st):
    """Servowinkel (Grad, 0 = Mitte des Bereichs) fuer Gelenkwinkel a; None, wenn die Stange nicht schliesst."""
    p, m = _phi(a, st), phi_mitte(st)
    return None if p is None or m is None else math.degrees((p - m + math.pi) % (2 * math.pi) - math.pi)


def horn(th, st):
    """Kugelkopf am Horn bei Servowinkel th (y relativ zur Hebel-Ebene)."""
    t = phi_mitte(st) + math.radians(th)
    return np.array((st["xs"] + st["rh"] * math.cos(t), st["dy0"] + st["rh"] * math.sin(t), st["za"]))


def stufe_auswerten(st, n=61):
    """Servobereich, Momentverhaeltnis (Gelenk/Servo), kleinster Uebertragungswinkel, groesster Fehler der Stangenlaenge."""
    A = np.linspace(*st["bereich"], n)
    TH = [servo_winkel(a, st) for a in A]
    if any(t is None for t in TH):
        return {"schliesst": False, "monoton": False, "servo": (0, 0), "moment_ratio": (0, 0), "uebertragung_min": 0}
    TH = np.array(TH)
    ratio = np.abs(np.gradient(TH, A))
    uw, fehler = [], 0.0
    for a, t in zip(A, TH):
        p, q = hebel(a, st["r"], st["delta"]), horn(t, st)
        fehler = max(fehler, abs(float(np.linalg.norm(p - q)) - st["l"]))
        s = (p - q) / np.linalg.norm(p - q)
        v = hebel(a + 0.5, st["r"], st["delta"]) - p
        v /= np.linalg.norm(v)
        uw.append(90.0 - math.degrees(math.acos(min(1.0, abs(float(s @ v))))))
    return {"schliesst": fehler < 1e-6, "monoton": bool(np.all(np.diff(TH) * np.sign(TH[-1] - TH[0]) > 0)),
            "l": st["l"], "servo": (round(float(TH.min()), 1), round(float(TH.max()), 1)),
            "moment_ratio": (round(float(ratio.min()), 2), round(float(ratio.max()), 2)), "uebertragung_min": round(min(uw), 1)}


def parallel_winkel(mcp, pip):
    """Winkel zwischen Grundglied und Parallelogramm-Arm (Grad). Gut zwischen 25 und 155 (kein Totpunkt)."""
    return C["gestaenge"]["parallel"]["phi0"] + pip


# ---------------- Teile (build123d, lokal im Fingersystem) ----------------
def _kapsel(l, b, hh, spitze=False):
    k = Box(l, b, hh)
    k = fillet(k.edges().filter_by(Axis.X), hh / 2 - 0.8)
    try:
        k = fillet(k.edges().filter_by(Axis.X, reverse=True), (min(b, hh) / 2 - 1.0) if spitze else 2.0)
    except Exception:
        pass
    return k


def _stift(l):
    return Rot(90, 0, 0) * Cylinder(STIFT_D / 2, l)


def _stange(p, q):
    v = q - p
    l = float(np.linalg.norm(v))
    v = v / l
    gier = math.degrees(math.atan2(v[1], v[0]))
    nick = math.degrees(math.atan2(-v[2], math.hypot(v[0], v[1])))
    s = Rot(0, 0, gier) * Rot(0, nick, 0) * Rot(0, 90, 0) * Cylinder(STANGE_D / 2, l)
    return Pos(*((p + q) / 2)) * s + Pos(*p) * Sphere(1.6) + Pos(*q) * Sphere(1.6)


# Querschnitt (y) des Fingers: Grundglied-Waende +-[SPALT, B/2], im Spalt: Ohr A [-3, -0.5], Zwischenhebel [0.5, 3],
# Mittelglied-Gabel aussen +-[B/2 + 0.3, B/2 + 2.3], Mittelglied-Finne fuer den Parallel-Hebel [0.5, 3].
SPALT, Y_A, Y_B, T_IN, STEG = 4.0, -1.75, 1.75, 2.5, 1.8


def _yband(y0, y1, k):
    """Schnitt eines Koerpers mit dem y-Band [y0, y1]."""
    return k & Pos(0, (y0 + y1) / 2, 0) * Box(400, y1 - y0, 400)


def _arm(r, winkel, y, t=T_IN, breit=4.0):
    """Hebel von der Achse bis r (+2 Rand), unter winkel (wie hebel(): bei a=delta nach +z)."""
    return Pos(0, y, 0) * Rot(0, -winkel, 0) * Pos(0, 0, r / 2) * Box(breit, t, r + 4.0)


_STARR = {}


def _starr(f):
    """Starre Teile eines Fingers im eigenen Gelenksystem (einmal gebaut, je Stellung nur bewegt)."""
    if f in _STARR:
        return _STARR[f]
    g = C["gestaenge"]
    L = C["finger"][f][2]
    b, hh, dy = C["breite"], C["hoehe"], g["servo_dy"]
    r_auge = hh / 2
    T = {}
    # --- Grundglied: U-Profil (Waende + Stege oben/unten), Augen an MCP und PIP, Spalt in der Mitte
    pg = Pos(L[0] / 2, 0, 0) * Box(L[0], b, hh)
    pg = fillet(pg.edges().filter_by(Axis.X), r_auge - 0.6)
    for x in (0.0, L[0]):
        pg += Pos(x, 0, 0) * Rot(90, 0, 0) * Cylinder(r_auge, b)
    pg -= Pos(L[0] / 2, 0, 0) * Box(L[0] + 40, 2 * SPALT, hh - 2 * STEG)             # Kanal fuer die Parallel-Stange
    for x in (0.0, L[0]):
        pg -= Pos(x, 0, 0) * Box(2 * r_auge + 10, 2 * SPALT, 3 * hh)                  # an den Gelenken ganz offen
    pg += _yband(-3.0, -0.5, Rot(90, 0, 0) * Cylinder(3.5, 20)) + _arm(g["mcp"]["r"], g["mcp"]["delta"], Y_A)   # Ohr A
    pg += Pos(0, (-SPALT - 3.0) / 2, 0) * Rot(90, 0, 0) * Cylinder(3.5, SPALT - 3.0 + 0.4)          # Ohr A an die Wand
    pg -= _stift(b + 10)
    pg -= Pos(L[0], 0, 0) * _stift(b + 10)
    pg -= freischnitt_a(f)
    T["grundglied"] = pg
    # --- Mittel+Endglied (ein Teil): Gabel aussen um das Grundglied-Auge, Finne im Spalt fuer den Parallel-Hebel
    x_frei = r_auge + 1.0                                                              # Koerper beginnt hinter dem Auge
    mg = Pos((x_frei + L[1] + 2.0) / 2, 0, 0) * _kapsel(L[1] + 2.0 - x_frei, b, hh - 0.6)
    mg += Pos(L[1], 0, 0) * Rot(0, C["dip_fest"], 0) * Pos(L[2] / 2, 0, 0) * _kapsel(L[2] + 2.0, b - 1.4, hh - 1.6, spitze=True)
    for s_ in (-1, 1):
        platte = Pos(0, s_ * (b / 2 + 1.3), 0) * Rot(90, 0, 0) * Cylinder(r_auge, 2.0)
        platte += Pos((x_frei + 7.0) / 2, s_ * (b / 2 + 1.3), 0) * Box(x_frei + 7.0, 2.0, hh - 0.6)
        platte += Pos(x_frei + 4.5, s_ * (b / 2 - 0.2), 0) * Box(5.0, 2.4, hh - 3.6)              # Steg Gabel -> Koerper (ueber den 0.3-Spalt)
        mg += platte
    mg += _yband(0.5, 3.0, Rot(90, 0, 0) * Cylinder(3.5, 20)) + _arm(g["parallel"]["r"], g["parallel"]["phi0"], Y_B)
    mg += Pos(x_frei / 2 + 1.0, Y_B, 0) * Box(x_frei + 2.0, T_IN, 5.0)              # Finne an den Koerper
    mg -= _stift(b + 10)
    T["mittelglied"] = mg
    # --- Zwischenhebel lose auf dem MCP-Stift (im Spalt): Arm zur Servo-Stange B + Parallel-Arm
    zh = _yband(0.5, 3.0, Rot(90, 0, 0) * Cylinder(3.5, 20))
    zh += _arm(g["pip"]["r"], g["pip"]["delta"], Y_B) + _arm(g["parallel"]["r"], g["parallel"]["phi0"], Y_B)
    zh -= _stift(b + 10)
    T["zwischenhebel"] = zh
    _STARR[f] = T
    return T


def modul(f, mcp, pip, kern=False):
    """Alle Teile eines Fingers im lokalen System bei (mcp, pip) in Grad. kern=True: Stangen ohne Kugelkoepfe
    (fuer die Kollisionspruefung; die Koepfe sitzen absichtlich in ihren Hebeln)."""
    g = C["gestaenge"]
    L = C["finger"][f][2]
    b, hh, dy = C["breite"], C["hoehe"], g["servo_dy"]
    r_auge = hh / 2
    T0 = _starr(f)
    pip_p = c._ry(math.radians(mcp)) @ np.array((L[0], 0, 0))
    a_abs = mcp + pip
    T = {"grundglied": Rot(0, mcp, 0) * T0["grundglied"],
         "mittelglied": Pos(*pip_p) * Rot(0, a_abs, 0) * T0["mittelglied"],
         "zwischenhebel": Rot(0, a_abs, 0) * T0["zwischenhebel"]}
    # --- Stangen (Horn y = +-dy, Hebel im Spalt y = Y_A / Y_B)
    sa, sb = stufe(f, "mcp"), stufe(f, "pip")
    th_a = servo_winkel(mcp, sa)
    th_b = servo_winkel(a_abs, sb)
    pa = hebel(mcp, g["mcp"]["r"], g["mcp"]["delta"]) + (0, Y_A, 0)
    qa = horn(th_a, sa) + (0, Y_A, 0)
    pb = hebel(a_abs, g["pip"]["r"], g["pip"]["delta"]) + (0, Y_B, 0)
    qb = horn(th_b, sb) + (0, Y_B, 0)
    pp0 = hebel(a_abs, g["parallel"]["r"], g["parallel"]["phi0"]) + (0, Y_B, 0)
    for n, p, q in (("stange_a", qa, pa), ("stange_b", qb, pb), ("stange_parallel", pp0, pp0 + pip_p)):
        T[n] = _stange_kern(p, q) if kern else _stange(p, q)
    # --- Servos (Koerper + Dom bis unter das Horn, wie hand_c2.servos) + Horn (Nabe, Arm mit fester Laenge, Bolzen zum Kugelkopf)
    s = C["servo"]
    for n, st, th, sy, yh in (("a", sa, th_a, _servo_y_lokal(f, "mcp"), Y_A), ("b", sb, th_b, _servo_y_lokal(f, "pip"), Y_B)):
        unten = st["zh"] - s["h_welle"]
        oben = unten + s["h_koerper"]
        T[f"servo_{n}"] = Pos(servo_mitte_x(st), sy, (unten + oben) / 2) * Box(s["l"], s["b"], s["h_koerper"]) + \
            Pos(st["xs"], sy, (oben + st["zh"] - 0.8) / 2) * Cylinder(3.0, st["zh"] - 0.8 - oben)
        if kern:                                                                      # Kugelkopf am Horn einzeln (nur fuer die Pruefung)
            T[f"kopf_{n}"] = Pos(*(horn(th, st) + (0, yh, 0))) * Sphere(1.6)
        T[f"horn_{n}"] = _horn_teil(st, (st["xs"], sy), horn(th, st) + (0, yh, 0))
    if spiegel(f) < 0:
        T = {n: mirror(x, about=Plane.XZ) for n, x in T.items()}
    return T


def _horn_teil(st, achse, kopf):
    x, y = achse
    w = math.degrees(math.atan2(kopf[1] - y, kopf[0] - x))
    k = Cylinder(HORN_NABE, HORN_T) + Rot(0, 0, w) * Pos(st["rh"] / 2, 0, 0) * Box(st["rh"], HORN_B, HORN_T)
    k += Rot(0, 0, w) * Pos(st["rh"], 0, 0) * Cylinder(HORN_B / 2, HORN_T)
    return Pos(x, y, st["zh"]) * k + Pos(kopf[0], kopf[1], (st["zh"] + st["za"]) / 2) * Cylinder(0.8, abs(st["za"] - st["zh"]))


_FREI = {}


def freischnitt_a(f="zeige"):
    """Bahn der Stange A (+0.6 mm Luft) ueber den ganzen MCP-Bereich, im Grundglied-System (einmal je Finger gerechnet)."""
    if f not in _FREI:
        g = stufe(f, "mcp")
        k = None
        for m in np.linspace(*g["bereich"], 25):
            p = hebel(m, g["r"], g["delta"]) + (0, Y_A, 0)
            q = horn(servo_winkel(m, g), g) + (0, Y_A, 0)
            u = (p - q) / np.linalg.norm(p - q)
            z = _zyl(q, p - 3.0 * u, STANGE_D / 2 + 0.6)
            z = Rot(0, -m, 0) * z
            k = z if k is None else k + z
        _FREI[f] = k
    return _FREI[f]


def _zyl(p, q, r):
    v = q - p
    l = float(np.linalg.norm(v))
    v = v / l
    gier = math.degrees(math.atan2(v[1], v[0]))
    nick = math.degrees(math.atan2(-v[2], math.hypot(v[0], v[1])))
    return Pos(*((p + q) / 2)) * Rot(0, 0, gier) * Rot(0, nick, 0) * Rot(0, 90, 0) * Cylinder(r, l)


def _stange_kern(p, q, weg=2.2):
    v = q - p
    l = float(np.linalg.norm(v))
    u = v / l
    return _stange(p + weg * u, q - weg * u) - Pos(*(p + weg * u)) * Sphere(1.7) - Pos(*(q - weg * u)) * Sphere(1.7)


def finger_lage(f):
    """Lokales Fingersystem -> Hand: verschieben auf (x_mcp, y_f, mcp_z)."""
    y, x, _ = C["finger"][f]
    return Pos(x, y, C["mcp_z"])


# ---------------- Kollision (OCC, wenige Stellungen) ----------------
PAARE_FREI = [("grundglied", "servo_a"), ("grundglied", "servo_b"), ("mittelglied", "servo_a"), ("mittelglied", "servo_b"),
              ("mittelglied", "grundglied"), ("zwischenhebel", "grundglied"), ("zwischenhebel", "mittelglied"),
              ("stange_a", "grundglied"), ("stange_a", "zwischenhebel"), ("stange_a", "servo_b"), ("stange_a", "mittelglied"),
              ("stange_b", "grundglied"), ("stange_b", "servo_a"), ("stange_b", "mittelglied"), ("stange_a", "stange_b"),
              ("stange_parallel", "grundglied"), ("stange_parallel", "stange_a"), ("stange_parallel", "zwischenhebel"),
              ("stange_parallel", "stange_b"),
              ("horn_a", "horn_b"), ("horn_a", "servo_b"), ("horn_b", "servo_a"), ("horn_a", "stange_b"), ("horn_b", "stange_a"),
              ("horn_a", "stange_a"), ("horn_b", "stange_b"), ("stange_a", "servo_a"), ("stange_b", "servo_b"),
              ("horn_a", "grundglied"), ("horn_b", "grundglied"), ("horn_a", "zwischenhebel"), ("horn_b", "zwischenhebel"),
              ("kopf_a", "servo_a"), ("kopf_a", "servo_b"), ("kopf_a", "horn_b"), ("kopf_a", "stange_b"), ("kopf_a", "kopf_b"),
              ("kopf_a", "grundglied"), ("kopf_b", "servo_b"), ("kopf_b", "servo_a"), ("kopf_b", "horn_a"), ("kopf_b", "stange_a"),
              ("kopf_b", "grundglied"), ("kopf_b", "zwischenhebel")]


def kollisionen(f="zeige", stellungen=None, schnitt=None):
    stellungen = stellungen or [(m, p) for m in (-10.0, 30.0, 70.0, 110.0) for p in (0.0, 50.0, 110.0) if m + p <= 130.0]
    out = {}
    for m, p in stellungen:
        T = modul(f, m, p, kern=True)
        for a, b in PAARE_FREI:
            v = schnitt(T[a], T[b])
            if v > 0.05:
                out[f"{int(m)}/{int(p)} {a}/{b}"] = round(v, 2)
    return out


def zahlen():
    g = C["gestaenge"]
    for n in ("mcp", "pip"):
        for f in c.FINGER4:
            print(n, f, stufe_auswerten(stufe(f, n)))
    pw = [parallel_winkel(m, p) for m in (-10, 110) for p in (0, 110)]
    print("Parallelogramm-Winkel", min(pw), max(pw))


# ---------------- Bild ----------------
def stil(n):
    if n.startswith(("stange", "horn")):
        return dict(color="#c8ccd2", rough=0.25, metal=0.9)
    if n.startswith("servo"):
        return dict(color="#2b4a7a", rough=0.5)
    if n == "zwischenhebel":
        return dict(color="#ff7a1a", rough=0.3, metal=0.3)
    return dict(color="#17191d", rough=0.38, metal=0.1)


def bild(schnell=False):
    import hand_konzepte as hk
    import studio
    n = 12 if schnell else 40
    szene = []
    posen = ((0.0, 0.0), (45.0, 60.0), (95.0, 30.0))                  # gestreckt, Greifen, Stehen
    for i, (m, p) in enumerate(posen):
        for k, x in modul("zeige", m, p).items():
            mm = hk.netz(Pos(150.0 * i, 0, 75.0) * x, 0.08)                # Boden des Studios liegt bei z = 0
            szene.append((studio.prepare(mm), stil(k)))
    fok = (150.0, 0.0, 62.0)
    rich = np.array((-0.15, 1.0, 0.35))
    studio.render(szene, str(hk.OUT / "c1_finger.png"), tuple(np.array(fok) + 390 * rich / np.linalg.norm(rich)), focal=fok, fov=34,
                  n=n, size=(1600, 900))
    print("Bild:", hk.OUT / "c1_finger.png")


if __name__ == "__main__":
    wahl = next((a for a in sys.argv[1:] if not a.startswith("-")), "zahlen")
    if wahl == "zahlen":
        zahlen()
    else:
        bild("--schnell" in sys.argv)
