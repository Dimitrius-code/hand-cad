"""Check des URDF (ros/hand_b_description). Ohne ROS: liest das XML selbst und rechnet die Kinematik nach. Unter 60 s, Exit 1 bei Fehler.

Prueft: Baum (eine Wurzel, alles erreichbar), Meshes vorhanden und dicht, Mimic-Faktoren, Gelenkgrenzen,
Vorwaertskinematik bei 0/50/100 % gleich wie das CAD (glied_lagen), Gesamtmasse = Gewichtsmodell, Traegheit physikalisch.
Aufruf: python hand_b_urdf_check.py [gegenprobe]
gegenprobe = Mittelgelenk des Zeigefingers 1 mm verschoben, Mimic-Faktor Ring falsch, ein Mesh fehlt, Masse x 1.1 (muss FEHLER geben).
"""
import math
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import pyvista as pv

import hand_a2 as m
import hand_b as b
import hand_b_urdf as u

C = b.CB
URDF = u.PAKET / "urdf" / "hand_b.urdf"


def lesen(gegen=False):
    r = ET.parse(URDF).getroot()
    links = {l.get("name"): l for l in r.findall("link")}
    joints = {j.get("name"): j for j in r.findall("joint")}
    if gegen:
        o = joints["zeige_gelenk_1"].find("origin")
        xyz = [float(v) for v in o.get("xyz").split()]
        o.set("xyz", " ".join(str(v) for v in (xyz[0] + 0.001, xyz[1], xyz[2])))
        joints["ring_gelenk_2"].find("mimic").set("multiplier", "1.0")
        links["klein_1"].find("visual/geometry/mesh").set("filename", "package://hand_b_description/meshes/fehlt.stl")
        ma = links["hand_basis"].find("inertial/mass")
        ma.set("value", str(float(ma.get("value")) * 1.1))
    return links, joints


def ursprung(j):
    o = j.find("origin")
    M = np.eye(4)
    M[:3, :3] = u.rot_rpy(*[float(v) for v in o.get("rpy").split()])
    M[:3, 3] = [float(v) * 1000.0 for v in o.get("xyz").split()]      # mm
    return M


def dreh_y(a):
    M = np.eye(4)
    c, s = math.cos(a), math.sin(a)
    M[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return M


def fk(links, joints, q0):
    """Lage jedes Links in hand_basis (mm). q0: {finger: Winkel Gelenk 0 in rad}; Mimic-Gelenke folgen."""
    q = {}
    for n, j in joints.items():
        mi = j.find("mimic")
        if j.get("type") == "revolute" and mi is None:
            q[n] = q0[n.split("_")[0]]
    for n, j in joints.items():
        mi = j.find("mimic")
        if mi is not None:
            q[n] = float(mi.get("multiplier")) * q[mi.get("joint")] + float(mi.get("offset", "0"))
    kind = {j.find("child").get("link"): j for j in joints.values()}
    T = {}

    def lage(link):
        if link in T:
            return T[link]
        if link not in kind:
            T[link] = np.eye(4)
            return T[link]
        j = kind[link]
        M = lage(j.find("parent").get("link")) @ ursprung(j)
        if j.get("type") == "revolute":
            M = M @ dreh_y(q[j.get("name")])
        T[link] = M
        return M

    for l in links:
        lage(l)
    return T


def pruefen(gegen=False):
    t0 = time.time()
    r, ok = {}, True

    def setze(k, v, gut):
        nonlocal ok
        r[k] = (v, "ok" if gut else "FEHLER")
        ok &= bool(gut)

    links, joints = lesen(gegen)
    # Baum
    kinder = [j.find("child").get("link") for j in joints.values()]
    eltern = {j.find("parent").get("link") for j in joints.values()}
    wurzeln = [l for l in links if l not in kinder]
    fehlt = [l for l in kinder + list(eltern) if l not in links]
    setze("baum_eine_wurzel", f"Wurzel {wurzeln}, {len(links)} Links, {len(joints)} Gelenke",
          wurzeln == ["hand_basis"] and not fehlt and len(set(kinder)) == len(kinder))
    # Meshes
    kaputt = {}
    for l in links.values():
        for g in l.iter("mesh"):
            d = u.PAKET / g.get("filename").replace(f"package://{u.NAME}/", "")
            if not d.exists():
                kaputt[l.get("name")] = "fehlt"
                continue
            n = pv.read(str(d))
            if n.extract_feature_edges(boundary_edges=True, non_manifold_edges=True, feature_edges=False, manifold_edges=False).n_cells:
                kaputt[l.get("name")] = "offen"
    setze("meshes_da_und_dicht", kaputt or "alle", not kaputt)
    # Mimic und Grenzen
    falsch = {}
    for f in m.FINGER:
        bm = m.beuge_max(C, f)
        for i in range(3):
            j = joints[f"{f}_gelenk_{i}"]
            ob = float(j.find("limit").get("upper"))
            if abs(ob - math.radians(bm[i])) > 1e-6 or j.find("axis").get("xyz") != "0 1 0":
                falsch[f"{f}_{i}"] = "Grenze/Achse"
            mi = j.find("mimic")
            if i and (mi is None or mi.get("joint") != f"{f}_gelenk_0" or abs(float(mi.get("multiplier")) - bm[i] / bm[0]) > 1e-6):
                falsch[f"{f}_{i}"] = "Mimic"
    setze("mimic_und_grenzen", falsch or "je Finger 1 Antrieb, 2 Mimic", not falsch)
    # Kinematik gegen CAD
    fehler = 0.0
    for a in (0.0, 0.5, 1.0):
        T = fk(links, joints, {f: math.radians(a * m.beuge_max(C, f)[0]) for f in m.FINGER})
        for f in m.FINGER:
            for i, lo in enumerate(b.glied_lagen(C, f, b.winkel(C, a, f))):
                fehler = max(fehler, float(np.abs(T[f"{f}_{i}"] - u.matrix(lo)).max()))
    setze("kinematik_wie_cad_mm", f"max Abweichung {fehler:.2e} (Grenze 1e-3)", fehler < 1e-3)
    # Masse und Traegheit
    mk, schlecht = 0.0, {}
    for l in links.values():
        it = l.find("inertial")
        if it is None:
            continue
        mk += float(it.find("mass").get("value"))
        a = it.find("inertia").attrib
        I = np.array([[a["ixx"], a["ixy"], a["ixz"]], [a["ixy"], a["iyy"], a["iyz"]], [a["ixz"], a["iyz"], a["izz"]]], float)
        e = np.linalg.eigvalsh(I)
        if e.min() <= 0 or e[0] + e[1] < e[2] * (1 - 1e-6):
            schlecht[l.get("name")] = [f"{x:.2e}" for x in e]
    soll = u.massen(u.cache.laden())[0] / 1000.0
    setze("masse_wie_gewichtsmodell", f"{mk * 1000:.1f} g (Modell {soll * 1000:.1f})", abs(mk - soll) / soll < 0.01)
    setze("traegheit_physikalisch", schlecht or "positiv definit, Dreiecksungleichung", not schlecht)
    r["zeit_s"] = (round(time.time() - t0, 1), "info")
    return ok, r


if __name__ == "__main__":
    gegen = "gegenprobe" in sys.argv
    ok, r = pruefen(gegen)
    for k, (v, s) in r.items():
        print(f"{s:6s} {k:28s} {v}")
    print("alles_ok:", ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if ok != gegen else 1)
