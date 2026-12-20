"""Check Druckdateien Konzept B. Liest die STL aus export/stl_b, vergleicht mit dem CAD (Cache). Unter 60 s, Exit 1 bei Fehler.

Aufruf: python hand_b3_check.py [gegenprobe]
gegenprobe = Druckbett 60 x 60 x 60 und eine STL mit herausgeschnittenen Dreiecken (muss beides FEHLER geben).
"""
import sys
import time

import numpy as np
import pyvista as pv

import hand_a3 as a3
import hand_b3 as b3

BETT = (220.0, 220.0, 250.0)           # typischer 220er-Drucker (Ender 3, Prusa MK3/MK4, Bambu A1 mini: 180!) - MESSEN
UEBERHANG_OHNE_STUETZEN = 25.0         # mm2 Flaechen steiler als 45 Grad nach unten, darunter: kleine Bruecken, druckbar


def volumen_genau(x):
    """CAD-Volumen mit enger Integration (Shape.volume ist bei BSpline-Flaechen bis 3 % daneben, z. B. Akzentstreifen)."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(x.wrapped, p, 1e-7, False, False)
    return p.Mass()


def pruefen(bett=BETT, kaputt=False):
    t0 = time.time()
    r, ok = {}, True

    def setze(k, v, gut):
        nonlocal ok
        r[k] = (v, "ok" if gut else "FEHLER")
        ok &= bool(gut)

    cad = b3.druckteile()
    dateien = sorted(b3.STL.glob("*.stl"))
    setze("anzahl_stl", f"{len(dateien)} Dateien, CAD {len(cad)} Druckteile",
          len(dateien) == len(cad) and {d.stem for d in dateien} == set(cad))
    offen, vol, gross, kontakt, ueber = {}, {}, {}, {}, {}
    for d in dateien:
        n = d.stem
        mesh = pv.read(str(d))
        if kaputt and n == "glied_zeige_1":
            mesh = mesh.extract_cells(np.arange(10, mesh.n_cells)).extract_surface()
        rand = mesh.extract_feature_edges(boundary_edges=True, non_manifold_edges=True, feature_edges=False,
                                          manifold_edges=False).n_cells
        if rand:
            offen[n] = rand
        v_cad = volumen_genau(cad[n])
        if abs(abs(mesh.volume) - v_cad) / v_cad > 0.01:
            vol[n] = f"{abs(mesh.volume):.0f} statt {v_cad:.0f}"
        lo, hi = np.array(mesh.bounds[0::2]), np.array(mesh.bounds[1::2])
        if abs(lo[2]) > 0.01 or np.any(hi - lo > np.array(bett)):
            gross[n] = tuple(np.round(hi - lo, 1))
        # Auflage: Dreiecke auf z 0 mit Normale nach unten; Ueberhang: steiler als 45 Grad nach unten, nicht auf der Platte
        mesh = mesh.compute_normals(cell_normals=True, point_normals=False, auto_orient_normals=True)
        nz = mesh.cell_data["Normals"][:, 2]
        zc = mesh.cell_centers().points[:, 2]
        fl = mesh.compute_cell_sizes(length=False, volume=False).cell_data["Area"]
        kontakt[n] = round(float(fl[(nz < -0.99) & (zc < 0.01)].sum()))
        ue = float(fl[(nz < -0.707) & (zc > 0.3)].sum())
        if a3.regel(n, b3.DRUCK)[1] == "keine" and ue > UEBERHANG_OHNE_STUETZEN:
            ueber[n] = round(ue, 1)
    setze("dicht_und_mannigfaltig", offen or "alle", not offen)
    setze("volumen_wie_cad_1%", vol or "alle", not vol)
    setze(f"auf_platte_und_passt_{bett[0]:.0f}x{bett[1]:.0f}x{bett[2]:.0f}", gross or "alle", not gross)
    klein = {n: v for n, v in kontakt.items() if v < 30}
    setze("auflage_min_30mm2", klein or f"min {min(kontakt.values())} mm2 ({min(kontakt, key=kontakt.get)})", not klein)
    setze("ohne_stuetzen_ueberhang_mm2", ueber or f"<= {UEBERHANG_OHNE_STUETZEN} bei Rollen und Ring", not ueber)
    # Stiftlaenge: steckt in der Press-Lasche (mind. 3/4 Laschendicke) und ragt nicht durch die geschlossene Haut
    C = b3.C
    falsch = {}
    for f, Ls in b3.stifte().items():
        for w, L in zip(C["breiten"][f], Ls):
            bt = w - 2 * C["lasche"] - 2 * C["spiel_seite"]
            if not (bt + 0.75 * C["lasche"] <= L <= w - C["stift_haut"]):
                falsch[f] = Ls
    setze("stiftlaenge_passt", falsch or "alle", not falsch)
    r["zeit_s"] = (round(time.time() - t0, 1), "info")
    return ok, r


if __name__ == "__main__":
    gegen = "gegenprobe" in sys.argv
    ok, r = pruefen((60.0, 60.0, 60.0), True) if gegen else pruefen()
    for k, (v, s) in r.items():
        print(f"{s:6s} {k:32s} {v}")
    print("alles_ok:", ok, "(Gegenprobe, muss False sein)" if gegen else "")
    sys.exit(0 if ok != gegen else 1)
