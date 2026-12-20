"""Konzept B einmal bauen und als BREP speichern (export/cache_b/<schluessel>/), damit die Checks unter 60 s bleiben.

Der Schluessel haengt am Quelltext von hand_a.py, hand_a2.py, hand_b.py und an allen Massen in C.
Aendert sich etwas, wird neu gebaut (ca. 3 min, einmal). Alte Ordner werden geloescht.
Aufruf: python hand_b_cache.py   (baut, falls noetig)
"""
import hashlib
import pathlib
import shutil
import time

from build123d import export_brep, import_brep

import hand_a2 as m
import hand_b as b

HIER = pathlib.Path(__file__).parent
ORDNER = HIER / "export" / "cache_b"
QUELLEN = ("hand_a.py", "hand_a2.py", "hand_b.py")


def schluessel(C):
    s = hashlib.sha1()
    for q in QUELLEN:
        s.update((HIER / q).read_bytes())
    s.update(repr(sorted(C.items())).encode())
    return s.hexdigest()[:16]


def bauen(C, ziel):
    t0 = time.time()
    ziel.mkdir(parents=True, exist_ok=True)
    T = b.teile(C)
    for n, x in T.items():
        if not n.startswith(("glied_", "stift_")):
            export_brep(x, str(ziel / f"{n}.brep"))
    for f in m.FINGER:                                                 # Glieder in eigenen Koordinaten (Stift im Ursprung)
        for i in range(3):
            export_brep(b.glied(C, f, i), str(ziel / f"g_{f}_{i}.brep"))
    for f in C["sensor_finger"]:                                       # TPU-Pad, Koordinaten der Kuppe
        export_brep(b.pad(C, f), str(ziel / f"p_{f}.brep"))
    (ziel / "fertig").write_text(f"{time.time() - t0:.0f} s")


def laden(C=b.CB, aufraeumen=True):
    """{name: Shape}. Feste Teile unter ihrem Namen, Glieder als 'g_<finger>_<i>' in Gliedkoordinaten."""
    k = schluessel(C)
    d = ORDNER / k
    if not (d / "fertig").exists():
        print(f"Cache {k} fehlt: baue Konzept B neu (einmal ca. 3 min) ...", flush=True)
        if C is b.CB:                                                  # OCC wirft selten zufaellig 'Null TopoDS_Shape' und bleibt dann
            import subprocess, sys                                     # im Prozess kaputt: jeder Versuch in einem frischen Prozess
            for versuch in range(3):
                r = subprocess.run([sys.executable, __file__, "bauen"], cwd=HIER)
                if (d / "fertig").exists():
                    break
                print("Bau fehlgeschlagen (Exit", r.returncode, ") - neuer Versuch", flush=True)
            else:
                raise RuntimeError("Konzept B liess sich 3 x nicht bauen")
        else:
            bauen(C, d)
        if aufraeumen:
            for alt in ORDNER.iterdir():
                if alt.is_dir() and alt.name != k and C is b.CB:
                    shutil.rmtree(alt, ignore_errors=True)
    return {p.stem: import_brep(str(p)) for p in d.glob("*.brep")}


def finger(C, G, f, wk):
    """Glieder eines Fingers in der Stellung wk (Grad je Gelenk), aus dem Cache."""
    T = {f"glied_{f}_{i}": lo * G[f"g_{f}_{i}"] for i, lo in enumerate(b.glied_lagen(C, f, wk))}
    if f"p_{f}" in G:
        T[f"pad_{f}"] = b.glied_lagen(C, f, wk)[2] * G[f"p_{f}"]
    return T


def finger_alle(C, G, anteil):
    T = {}
    for f in m.FINGER:
        T.update(finger(C, G, f, b.winkel(C, anteil, f)))
    return T


if __name__ == "__main__":
    import sys
    if sys.argv[1:] == ["bauen"]:
        bauen(b.CB, ORDNER / schluessel(b.CB))
        sys.exit(0)
    t0 = time.time()
    G = laden()
    print(len(G), "Teile im Cache", schluessel(b.CB), f"{time.time() - t0:.1f} s")
