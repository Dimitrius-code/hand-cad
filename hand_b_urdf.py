"""ROS-2-Paket der Hand B: ros/hand_b_description (URDF + Xacro, Meshes, Launch fuer RViz).

Je Finger 3 Drehgelenke um die Stiftachse (+Y im Glied). Ein Servo zieht alle 3 ueber die Sehne: Gelenk 1 und 2 sind
Mimic-Gelenke von Gelenk 0 mit Faktor beuge_max[j] / beuge_max[0] (wie die Modell-Naeherung winkel() in hand_a2.py).
Massen aus dem Gewichtsmodell, Traegheit aus der CAD-Geometrie (gleichmaessige Dichte angenommen).
Aufruf: python hand_b_urdf.py [zip]   (zip: zusaetzlich ros/hand_b_description.tar.gz fuer den Linux-PC)     Check: hand_b_urdf_check.py [gegenprobe]
"""
import math
import pathlib
import shutil
from xml.sax.saxutils import escape

import numpy as np
from build123d import export_stl
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

import hand_a2 as m
import hand_b as b
import hand_b_cache as cache

C = b.CB
HIER = pathlib.Path(__file__).parent
PAKET = HIER / "ros" / "hand_b_description"
NAME = "hand_b_description"
FARBE = {"weiss": "0.90 0.91 0.92 1", "schwarz": "0.08 0.08 0.09 1", "orange": "1.0 0.45 0.05 1"}
HAND = (("schale_unten", "weiss"), ("deckel", "weiss"), ("daumen_bock", "weiss"), ("akzent_streifen", "orange"), ("akzent_ring", "orange"))
TOL = (0.05, 0.3)            # Netz fuer RViz: grob reicht


def matrix(loc):
    """4x4 aus einer build123d-Location (mm)."""
    t = loc.wrapped.Transformation()
    M = np.eye(4)
    for i in range(3):
        for j in range(4):
            M[i, j] = t.Value(i + 1, j + 1)
    return M


def rpy(R):
    """URDF rpy (fest X, dann Y, dann Z: R = Rz Ry Rx)."""
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    if abs(math.cos(pitch)) < 1e-9:
        return 0.0, pitch, math.atan2(-R[0, 1], R[1, 1])
    return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])


def rot_rpy(r, p, y):
    cx, sx, cy, sy, cz, sz = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def traegheit(teile_masse):
    """[(Shape, Masse g)] -> Masse kg, Schwerpunkt m, Traegheit kg m2 um den Schwerpunkt (Steiner ueber alle Teile)."""
    ges, sp = 0.0, np.zeros(3)
    daten = []
    for s, g in teile_masse:
        p = GProp_GProps()
        BRepGProp.VolumeProperties_s(s.wrapped, p)
        v, c, I = p.Mass(), p.CentreOfMass(), p.MatrixOfInertia()
        k = g / 1000.0 / v                                              # kg je mm3
        Im = np.array([[I.Value(i + 1, j + 1) for j in range(3)] for i in range(3)]) * k * 1e-6
        daten.append((g / 1000.0, np.array((c.X(), c.Y(), c.Z())) / 1000.0, Im))
        ges += g / 1000.0
        sp += g / 1000.0 * daten[-1][1]
    sp /= ges
    It = np.zeros((3, 3))
    for mk, c, Im in daten:
        d = c - sp
        It += Im + mk * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return ges, sp, It


def massen(G):
    """Gramm je Link: Glieder (+Pad), Rest der Hand in hand_basis (Servos, Elektronik, Schrauben, Sensorik, ...)."""
    import hand_b_check as chk
    from hand_a2_check import Ergebnis
    E = Ergebnis()
    chk.gewicht(C, G, E)
    gesamt = float(E.r["gewicht_g"][0].split()[0])
    glied = {f"{f}_{i}": G[f"g_{f}_{i}"].volume * C["petg"] * C["fuell_glied"] for f in m.FINGER for i in range(3)}
    for f in C["sensor_finger"]:
        glied[f"{f}_2"] += G[f"p_{f}"].volume * C["tpu"] + 0.25          # Pad + FSR
    return gesamt, glied


def f3(v):
    return " ".join(f"{x:.9g}" for x in v)


def inertial(mk, sp, I):
    return (f'    <inertial>\n      <origin xyz="{f3(sp)}" rpy="0 0 0"/>\n      <mass value="{mk:.6g}"/>\n'
            f'      <inertia ixx="{I[0, 0]:.6g}" ixy="{I[0, 1]:.6g}" ixz="{I[0, 2]:.6g}" iyy="{I[1, 1]:.6g}" iyz="{I[1, 2]:.6g}" izz="{I[2, 2]:.6g}"/>\n'
            f'    </inertial>\n')


def mesh(datei, farbe, kollision=True):
    g = f'<geometry><mesh filename="package://{NAME}/meshes/{datei}.stl" scale="0.001 0.001 0.001"/></geometry>'
    s = f'    <visual>\n      <origin xyz="0 0 0" rpy="0 0 0"/>\n      {g}\n      <material name="{farbe}"/>\n    </visual>\n'
    if kollision:
        s += f'    <collision>\n      <origin xyz="0 0 0" rpy="0 0 0"/>\n      {g}\n    </collision>\n'
    return s


def gelenke(C):
    """[(name, parent, child, M_origin 4x4 in mm, mimic (joint, faktor) | None, limit rad)]."""
    out = []
    for f in m.FINGER:
        bm = m.beuge_max(C, f)
        for i in range(3):
            if i == 0:
                M = matrix(b.basis(C, f))
                parent = "{p}hand_basis"
            else:
                M = np.eye(4)
                M[0, 3] = C["glied_l"][f][i - 1]
                parent = f"{{p}}{f}_{i - 1}"
            mim = None if i == 0 else (f"{{p}}{f}_gelenk_0", bm[i] / bm[0])
            out.append((f"{{p}}{f}_gelenk_{i}", parent, f"{{p}}{f}_{i}", M, mim, math.radians(bm[i])))
    return out


def urdf_koerper(G, gesamt, glied):
    """Links und Gelenke mit Platzhalter {p} (Prefix)."""
    x = ""
    for n, farbe in FARBE.items():
        x += f'  <material name="{n}"><color rgba="{farbe}"/></material>\n'
    # Hand: Masse = alles ausser den Gliedern; Traegheit aus Schale/Deckel/Ballen, Rest (Servos ...) als Servo-Koerper verteilt
    rest = gesamt - sum(glied.values())
    teile = [(G[n], G[n].volume * C["petg"] * C["fuell"]) for n in ("schale_unten", "deckel")]
    teile += [(G["daumen_bock"], G["daumen_bock"].volume * C["petg"] * C["fuell_glied"])]
    servo = [G[n] for n in G if n.startswith("servo_")]
    rest_kauf = rest - sum(g for _, g in teile)
    teile += [(s, rest_kauf / len(servo)) for s in servo]                # Servos, Elektronik, Schrauben ... an den Servos
    mk, sp, I = traegheit(teile)
    x += '  <link name="{p}hand_basis">\n' + inertial(mk, sp, I)
    for n, farbe in HAND:
        x += mesh(n, farbe, kollision=n in ("schale_unten", "deckel", "daumen_bock"))
    x += "  </link>\n"
    for f in m.FINGER:
        for i in range(3):
            teile = [(G[f"g_{f}_{i}"], glied[f"{f}_{i}"])]
            mk, sp, I = traegheit(teile)
            x += f'  <link name="{{p}}{f}_{i}">\n' + inertial(mk, sp, I) + mesh(f"glied_{f}_{i}", "schwarz")
            if i == 2 and f in C["sensor_finger"]:
                x += mesh(f"pad_{f}", "schwarz", kollision=True)
            x += "  </link>\n"
    for name, parent, child, M, mim, lim in gelenke(C):
        r, p_, y = rpy(M[:3, :3])
        x += (f'  <joint name="{name}" type="revolute">\n    <parent link="{parent}"/>\n    <child link="{child}"/>\n'
              f'    <origin xyz="{f3(M[:3, 3] / 1000.0)}" rpy="{f3((r, p_, y))}"/>\n    <axis xyz="0 1 0"/>\n'
              f'    <limit lower="0" upper="{lim:.9g}" effort="0.2" velocity="5.0"/>\n')
        if mim:
            x += f'    <mimic joint="{mim[0]}" multiplier="{mim[1]:.9g}" offset="0"/>\n'
        x += "  </joint>\n"
    # Sensor-Frames: Mitte der Pad-Unterseite, Z zeigt aus dem Pad heraus (Kraftrichtung)
    for f in C["sensor_finger"]:
        P = G[f"p_{f}"].bounding_box()
        x += (f'  <link name="{{p}}{f}_fsr"/>\n  <joint name="{{p}}{f}_fsr_fest" type="fixed">\n    <parent link="{{p}}{f}_2"/>\n'
              f'    <child link="{{p}}{f}_fsr"/>\n    <origin xyz="{f3(np.array((P.center().X, P.center().Y, P.min.Z)) / 1000.0)}" rpy="{f3((math.pi, 0, 0))}"/>\n  </joint>\n')
    return x


def schreiben():
    G = cache.laden()
    gesamt, glied = massen(G)
    if PAKET.exists():
        shutil.rmtree(PAKET)
    for d in ("urdf", "meshes", "launch", "rviz"):
        (PAKET / d).mkdir(parents=True)
    for n, _ in HAND:
        export_stl(G[n], str(PAKET / "meshes" / f"{n}.stl"), tolerance=TOL[0], angular_tolerance=TOL[1])
    for f in m.FINGER:
        for i in range(3):
            export_stl(G[f"g_{f}_{i}"], str(PAKET / "meshes" / f"glied_{f}_{i}.stl"), tolerance=TOL[0], angular_tolerance=TOL[1])
    for f in C["sensor_finger"]:
        export_stl(G[f"p_{f}"], str(PAKET / "meshes" / f"pad_{f}.stl"), tolerance=TOL[0], angular_tolerance=TOL[1])
    koerper = urdf_koerper(G, gesamt, glied)
    kopf = "<!-- generiert von hand-cad/hand_b_urdf.py, nicht von Hand aendern. Einheiten m, kg, rad. -->\n"
    (PAKET / "urdf" / "hand_b.urdf").write_text(
        f'<?xml version="1.0"?>\n{kopf}<robot name="hand_b">\n' + koerper.replace("{p}", "") + "</robot>\n", encoding="utf-8", newline="\n")
    makro = koerper.replace("{p}", "${prefix}")
    (PAKET / "urdf" / "hand_b.urdf.xacro").write_text(
        f'<?xml version="1.0"?>\n{kopf}<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="hand_b">\n'
        '  <!-- Anbau an den RoArm: parent = Link am Roll-Abtrieb, xyz/rpy so, dass X der Hand auf der Roll-Achse nach aussen zeigt\n'
        '       und der Ursprung in der Hornmitte liegt (Linkname und Lage im RoArm-URDF von Waveshare pruefen: MESSEN). -->\n'
        '  <xacro:macro name="hand_b" params="prefix parent *origin">\n'
        '    <joint name="${prefix}hand_flansch" type="fixed">\n      <parent link="${parent}"/>\n      <child link="${prefix}hand_basis"/>\n'
        '      <xacro:insert_block name="origin"/>\n    </joint>\n'
        + makro + "  </xacro:macro>\n"
        '  <!-- allein anzeigen: xacro hand_b.urdf.xacro einzeln:=true -->\n'
        '  <xacro:arg name="einzeln" default="false"/>\n'
        '  <xacro:if value="$(arg einzeln)">\n    <link name="welt"/>\n'
        '    <xacro:hand_b prefix="" parent="welt"><origin xyz="0 0 0" rpy="0 0 0"/></xacro:hand_b>\n  </xacro:if>\n</robot>\n',
        encoding="utf-8", newline="\n")
    (PAKET / "package.xml").write_text(f'''<?xml version="1.0"?>
<package format="3">
  <name>{NAME}</name>
  <version>0.1.0</version>
  <description>5-Finger-Hand B fuer den RoArm-M3-Pro: URDF, Meshes, RViz-Launch (generiert aus hand-cad).</description>
  <maintainer email="noreply@example.com">hand-cad</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>joint_state_publisher_gui</exec_depend>
  <exec_depend>rviz2</exec_depend>
  <exec_depend>xacro</exec_depend>
  <export><build_type>ament_cmake</build_type></export>
</package>
''', encoding="utf-8", newline="\n")
    (PAKET / "CMakeLists.txt").write_text(f'''cmake_minimum_required(VERSION 3.8)
project({NAME})
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes launch rviz DESTINATION share/${{PROJECT_NAME}})
ament_package()
''', encoding="utf-8", newline="\n")
    (PAKET / "launch" / "display.launch.py").write_text(f'''"""Hand B in RViz: Schieberegler je Finger (joint_state_publisher_gui), Mimic-Gelenke laufen mit."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    d = get_package_share_directory("{NAME}")
    with open(os.path.join(d, "urdf", "hand_b.urdf"), encoding="utf-8", newline="\n") as f:
        urdf = f.read()
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{{"robot_description": urdf}}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(d, "rviz", "hand_b.rviz")]),
    ])
''', encoding="utf-8", newline="\n")
    (PAKET / "rviz" / "hand_b.rviz").write_text('''Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Cell Size: 0.01
      Plane Cell Count: 40
      Enabled: true
    - Class: rviz_default_plugins/RobotModel
      Name: RobotModel
      Enabled: true
      Description Topic:
        Value: /robot_description
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: false
  Global Options:
    Fixed Frame: hand_basis
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 0.35
      Focal Point: {X: 0.08, Y: 0, Z: 0}
''', encoding="utf-8", newline="\n")
    (PAKET / "README.md").write_text(f'''# {NAME}

Generiert von `hand-cad/hand_b_urdf.py` aus dem CAD (Konzept B). Nicht von Hand ändern, sondern neu erzeugen.

## Anzeigen (ROS 2 Humble/Jazzy, Linux oder WSL2)
```
cd ~/ros2_ws/src && cp -r <hand-cad>/ros/{NAME} .
cd ~/ros2_ws && colcon build --packages-select {NAME} && source install/setup.bash
ros2 launch {NAME} display.launch.py
```
Im Fenster `joint_state_publisher_gui` gibt es **einen Regler je Finger** (`*_gelenk_0`). Die Gelenke 1 und 2 laufen als Mimic mit,
so wie die Sehne sie mitnimmt.

## Gelenke
- `<finger>_gelenk_0..2`: Grund-, Mittel- und Endgelenk, Achse +Y im Glied, 0 = gestreckt.
- Mimic-Faktor = beuge_max[j] / beuge_max[0]. Das ist die gleiche lineare Näherung wie im CAD-Check. Am echten Finger hängt die Verteilung von Reibung und Gummi ab: **MESSEN**.
- `zeige_fsr`, `daumen_fsr`: Frames der Kraftsensoren (Z zeigt aus dem Pad, Richtung der Kontaktkraft).

## An den RoArm
`urdf/hand_b.urdf.xacro` hat das Makro `hand_b(prefix, parent, origin)`. In das RoArm-URDF von Waveshare einbinden,
`parent` = Link am Roll-Abtrieb, `origin` so, dass die Hand-X-Achse auf der Roll-Achse nach außen zeigt und der Ursprung in der
Hornmitte liegt. Den Linknamen und seine Lage im Waveshare-URDF habe ich nicht geprüft: **MESSEN**.

## Gazebo
Massen und Trägheiten sind gesetzt (aus dem Gewichtsmodell, 198 g). Mimic-Gelenke koppelt nicht jede Gazebo-Version
physikalisch. Für die Simulation besser jedes Gelenk über ros2_control ansteuern und die Kopplung im Controller rechnen.
RViz zuerst.
''', encoding="utf-8", newline="\n")
    shutil.copy(HIER / "ros_teste.sh", PAKET / "teste.sh")             # Linux: bauen und RViz starten
    print("ROS-Paket:", PAKET, "Masse", round(gesamt, 1), "g")


def packen():
    """tar.gz mit LF-Dateien und ausfuehrbarem teste.sh."""
    import tarfile
    ziel = PAKET.parent / f"{NAME}.tar.gz"
    with tarfile.open(ziel, "w:gz") as t:
        for d in sorted(PAKET.rglob("*")):
            ti = t.gettarinfo(str(d), arcname=f"{NAME}/{d.relative_to(PAKET).as_posix()}")
            ti.mode = 0o755 if d.is_dir() or d.suffix == ".sh" else 0o644
            if d.is_file():
                with open(d, "rb") as f:
                    t.addfile(ti, f)
            else:
                t.addfile(ti)
    print("Archiv:", ziel, f"{ziel.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    import sys
    schreiben()
    if "zip" in sys.argv:
        packen()
