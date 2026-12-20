# hand_b_description

Generiert von `hand-cad/hand_b_urdf.py` aus dem CAD (Konzept B). Nicht von Hand ändern, sondern neu erzeugen.

## Anzeigen (ROS 2 Humble/Jazzy, Linux oder WSL2)
```
cd ~/ros2_ws/src && cp -r <hand-cad>/ros/hand_b_description .
cd ~/ros2_ws && colcon build --packages-select hand_b_description && source install/setup.bash
ros2 launch hand_b_description display.launch.py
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
