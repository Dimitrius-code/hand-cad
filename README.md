# hand-cad – 5-Finger-Roboterhand für den RoArm-M3-Pro

Ersetzt den Greifer des Waveshare RoArm-M3-Pro durch eine menschenähnliche Hand. 5 × MG90S, Sehnen aus Dyneema, PETG-Druck.
Aktuell ist **Konzept B (schlank)** dran: Die Servos liegen flach in der Hand, der Daumen kommt aus dem Ballen, in Zeige- und Daumenkuppe stecken Kraftsensoren.

| Was | Wo |
|---|---|
| Druckdateien (27 STL, Drucklage) | `export/stl_b/` |
| Gesamtmodell für SolidWorks/Fusion | `export/hand_b_komplett.step` |
| Stückliste, Montage, Sensor-Anschlussplan | `STUECKLISTE_B.md`, `MONTAGE_B.md`, `SENSORIK_B.md` |
| ROS-2-Paket (URDF, RViz) | `ros/hand_b_description/` bzw. `ros/hand_b_description.tar.gz` |
| Bilder | `bilder/` |

## ROS 2 auf Linux testen
```bash
git clone <dieses Repo> && cd hand-cad/ros
bash hand_b_description/teste.sh
```
Das Skript baut das Paket in `~/hand_ws` und startet RViz mit einem Regler pro Finger.

## CAD neu rechnen (Windows)
Der Python-Code (build123d) erwartet den Nachbarordner `../nova-cad` (Arm-Modell und venv). Der ist **nicht** in diesem Repo.
Für die Druckdateien und das ROS-Paket wird er nicht gebraucht. Details zu Dateien und Stand: `CLAUDE.md`.
