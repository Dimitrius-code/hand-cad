# hand-cad – 5-Finger-Roboterhand fuer den RoArm-M3-Pro

Antworte auf Deutsch, erklaere kurz was und warum. Phasen einzeln, nach jeder Phase auf Dimitris OK warten.
`../nova-cad` wird nur gelesen (arm_gelenke.py, studio.py, export/cache_arm, assets/arm.brep), nie geaendert.
Python: `../nova-cad/.venv/Scripts/python.exe`. Jeder Check unter 60 s, mit Gegenprobe, Exit 1 bei Fehler.

## Git
Privates Repo https://github.com/Dimitrius-code/hand-cad (Branch main), gh-CLI unter C:\Program Files\GitHub CLI\gh.exe. Cache export/cache_b ist ignoriert.

## Dateien
- `hand_konzepte.py` – 3 Optik-Konzepte (A Anthro, B Power-Pack, C Flex). Dimitri hat **A** gewaehlt.
- `hand_a.py` – Konzept A, Masse in `C`, Teile in `teile(C)`. `hand_a_check.py [gegenprobe]`, `hand_a_bild.py [explosion|arm]`.
- `hand_a2.py` – Phase 2 Finger (Masse in `C2`), `hand_a2_check.py [alles|phase1|bewegung|sehne|griffe|gewicht] [gegenprobe]`, `hand_a2_bild.py [posen|arm|step]`.
- `hand_a3.py [stl|step|liste]` – Phase 3: export/stl (23 Teile in Druckrichtung), export/hand_a_komplett.step, STUECKLISTE.md. `hand_a3_check.py [gegenprobe]`. MONTAGE.md von Hand.
- `szene_labyrinth.py [check|bild|step]` – Hand dreht Labyrinth-Knopf mit dem Roll-Servo.
- `hand_b.py [zahlen|check|bild]` – **Konzept B schlank** (aktuell): Servos flach in 3 Reihen, Knoechel-Kappe, Daumen aus dem Ballen. Masse in `CB`.
- `hand_b_cache.py` – baut B einmal (ca. 3 min) als BREP nach export/cache_b/<hash>; Hash aus Quelltext + CB. Alle B-Checks lesen daraus.
- `hand_b_check.py [alles|teile|bewegung|faust|nachbarn|sehne|griffe|gewicht] [gegenprobe]` – je Teil unter 60 s (alles zusammen ca. 3 min).
- `hand_b3.py [stl|step|liste]` – export/stl_b (25 Teile), export/hand_b_komplett.step, STUECKLISTE_B.md. `hand_b3_check.py [gegenprobe]`. MONTAGE_B.md von Hand.
- `hand_b_urdf.py` – ROS-2-Paket ros/hand_b_description (URDF + Xacro-Makro, Meshes, display.launch.py fuer RViz). `hand_b_urdf_check.py [gegenprobe]` (ohne ROS: FK gegen CAD).
- `hand_c.py [zahlen|bild] [--stehen]` – **Konzept C abdockbar** (Phase 0): 10 x ES9051 in der Handflaeche, Schubstangen, Akku-Pack, Bajonett-Kupplung, laeuft auf den Fingern. Masse in `CC`, Rechnung analytisch (schnell). `hand_c0_check.py [gegenprobe]`.
- `hand_c1.py [zahlen|bild]` – C Phase 1 Finger-Modul: 2 x ES9051 stehend je Finger, Schubstange -> MCP-Hebel, zweite Stange -> Zwischenhebel auf der MCP-Achse -> Parallelogramm -> Mittelglied (pip = Zwischenhebel - mcp). Mittel+End ein Teil (DIP fest 20 Grad). `hand_c1_check.py [gegenprobe]` (ca. 50 s).
- `hand_c2.py [zahlen|bild|step]` – C Phase 2: Unterschale (Servobetten, Knoechelrippen + Stiftloecher, Elektronikfach, USB-C im Boden, Horn-Ausbuchtung Kleinfinger-Seite, Bajonett-Zapfen), Deckel (Niederhalter-Rippen, 5 x M2), Kupplung_arm (Buchse, 4 x M3 ins Horn), je 3 Magnete O5x2.5. Cache export/cache_c2/<hash> (ca. 20 s beim ersten Mal). `hand_c2_check.py [gegenprobe]` (ca. 50 s).
- `hand_c3.py [zahlen|bild|stand|step]` – C Phase 3 Daumen: Bock (2 x M2x8 von innen, `c2.BOCK_M2`), Grundglied mit MCP-Servo, Endglied; Direktantrieb. `hand_c3_check.py [gegenprobe]` (ca. 40 s).
- `hand_c_design.py [alle|arm|andocken|laufen|nah] [--schnell]` – Design-Renderings (ca. 4 min), Finger mit Phase-1-Gestaenge.
- `SENSORIK_B.md` – Pinplan: 5 Poti-Abgriffe (ADC GPIO0-4, Teiler 10k/20k), FSR Zeige/Daumen per RC an GPIO20/21, PWM GPIO5-8,10.
- `bilder/`, `export/` – generiert, nie von Hand bearbeiten.

## Gemessen am Arm-CAD (arm.brep, L-Stellung)
- Roll-Abtrieb: Achse y -0.88, z 346.06, Hornflaeche x 228.7. Horn O19.2, 4 x M3-Gewinde (2.5 tief) auf Quadrat 9.9.
- Mittelschraube M3 bleibt, Kopf O5.5 steht 2.8 mm ueber. Feste Handgelenk-Gabel endet bei x 227.4 (1.3 mm Luft).
- Abgebaut: Greiferplatte #744 mit 4 Schrauben, Greiferservo, Backe.

## Konventionen
Hand-Koordinaten: Ursprung Hornmitte, +X Roll-Achse nach aussen, +Y Daumenseite, -Z Handflaeche. PETG: Wand >= 2.6, Spiel 0.25.
Offen (MESSEN): MG90S-Laschenhoehe und Wellenlage, Nutzlast des Arms (200 g laut Waveshare, pruefen), Elektronik (ESP32-C3 + PCA9685?) und 5-V-Versorgung.

## Stand
- **Konzept C** Phase 3 + Gestaenge-Reparatur (2026-12-21), wartet auf OK: alle C-Checks gruen, 197.8 g am Arm (Grenze 200, knapp).
  Phase-1-Gestaenge war falsch gerechnet (Hornlaenge nicht konstant, seitlicher Abstand fehlte, Horn gegen Horn ungeprueft). Neu: Servo A
  um 180 Grad gedreht (Welle hinten), Stange A unter dem Horn, Stange B darueber, Module Zeige/Mittel gespiegelt, Servopaare 1.15/2.3 versetzt.
  Handflaeche: Ausbuchtung auf beiden Seiten, Schlitz im Deckel je Finger (93 mm2) fuer Kugelkopf B, Wangen an den Aussentaschen.
  Daumen-Mittelgelenk jetzt -45..80 (vorher 0..80), neue Standpose: Rand 6.2 mm, Momentreserve 1.57 (Grenze 1.5, knapp).
  Checks pruefen jetzt auch: jedes Druckteil aus einem Stueck (Gabel am Mittelglied und Daumenplatte waren lose).
  MESSEN: ES9051-Drehbereich (braucht ca. 155 Grad), Koerperhoehe/Dom, Hornform. `hand_c_design.py` zeigt noch den Phase-0-Daumen.
- **Konzept C** Phase 2 (2026-12-20), wartet auf OK: Check gruen, 192.2 g am Arm aus echten Volumen (Fuellgrad Schale 0.9, Finger 0.7, Kupplung 0.6 = Annahme bis Slicer), abgedockt 182.3. Kupplung jetzt O42, Buchse am Arm (x 0..9). Daumen noch Phase-0-Form + 5 g Sockel-Schaetzung (Phase 3). MESSEN: ES9051-Koerperhoehe/Laschen, Akku 602030, eigene PCA9685-Platine 28x18, Lader-Platine.
- **Konzept C** Phase 1 (2026-12-20), wartet auf OK: Finger-Modul gruen, 181.6 g, Stand neu (Rand 4.1, Reserve 1.9), Spitzgriff 1.0 mm. Grenzen MCP -10..110, PIP 0..105, MCP+PIP <= 130. Handflaeche z -17..14, Akku jetzt innen.
- **Konzept C** Phase 0 (2026-12-20), wartet auf OK: 185.7 g am Arm (Handflaeche als offener Rahmen = Annahme), steht auf 5 Fingern (Rand 3.0 mm knapp, Momentreserve 2.0), Spitzgriff 0.5 mm. Daumen-Umbau an B abgebrochen (Sehne vs. Opposition), B zurueck auf alten Daumen; Launch-/RViz-Fix im B-Generator noch nicht erzeugt/committet.
- **Konzept B** umgesetzt (2026-12-20), wartet auf OK: alle Checks gruen, 199.0 g (Grenze 200, knapp!), Kaufteile ca. 48 EUR, Druck 106 g.
  Deckel: 2 Haken an der Schale (Daumenseite, Rollen zu nah an der Wand fuer Dome) + 3 x M2.5 Kleinfingerseite. Ballen 2 x M2.5 von unten.
  Kuppen 0.5 mm abgeflacht (Druckflaeche). OCC: parallele Booleans per Monkeypatch aus (sonst Zufallsabstuerze); vereinzelt trotzdem Null-Shape, dann neu starten.
  Sensorik (2026-12-20): FSR 400 + TPU-Pad in Zeige-/Daumenkuppe (Knoten dort oben), Drahtnut +Y-Seite, Kanal durch Bock/Ballen; Poti-Abgriff an allen Servos.
  Gewicht danach 198.1 g (Schrauben fuer B korrigiert: keine Servoschrauben). Kaufteile ca. 64 EUR. URDF fertig (18 Links, Mimic), in ROS noch nicht gestartet.
  Cache baut bei OCC-Absturz in frischem Prozess neu (3 Versuche).
- Phase 1 (Flansch + Handflaeche, 5 x MG90S, Seilrollen O16) fertig, OK.
- Phase 2 Finger fertig, OK.
- Phase 3 fertig und geprueft (check_phase2.txt, check_phase3.txt), OK (2026-12-19). Naechstes: Probedruck + Messen, dann Firmware ESP32-C3. Aenderungen in Phase 3: Daumenbock eigenes Teil
  (Platte + 2 x M2.5 von innen, Schale liegt flach), Rollen mit V-Rille, Sehnen-Anker und versenkter Wellenschraube (Steg 0.7, Probedruck!).
  Kaufteile ca. 46 EUR, Druck 84 g, Hand 178 g. Offen MESSEN: MG90S-Laschen/Welle, Kabelweg, Drehbereich Roll, Druckbett (220 angenommen).
