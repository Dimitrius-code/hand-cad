# Stueckliste Hand B, schlank (generiert von hand_b3.py, nicht von Hand aendern)

Preise sind Richtwerte (Online-Shops Dez. 2026, nicht einzeln geprueft).

## Kaufteile

| Teil | Menge | ca. EUR | Hinweis |
|---|---|---:|---|
| Servo MG90S (Metallgetriebe) | 5 | 16.00 | 5er-Set. Befestigungslaschen abschneiden (Servos liegen flach in Taschen) |
| ESP32-C3 SuperMini | 1 | 4.00 | 5 x PWM direkt (LEDC), WLAN/BLE |
| Step-down 12 V -> 5 V, 3 A (z. B. LM2596-Modul) | 1 | 3.00 | am Arm-Fuss, 5 V ueber 2 x 0.5 mm2 nach vorne |
| PETG weiss / schwarz / orange | ca. 140 g | 2.80 | 20 EUR/kg; orange nur ca. 3 g |
| Silberstahl O2 h9, 500 mm | 1 | 4.00 | 15 Stifte abtrennen, Laengen siehe unten |
| Dyneema-Schnur 0.8 mm (geflochten, >= 40 kg) | 5 m | 6.00 | Sehnen |
| PTFE-Schlauch 1 x 2 mm | 0.3 m | 3.00 | nur Daumen |
| Gummischnur O1 mm | 2 m | 2.00 | Rueckstellung auf dem Fingerruecken |
| Kraftsensor FSR 400 (rund, Kopf O7.6) | 2 | 12.00 | Zeige- und Daumenkuppe; Fahnenlaenge MESSEN, ggf. kuerzen |
| Widerstand 10 k + 20 k (0805 oder 1/8 W) | je 5 | 0.50 | Spannungsteiler fuer die 5 Servo-Potis (5 V -> 3.3 V) |
| Widerstand 1 k + Kondensator 100 nF | je 2 | 0.30 | RC-Messung der 2 FSR an Digital-Pins |
| Silikonlitze 0.08 mm2 (28 AWG), 2 Farben | 3 m | 3.00 | Poti-Abgriffe und Sensordraehte |
| Einschmelzmutter M2.5 x 4 | 5 | 1.00 | 3 Deckel, 2 Ballen; aus 50er-Set |
| Schraube M2.5 x 8 ISO 7380 (Linsenkopf) | 3 | 0.30 | Deckel, Kopf versenkt |
| Schraube M2.5 x 6 ISO 4762 (Zylinderkopf, Inbus) | 2 | 0.30 | Ballen, von unten durch den Tunnel |
| Schraube M3 x 6 ISO 4762 | 4 | 0.50 | Flansch auf das Roll-Horn (Laenge MESSEN) |
| Kabel 2 x 0.5 mm2 + 3 Adern, ca. 0.8 m | 1 | 3.00 | am Arm entlang, Weg MESSEN |
| TPU-Filament 95A | ca. 5 g | 1.00 | 2 Sensor-Pads (im Modell), Rest fuer Reibbelaege |
| Schrumpfschlauch, Kabelbinder | - | 1.00 |  |
| **Summe** | | **64** | |

## Druckteile

| Datei | Gewicht g | Druckrichtung | Stuetzen | Einstellung |
|---|---:|---|---|---|
| stl_b/akzent_ring.stl | 0.4 | stehend | keine | PETG orange, 0.12 mm, 100 % |
| stl_b/akzent_streifen.stl | 0.2 | wie eingebaut | unter dem Bogen | PETG orange, 0.12 mm, 100 % |
| stl_b/daumen_bock.stl | 11.9 | flache Seite (an der Handflaeche) auf der Platte | ab Platte unter dem schraegen Bock | PETG weiss, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/deckel.stl | 12.8 | Rand auf der Platte, Kuppel oben | innen unter der Deckelflaeche (Baumstuetzen) | PETG weiss, 0.2 mm, 4 Waende, 25 % Gyroid |
| stl_b/rolle_daumen.stl | 0.6 | flach, Rille seitlich | keine | PETG, 0.12 mm, 100 % |
| stl_b/rolle_klein.stl | 0.6 | flach, Rille seitlich | keine | PETG, 0.12 mm, 100 % |
| stl_b/rolle_mittel.stl | 0.6 | flach, Rille seitlich | keine | PETG, 0.12 mm, 100 % |
| stl_b/rolle_ring.stl | 0.6 | flach, Rille seitlich | keine | PETG, 0.12 mm, 100 % |
| stl_b/rolle_zeige.stl | 0.6 | flach, Rille seitlich | keine | PETG, 0.12 mm, 100 % |
| stl_b/schale_unten.stl | 39.3 | Oeffnung nach oben, Haken stehen nach oben | ab Platte unter der Knoechel-Kappe | PETG weiss, 0.2 mm, 4 Waende, 25 % Gyroid |
| stl_b/pad_zeige.stl | 0.1 | flache Seite (zum Sensor) auf der Platte | keine | TPU 95A schwarz, 0.12 mm, 100 %, langsam (20 mm/s) |
| stl_b/pad_daumen.stl | 0.1 | flache Seite (zum Sensor) auf der Platte | keine | TPU 95A schwarz, 0.12 mm, 100 %, langsam (20 mm/s) |
| stl_b/glied_zeige_0.stl | 4.2 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_zeige_1.stl | 2.1 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_zeige_2.stl | 1.2 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_mittel_0.stl | 4.7 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_mittel_1.stl | 2.5 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_mittel_2.stl | 1.3 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_ring_0.stl | 4.3 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_ring_1.stl | 2.3 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_ring_2.stl | 1.2 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_klein_0.stl | 3.0 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_klein_1.stl | 1.6 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_klein_2.stl | 0.9 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_daumen_0.stl | 3.9 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_daumen_1.stl | 2.7 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| stl_b/glied_daumen_2.stl | 1.7 | auf der Seite (-Y, offene Stiftloecher unten), um die Verjuengung gekippt | nur unter der Zunge (ab Platte) | PETG schwarz, 0.12 mm, 3 Waende, 40 % Gyroid |
| **Summe 27 Teile** | **106** | | | |

Gewicht der fertigen Hand: **198.1 (Grenze 200)**. Arm-Nutzlast laut Waveshare 200 g bei 0.5 m;
mit der Hand bleiben ausgestreckt grob 100-140 g fuer Gegenstaende (Schaetzung, am Arm MESSEN).

## Stifte (Silberstahl O2), je Finger Grund-, Mittel-, Endgelenk

| Finger | Laengen mm |
|---|---|
| zeige | 12.6 / 11.6 / 10.6 |
| mittel | 12.6 / 11.6 / 10.6 |
| ring | 12.6 / 11.6 / 10.6 |
| klein | 11.6 / 10.6 / 9.6 |
| daumen | 13.6 / 12.6 / 11.6 |

## Sehnen (Dyneema 0.8)

| Finger | Zuschnitt mm |
|---|---:|
| zeige | 280 |
| mittel | 260 |
| ring | 250 |
| klein | 260 |
| daumen | 270 |

Gummischnur: je Finger Fingerlaenge + 60 mm.
