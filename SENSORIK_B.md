# Sensorik Hand B – Anschlussplan

Ziel: Die Hand merkt, **ob** sie etwas hält und **wie fest** sie drückt.
- **5 × Poti-Abgriff** (jeder Finger): Das ist die echte Stellung der Servowelle. Bleibt sie hinter dem Sollwinkel zurück, liegt der Finger an. Der Rückstand ist ein grobes Maß für die Kraft, denn das Servo drückt proportional zur Abweichung.
- **2 × FSR 400** (Zeige- und Daumenkuppe): Das ist die echte Kontaktkraft beim Spitzgriff, ungefähr 0.1–10 N (Kennlinie **MESSEN**, jedes FSR ist anders).

## ESP32-C3 SuperMini – Pins

| GPIO | Funktion | Hinweis |
|---|---|---|
| 0, 1, 2, 3, 4 | ADC: Poti Daumen, Zeige, Mittel, Ring, Klein | ADC1, 11 dB Dämpfung |
| 5, 6, 7, 8, 10 | PWM Servo Daumen, Zeige, Mittel, Ring, Klein | LEDC 50 Hz. GPIO 8 hat die blaue LED, die flackert dann mit (harmlos) |
| 20, 21 | FSR Zeige, FSR Daumen (RC-Zeitmessung) | GPIO 9 meiden: liegt er beim Start auf Low, startet der Bootloader |
| 5V, GND | vom Step-down (2 × 0.5 mm²) | Masse von Servos, ESP32 und Step-down verbinden |

## Poti-Abgriff (je Servo)
```
Poti-Mitte ──10k──┬── GPIO (ADC)
                  20k
                  │
                 GND
```
Das MG90S speist sein Poti mit ~5 V. Der Teiler 2/3 bringt das unter 3.3 V. **MESSEN:** Spannung am Mittelkontakt bei 0° und 180°, dann die Kennlinie in der Firmware eintragen.

## FSR an einem Digital-Pin (ohne Extra-ADC)
```
3V3 ── FSR ──┬──1k── GPIO
            100n
             │
            GND
```
Ablauf: Pin als Ausgang auf Low setzen, der Kondensator entlädt sich. Dann Pin auf Eingang schalten und die Zeit messen, bis er High liest. Viel Kraft heißt kleiner Widerstand und kurze Zeit. Wird es nach 20 ms nicht High, gibt es keinen Kontakt.

## Logik (Firmware, kommt später)
- **Kontakt:** |Soll − Ist| > 8° für länger als 100 ms, oder der FSR liegt über der Schwelle.
- **Sanft greifen:** Finger schließen, bis die FSR-Kraft F_soll erreicht. Dann den Sollwinkel auf den Istwinkel + 3° einfrieren, damit das Servo nicht dauerhaft gegen den Gegenstand drückt (Wärme).
- In ROS 2: `/hand/joint_states` (Istwinkel aus den Potis) und `/hand/fsr` (Kraft je Kuppe), siehe `ros/hand_b_description`.
