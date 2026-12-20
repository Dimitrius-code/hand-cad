# Montage Hand A (RoArm-M3-Pro)

Teile und Mengen: `STUECKLISTE.md`. Druckdateien: `export/stl/`. Gesamtmodell: `export/hand_a_komplett.step`.
Werkzeug: Lötkolben mit Einschmelzspitze, Seitenschneider, Feile, kleiner Hammer, Schraubendreher PH0/PH1, Feuerzeug (Dyneema-Enden), Sekundenkleber.

## 0. Probedruck zuerst
Drucke erst **ein Fingerglied (`glied_zeige_1`), eine Rolle und das Grundglied** und prüfe:
- Stift Ø2 geht stramm in die Gabel (Loch 1.9) und dreht leicht in der Zunge (Loch 2.2). Zu stramm: Loch mit Bohrer 2.0 aufreiben. Zu locker: 1 Tropfen Sekundenkleber in der Gabel.
- Die Rolle sitzt stramm auf der Servo-Verzahnung. Der Steg zwischen Verzahnung und Schraubensenkung ist nur 0.7 mm dick. Reißt er, die Rolle nur aufpressen und mit einem Tropfen Kleber sichern, ohne Schraube.
- **MESSEN** am echten MG90S: Höhe der Laschen und Lage der Welle. Weichen sie von den Werten im Datenblatt ab, Werte in `hand_a.py` (C["servo"]) ändern und neu exportieren.

## 1. Drucken
Einstellungen siehe Stückliste. PETG, Düse 0.4.
- Schale: Öffnung nach oben, keine Stützen.
- Deckel: Außenseite auf der Platte, Stützen nur an der Rundkante.
- Daumenbock: Platte unten, Stützen ab Platte.
- Glieder: auf der Seite, Stützen nur unter der Zunge.
- Rollen: flach, keine Stützen.

Nacharbeit: Stützen entfernen. Gelenkflächen und Fasen leicht entgraten. Sehnenkanäle mit einem 1.6er-Bohrer von Hand durchdrehen.

## 2. Einschmelzmuttern
- 6 × M2.5 in die Dome der Schale (für den Deckel).
- 2 × M2.5 in die Platte des Daumenbocks.

Langsam und senkrecht einsetzen, bis sie bündig sind.

## 3. Rollen auf die Servos
1. Servo auf Mitte stellen (1500 µs). Das geht mit einem Servotester oder später mit dem ESP32.
2. Rolle so aufstecken, dass das Ankerloch zur Fingerseite zeigt. Dann mit der Wellenschraube M2 von unten festziehen, der Kopf sitzt in der Senkung.
3. Sehne zuschneiden (Längen siehe Stückliste). Ein Ende mit dem Feuerzeug verschmelzen. Durch das Querloch in der Rille einfädeln, unten aus dem Längsloch heraus, doppelt verknoten und den Knoten in die Tasche ziehen.

## 4. Servos in die Schale
1. Die 4 Finger-Servos und das Daumen-Servo von hinten (Deckelseite) einsetzen. Die Rollen liegen dabei unten in ihren Taschen.
2. Mit den beiliegenden Schrauben M2 auf den Stegen befestigen.
3. Die Sehnen durch die Kanäle in der Vorderwand nach außen ziehen. Die Daumensehne kommt durch den PTFE-Kanal unten heraus.

## 5. Daumenbock
- PTFE-Schlauch (1 × 2 mm) durch den Kanal im Daumenbock und weiter bis zur Daumenrolle schieben. Bündig abschneiden.
- Bock von außen an den Boden halten und mit 2 × M2.5 × 6 Linsenkopf **von innen** festschrauben. Der Kopf darf höchstens 2 mm hoch sein, darüber liegt das Zeigefinger-Servo.

## 6. Finger
Je Finger von hinten nach vorne:
1. Stifte zuschneiden (Längen siehe Stückliste). Enden entgraten.
2. Grundglied in den Lagerbock stecken und den Stift einschlagen. Dann Mittelglied und Endglied genauso.
3. Sehne durch den Kanal auf der **Handflächenseite** aller Glieder bis zur Kuppe fädeln. Dort durch eines der beiden senkrechten Löcher nach oben führen, durch das andere wieder zurück, und verknoten.
4. Gummischnur auf dem **Rücken**: Knoten in der Mulde der Kuppe, durch die oberen Kanäle nach hinten, im Lagerbock senkrecht hoch und verknoten. Die Spannung so wählen, dass der Finger ohne Sehnenzug gerade steht.
5. Sehne bei gestrecktem Finger und Servo auf 0° leicht vorspannen, dann an der Rolle nachknoten.

## 7. Elektronik
- **ESP32-C3 SuperMini** in die Elektronik-Tasche. Die 5 Servo-Signale auf GPIO 3, 4, 5, 6, 7 (LEDC PWM 50 Hz; GPIO 2, 8, 9 sind Boot-Pins, meiden).
- **5 V vom Step-down (am Arm-Fuß) über 2 × 0.5 mm²** zur Hand. Das ist nicht der 5-V-Pin des Arm-Controllers: 5 Servos ziehen beim Anlauf bis ~3 A.
- Die Masse von Step-down, ESP32 und Servos verbinden.
- Kabel am Arm entlang mit Kabelbindern führen. Genug Schlaufe an jedem Gelenk lassen, besonders am Roll-Gelenk (Drehbereich MESSEN).
- **MESSEN:** Kabelweg am Arm.

## 8. An den Arm
1. Original-Greifer abbauen (Greiferplatte mit 4 Schrauben, Greiferservo, Backe). **Die Mittelschraube des Roll-Horns bleibt drin.**
2. Hand mit 4 × M3 × 6 auf das Roll-Horn schrauben. Der Kopf der Mittelschraube verschwindet im Mittelloch Ø11 des Flansches.
3. Deckel mit 6 × M2.5 × 8 schließen.

## 9. Erster Test
1. Jeden Finger einzeln langsam von 0 bis 180° fahren und dabei beobachten, ob er klemmt oder die Sehne rutscht.
2. Danach den Spitzgriff (Daumen 20 %, Zeigefinger 60 %) und eine Faust.
3. Erst dann mit dem Arm bewegen. Die Hand wiegt 178 g bei 200 g Nutzlast, langsame Bewegungen.
