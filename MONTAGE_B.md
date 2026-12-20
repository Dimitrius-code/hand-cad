# Montage Hand B, schlank (RoArm-M3-Pro)

Teile und Mengen: `STUECKLISTE_B.md`. Druckdateien: `export/stl_b/` (25 Teile). Gesamtmodell: `export/hand_b_komplett.step`.
Werkzeug: Lötkolben mit Einschmelzspitze, Seitenschneider, Feile, kleiner Hammer, Inbus 2, Schraubendreher PH1, Feuerzeug, Sekundenkleber.

## 0. Probedruck zuerst
Drucke erst **`glied_zeige_1`, `glied_zeige_2`, eine Rolle und ein Stück Schale mit Haken** (im Slicer zuschneiden). Dann prüfen:
- Stift Ø2 geht stramm in die Gabel und dreht leicht in der Zunge. Die Stiftlöcher sind auf einer Seite (+Y) mit 0.8 mm Haut geschlossen. Den Stift von der offenen Seite einpressen, bis er an der Haut anliegt.
- Die Rolle sitzt stramm auf der Servoverzahnung.
- Der Haken an der Schale federt ein wenig und rastet in die Nut im Deckel.
- **MESSEN** am echten MG90S: Gehäusemaße und Wellenlage. Die Servos sitzen ohne Laschen in Taschen, deshalb zählt hier jeder Zehntelmillimeter.

## 1. Drucken
PETG, Düse 0.4, Einstellungen siehe Stückliste. Farben: Schale, Deckel und Ballen weiß, Glieder schwarz, Streifen und Ring orange.
- **Schale:** Öffnung nach oben, die Haken stehen nach oben. Stützen nur unter der Knöchel-Kappe.
- **Deckel:** Rand auf der Platte. Baumstützen innen unter der Deckelfläche.
- **Ballen** (`daumen_bock`): die flache Seite, die an der Handfläche anliegt, auf die Platte.
- **Glieder:** auf der Seite, die Stiftlöcher offen nach unten. Sie sind schon um die Verjüngung gekippt. Die Kuppen haben dafür eine 0.5-mm-Abflachung auf der Kleinfingerseite.
- **Rollen und Ring:** flach, keine Stützen.

Nacharbeit: Stützen entfernen und Gelenkflächen entgraten. Die Sehnenkanäle mit einem 1.6er-Bohrer von Hand durchdrehen.

## 2. Einschmelzmuttern M2.5 × 4 (5 Stück)
- 3 in die Dome der Schale (Kleinfingerseite hinten 2 ×, vorne Mitte 1 ×) für den Deckel.
- 2 **von unten** in den Boden der Schale, unter dem Zeigefinger-Servo, für den Ballen.

Langsam und senkrecht einsetzen, bis sie bündig sind. Über den Bodenlöchern bleiben nur 1.2 mm bis zur Servotasche, also nicht zu tief drücken.

## 3. Laschen ab, Rollen auf
1. An allen 5 MG90S die Befestigungslaschen mit dem Seitenschneider abknipsen und plan feilen.
2. Servo auf Mitte stellen (1500 µs) und die Rolle aufpressen. Dabei soll das Ankerloch zur Fingerseite zeigen.
3. Sehne zuschneiden (Längen siehe Stückliste), ein Ende mit dem Feuerzeug verschmelzen, durch das Ankerloch fädeln und verknoten.

## 4. Servos in die Schale
- Die Servos liegen flach in drei Reihen: vorne Mittel- und Ringfinger, in der Mitte Zeige- und Kleinfinger, hinten der Daumen.
- Jedes Servo in seine Tasche drücken. Sie halten durch Klemmung, und der Deckel drückt sie zusätzlich von oben.
- Die Sehnen durch die Kanäle nach vorne zu den Fingern führen. Die Daumensehne läuft durch den PTFE-Kanal (Schlauch 1 × 2 mm) im Ballen.

## 5. Ballen (Daumen)
1. PTFE-Schlauch durch den Kanal im Ballen schieben und bündig abschneiden.
2. Ballen von unten an die Handfläche halten und mit **2 × M2.5 × 6 Zylinderkopf (Inbus) von unten** durch die beiden Tunnel festschrauben.
3. Daumen-Grundglied in den Lagerbock am Ballen stecken. Den Stift durch das seitliche Loch im Ballen einpressen.

## 6. Finger
Für jeden Finger von hinten nach vorne:
1. Stifte zuschneiden (Längen siehe Stückliste) und die Enden entgraten.
2. Grundglied in den Lagerbock unter der Knöchel-Kappe stecken und den Stift von der offenen Seite einpressen. Mittel- und Endglied genauso.
3. Sehne durch den Kanal auf der **Handflächenseite** bis zur Kuppe fädeln, durch die beiden senkrechten Löcher schlaufen und verknoten.
4. Gummischnur auf dem **Rücken** zurück zur Kappe führen und dort verknoten. Die Spannung so wählen, dass der Finger ohne Sehnenzug gerade steht.
5. Sehne bei gestrecktem Finger und Servo auf 0° leicht vorspannen, dann an der Rolle nachknoten.

## 7. Elektronik
- **ESP32-C3 SuperMini** in die Elektronik-Tasche hinten auf der Kleinfingerseite. Servo-Signale auf GPIO 3, 4, 5, 6, 7 (LEDC 50 Hz). GPIO 2, 8 und 9 meiden, das sind Boot-Pins.
- **5 V vom Step-down am Arm-Fuß über 2 × 0.5 mm²**, nicht vom 5-V-Pin des Arm-Controllers. Beim Anlauf ziehen die Servos bis ~3 A.
- Masse von Step-down, ESP32 und Servos verbinden. Das Kabel mit Schlaufen am Arm entlangführen (Kabelweg **MESSEN**).

## 7b. Sensoren (Anschlussplan: `SENSORIK_B.md`)
- **Poti-Abgriff:** Jedes MG90S unten öffnen (4 Schrauben). Eine Litze an den **Mittelkontakt** des Potis löten und neben dem Kabel durch die Gehäusefuge führen, dann wieder zuschrauben. Das geht am besten vor Schritt 3.
- **FSR:** Kraftsensor mit doppelseitigem Klebeband (dünn) in den runden Sitz der Kuppe kleben, die Fahne in der Rille zur Daumenseite. Die Litzen an die Lötfahnen löten und mit Schrumpfschlauch isolieren.
- Die Litzen in der Nut auf der Daumenseite der Glieder verlegen und mit wenig Sekundenkleber fixieren. **An jedem Gelenk eine kleine Schlaufe lassen** und den Finger einmal ganz beugen, bevor der Kleber anzieht.
- Zeigefinger: durch das Loch im Lagerbock in die Hand. Daumen: durch den Ballen und den Boden nach oben.
- Das TPU-Pad zuletzt mit einem Tropfen Kleber am Rand aufsetzen, nicht flächig, sonst misst der FSR die Klebespannung.
- Die Sehnen-Knoten von Daumen und Zeigefinger sitzen auf dem **Rücken** der Kuppe (Tasche von oben), unten ist der Sensor.

## 8. Deckel schließen
1. Deckel schräg halten, mit der **Daumenseite zuerst**, etwa 1 mm nach außen versetzt.
2. Nach innen schieben, bis die zwei Nasen der Schalenhaken in die Nut des Deckels greifen.
3. Kleinfingerseite zuklappen und mit **3 × M2.5 × 8 Linsenkopf** verschrauben. Die Köpfe sitzen versenkt.
4. Akzentstreifen in die Rille im Deckel und Akzentring an den Hals kleben (Sekundenkleber, sparsam).

## 9. An den Arm
1. Originalgreifer abbauen. **Die Mittelschraube des Roll-Horns bleibt drin.**
2. Hand mit 4 × M3 × 6 auf das Roll-Horn schrauben.

## 10. Erster Test
1. Jeden Finger einzeln langsam von 0 bis 180° fahren und auf Klemmen oder rutschende Sehnen achten.
2. Spitzgriff (Daumen 20 %, Zeigefinger 60 %), dann eine Faust und einen Zylinder um Ø32.
3. Erst dann mit dem Arm bewegen. Die Hand wiegt rechnerisch **199 g** bei 200 g Nutzlast laut Waveshare. Also langsam fahren und die echte Tragkraft **MESSEN** (vorher den abgebauten Greifer wiegen).
