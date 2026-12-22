# Eine Banane um 2 cm in +X versetzen

Das Programm greift bei **(X, Y)** und legt auf derselben Fläche bei **(X + 20 mm, Y)** ab. Die Verschiebung bezieht sich auf die UR-Basis. Die Kamera kann dabei gedreht montiert sein. Der Pfeil im Bild zeigt die berechnete Richtung.

## Schnellstart mit einem roten Würfel

**Du brauchst keinen Ausdruck.** Der Würfel liefert nacheinander drei Messpunkte. Drei vorhandene Details der Zelle helfen später zu erkennen, ob sich die Kamera verschoben hat.

1. Entpacke `Banane_2cm.zip` in deinen bisherigen Projektordner `PiUR_Pi5_v12_1`. Dort liegen danach `.venv`, `setup.sh` und der Ordner `Banane_2cm` nebeneinander. Aktualisiere alle Python-Dateien gemeinsam bei beendetem Programm. Behalte vorhandene JSON-Dateien und Sperrdateien. Im ZIP sind keine Messwerte deiner Zelle enthalten.
2. Richte das Camera Module 3 senkrecht nach unten. Wähle eine ebene Fläche. Die **Würfeloberseite** sollte auf Höhe der später im Bild ausgewerteten Bananenoberseite liegen. Höhenunterschiede können den berechneten Greifpunkt seitlich verschieben. Wähle bei Bedarf eine passende Würfelgröße.
3. Starte im Terminal am grafischen Pi-Desktop aus dem bisherigen Projektordner die Kalibrierung.

```bash
source .venv/bin/activate
cd Banane_2cm
python3 afcal.py
```

Der Kalibrierablauf sendet **keine Bewegungs- oder Greiferbefehle**. Wenn du X und Y von Hand eingibst, braucht er weder RTDE noch YOLO. Sichere die Zelle nach eurem Einrichtverfahren, bevor du den Würfel platzierst oder umsetzt.

## Schritt 1 · Drei feste Details der Zelle auswählen

Die Kamera zeigt ein Standbild. Wähle **F1, F2, F3** per Mausklick an drei gut verteilten, kontrastreichen Stellen, etwa einer Schraube, einer markanten Ecke eines Halters und einer Aussparung. Sie müssen relativ zur UR-Basis fest bleiben und bei der Aufnahme sichtbar sein. Wähle keine Teile des Arms, der Kamera, des Würfels oder einer beweglichen Unterlage. Gleichförmige Kanten und sich wiederholende Muster sind ungeeignet.

Halte mindestens 40 Bildpixel Abstand zum Bildrand und 76 Pixel zwischen den Merkmalsmitten. Die grünen Kreuze helfen bei der Kontrolle. **Leertaste** übernimmt die Auswahl, **Z** entfernt den letzten Klick, **R** nimmt ein neues Bild auf. Für F1 bis F3 brauchst du keine Roboterkoordinaten.

## Schritt 2 · Denselben Würfel dreimal messen

Verteile **P1, P2, P3** als großes Dreieck. Beide Punkte, der spätere Griff und die Ablage 20 mm weiter in Basis-X, müssen im Dreieck liegen. Die Würfelpositionen müssen nicht mit F1 bis F3 übereinstimmen. Andere rote Quadrate aus dem Bild entfernen. Die Kamera braucht eine flächig rote, annähernd quadratische Oberseite von mindestens 20 Pixeln Kantenlänge. Die Farberkennung kann rote Seitenflächen für einen Teil der Oberseite halten. Kontrolliere das Kreuz vor jeder Übernahme.

1. Stelle den Würfel auf P1. Die Kamera sucht seine rote Fläche. Bei **5/5** muss das Kreuz auf der Mitte der Oberseite liegen. Drücke die **Leertaste**, um das Bild festzuhalten.
2. Gib **im Kamerafenster** die zu dieser Mitte gehörenden X- und Y-Werte aus dem **Basiskoordinatensystem des UR3e in Millimetern** ein. Trenne beide Zahlen mit einem Leerzeichen. Dezimalpunkt und Komma funktionieren. Es werden weder Z noch Orientierung benötigt.
3. Alternativ liest **T** die aktuelle TCP-Position des stillstehenden UR3e. Verwende T nur, wenn der kalibrierte TCP im Rahmen eures freigegebenen Einrichtverfahrens exakt über der Würfelmitte steht. Das Programm kennt diesen Zusammenhang nicht und fährt den Würfel nicht an. Es prüft zwei Istwerte bei gestopptem Programm und zeigt X, Y und die Seriennummer. Gleiche die Werte mit dem Bediengerät ab. Bei einem Lesefehler kannst du die gemessenen X/Y manuell eingeben.
4. Übernimm die Zahlen mit **Enter**. Lass den Würfel noch liegen. Für das Kontrollbild müssen Würfel und F1 bis F3 wieder frei sichtbar sein. Die Software prüft fünf neue Bilder. Bei verrutschtem Würfel mit **R** diesen Punkt neu messen.
5. Erst wenn **P2** erscheint, den Würfel umsetzen. Wiederhole die Messung für P2 und P3. In der Liveansicht löscht **Z** den letzten fertigen Messpunkt.
6. Entferne den Würfel erst beim Bildschirm **Abschluss**. Prüfe das Dreieck und die eingeblendeten X/Y-Werte. **S** speichert die Kalibrierung. **Q** bricht ab und lässt die Neukalibrierung für den nächsten Start offen.

## Schritt 3 · Überprüfen und Banane erkennen

```bash
python3 banane.py --check
python3 banane.py
```

Der Startcheck prüft die Schnittstellen, zeigt Start und Ziel der Testfahrt und lädt bei Bedarf einmalig das YOLOv8-Modell. Die Vorschau startet auch ohne Auftrag. Beide Schritte lösen für sich keine Bewegung aus.

Bei **3/3 fest** kannst du im Dreieck weitere, separat vermessene Punkte anklicken. Lies die berechneten X/Y-Werte im Terminal ab und vergleiche sie mit der wirklichen Position. Prüfe besonders die Umgebung von Griff und Ablage. Drei Kalibrierpunkte allein belegen keine Genauigkeit. Falsche Zahlen oder vertauschte Achsen können trotz plausiblem Dreieck unbemerkt bleiben. Bei Abweichungen vor einer Fahrt neu einmessen.

Das Programm speichert die drei Punktpaare, Kameraeinstellungen, Bildkoordinaten von F1 bis F3 und drei Bildausschnitte von je 49 × 49 Pixeln in `afcal.json`. Die Kamera braucht den Würfel danach nicht mehr. Die separat gespeicherte `roboter.json` bleibt erhalten. Nach jeder Neukalibrierung muss das Greifprofil mit **E** erneut aufgenommen werden.

**Beim nächsten Start** reicht `python3 banane.py`. Fehlt die Kalibrierung, startet der Würfelablauf automatisch. Eine gültige Kalibrierung aus der älteren Version bleibt verwendbar. Für den Wechsel zum Würfel direkt `python3 afcal.py` ausführen oder **K** drücken. Die frühere Methode für drei dauerhaft eingemessene Marken bleibt optional über `python3 afcal.py --marken` verfügbar.

**Was das Ergebnis bedeutet**

- **[OK]** Die jeweilige Prüfung war erfolgreich. Prüfe die tatsächliche Öffnung und den Leerzustand des Greifers vor Ort. Eine Positionsmeldung allein belegt beides nicht.
- **[INFO]** Eine fehlende Kalibrierung oder ein fehlendes Greifprofil ist beim ersten Start normal. Auch ohne Banane kann der Modelltest erfolgreich sein.
- **[PRÜFEN]** Die Zeile darunter zeigt die nächste Maßnahme. Die restlichen Prüfungen laufen weiter. Der Startcheck ändert weder die Kalibrierung noch das Greifprofil und gibt keine Fahrt frei.

| Was du jetzt testen willst | Befehl im Ordner Banane_2cm | Was geschieht |
|---|---|---|
| Nur die aktuelle Roboterpose | `python3 testbewegung.py --vorschau` | Liest den TCP und zeigt das Ziel. Keine Bewegung. |
| Leere Testfahrt bei freigegebener Bahn | `python3 testbewegung.py` | Erst nach `TEST` um 20 mm in Basis-X. Zurück nur nach `ZURUECK`. |
| Kamera und Banane | `python3 banane.py` | Beim ersten Start F1 bis F3 wählen und P1 bis P3 mit dem Würfel einmessen. Danach Vorschau mit **3/3** und bei stabiler Banane **5/5**. |
| Greifprofil einmal einlernen | **E** im Kamerafenster | Zwei am Bediengerät hergestellte Istzustände auslesen. Anschließend den Startzustand wiederherstellen und die Vorschau neu starten. |
| Einmal greifen und ablegen | **G** im Kamerafenster | Koordinaten prüfen. Erst nach `GREIFEN` folgen die letzten Prüfungen und bei Erfolg ein realer Zyklus. |

### Wenn etwas fehlt

- **Pakete** · Nur falls die Kamera- oder RTDE-Pakete fehlen, im bisherigen Projektordner mit dessen `setup.sh` bei Internetzugang `bash setup.sh --kamera --rtde` ausführen. In der dortigen `kamera.json` muss der Anschluss auf `csi` stehen. Dann den Startcheck im richtigen Ordner wiederholen.
- **Modell** · Der frühere PiUR-Standard `yolo11n-seg.pt` bleibt unberührt. Für dieses Programm wird [yolov8n-seg.pt](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolov8n-seg.pt) benötigt. Für den Offline-Start diese Datei vorab in `Banane_2cm` legen. Andernfalls lädt das Programm sie selbst und prüft beim Download die Prüfsumme. Nur vertrauenswürdige Modellgewichte verwenden.
- **Roboter** · IP `192.168.1.100`, Dashboard-Port 29999, RTDE-Port 30004. Fernbetrieb, eingeschalteter und betriebsbereiter UR3e, Programm gestoppt. PolyScope 5 ab 5.11 ist für das Auslesen der Trägheitswerte nötig. Kein zusätzliches URP starten.
- **Greifer** · Robotiq-URCap auf Port 63352, ein aktivierter 2F-85. Der Check liest neun Werte. Bei `?` Greifer-ID und URCap prüfen. Bei `GTO=0` liegt kein bestätigter Positionierzustand vor. Die geprüfte offene Ausgangsposition am Bediengerät nach dem Einrichtverfahren der Zelle herstellen. Keine Werte erfinden.
- **Kamera** · Andere Kameraprogramme schließen. Mit `rpicam-hello --list-cameras` prüfen, ob die erste Kamera ein IMX708 ist. Bei Fokusproblemen ein kontrastreiches Motiv in die Bildmitte auf die Messebene legen. F1 bis F3 frei lassen.

## Den Arm zuerst ohne Kamera testen

Für den Armtest genügt auch die einzelne Datei `testbewegung.py`. Der Test benötigt keine Kalibrierung, Bildmarken oder YOLO. Er sendet keine Greiferbefehle. Der montierte Greifer bewegt sich mit dem Arm mit und muss leer sein.

Mit `python3 testbewegung.py --demo` kannst du die Rechnung auch ganz ohne Roboterverbindung ansehen. Für die echte Fahrt brauchst du `ur_rtde==1.6.6`, den UR3e unter `192.168.1.100` mit PolyScope 5 ab 5.11, Fernbetrieb und ein gestopptes Programm.

**Vor der Fahrt** muss die verantwortliche Fachperson an der Zelle die Schutzfunktionen und die vollständige Bahn für Arm und Werkzeug einschließlich Anhalteweg geprüft haben. Stelle sicher, dass TCP, leere Werkzeuglast und Seriennummer stimmen, der Pi die alleinige Steuerung hat und niemand im Gefahrenbereich ist. Die Software erkennt keine Hindernisse.

```bash
python3 testbewegung.py
```

1. Kontrolliere die angezeigte Istpose und das Ziel. Mit **Enter** beendest du den Test ohne Bewegung. Erst **TEST** und Enter laden das Steuerungsskript und erlauben eine einzelne lineare Bewegung um **+20 mm in Basis-X**. Y, Z und die Werkzeugausrichtung bleiben gleich.
2. Der Arm hält am Ziel. Vergleiche die Istwerte mit dem Soll. Gib nur bei erneut geprüfter Rückbahn **ZURUECK** ein, um zur ursprünglichen absoluten Startpose zurückzufahren. Enter allein beendet den Test am Ziel. Jede Bestätigung gilt 45 Sekunden.
3. Ein erneuter Aufruf berechnet die 20 mm von der dann aktuellen Position aus. Das kann zu weiteren Bewegungen in +X führen. Vor dem Bananenprogramm muss der Roboter wieder an seiner eingelernten Startpose stehen.

Im Paket ist `python3 banane.py --test` gleichwertig. Die Sollgeschwindigkeit für den Armtest beträgt 10 mm/s, die Beschleunigung 30 mm/s². Der betriebliche Stoppversuch verwendet 0,5 m/s². Prüfe diese Werte vor Ort. Bei Fehlern gibt es keine automatische Rückfahrt. Verwende die Schutzeinrichtungen der Zelle. Die Tastatur ist kein Not-Halt. Bei ungeklärtem Ablauf bleiben Sperrdateien bestehen. Vor Ort prüfen und das Wiederanlaufverfahren der Zelle anwenden.

## Was die Kamera automatisch prüft

| Anzeige | Was du tun kannst |
|---|---|
| **3/3 fest** | Alle drei Positionen stimmen innerhalb der Prüftoleranz. Die Bananenerkennung läuft. |
| **GESPERRT** und eine Marke ist unklar | Sicht, Beleuchtung und Fokus prüfen. Wenn alle drei Marken wieder passen, beginnt die Erkennung von selbst. |
| **GESPERRT** und eine Marke ist verschoben | Kamerabefestigung und Markierungen prüfen. Bei geänderter Kameraposition **K** drücken und die Einrichtung mit dem Würfel wiederholen. |

Der Vergleich läuft in jedem Vorschaubild und erneut vor dem ersten Fahrbefehl. Die Fahrt wird bei einer unklaren Zuordnung oder einem erkannten Versatz von mehr als 3 Pixeln oder mehr als 2 mm in der Messebene gesperrt. Die Werte sind Softwaretoleranzen. Das Programm verschiebt die Kalibrierung nie selbst. Eine unterbrochene Neukalibrierung wird beim nächsten Start neu begonnen.

Der Bildvergleich kann Teilabdeckungen oder gemeinsam mit der Kamera verschobene Referenzen übersehen. Er überwacht keine laufende Bewegung und ist keine Sicherheitsfunktion. Bei Änderungen am Aufbau die Zuordnung und die Bahn vor Ort prüfen.

## Bedienung im Kamerafenster

Eine einzelne Banane flach hinlegen. Das rote Kreuz zeigt den Griffvorschlag, der blaue Kreis die Ablage. Bei **5/5** ist die Erkennung über fünf Bilder stabil.

| Taste | Funktion |
|---|---|
| **K** | Kamera neu kalibrieren. Funktioniert auch ohne Banane und bei gesperrtem Griff. |
| **Q** | Vorschau beenden. Ohne weitere Eingabe bleibt der Roboter unberührt. |
| **E** | Einmalig zwei geprüfte Zustände auslesen. Folge den Hinweisen im Terminal. Das Programm sendet dabei keine Bewegungsbefehle. |
| **G** | Nach dem Einrichten beide Zielkoordinaten prüfen. Nur die zusätzliche Eingabe `GREIFEN` im Terminal kann einen realen Einzelzyklus starten. |

Für **E** die Banane an der erkannten Referenzstelle lassen. Am Bediengerät nach dem freigegebenen Einrichtverfahren zwei Zustände herstellen und im Stillstand übernehmen.

1. **Start** auf geprüfter Transporthöhe, freie Kamerasicht, leerer offener 2F-85, aktives Leerlastprofil.
2. **Griff** am markierten Punkt, gleiche Werkzeugausrichtung, erprobter Griff mit Kontaktmeldung und aktivem beladenem Lastprofil.

Das Programm übernimmt die beiden Höhen, die Griffwerte und die Lastprofile. Die Ablage musst du nicht einlernen. Stelle den Startzustand wieder her und starte `python3 banane.py` erneut. Die Banane darf innerhalb des geprüften Bereichs an einer anderen Position liegen. Form und Ausrichtung müssen zum erprobten Griff passen. Die Finger drehen sich nicht selbständig.

## Vor dem ersten realen Auftrag

Prüfe mit der verantwortlichen Fachperson die Schutzfunktionen, die Anhaltewege und den gesamten Weg einschließlich Greifer, Last und Rückfahrt. Solange die Bahn nicht freigegeben ist, bleibe bei der Kameravorschau. Das Messdreieck und die UR-Grenzprüfung erkennen keine Hindernisse. Die Ablage muss frei und genauso hoch wie die Aufnahme sein.

Der UR3e fährt über den Griffpunkt, senkt ab, schließt, prüft den Kontakt und hebt an. Dann versetzt er die Banane um **+0,020 m in Basis-X**, senkt ab, öffnet, hebt an und fährt leer zum Start zurück. Der tatsächliche Versatz kann durch Rutschen oder Rollen abweichen. Die Anwendung startet keinen zweiten Zyklus. Der RTDE-Treiber kann bei einer Störung eine Verbindung erneut aufbauen und einen Befehl erneut senden. Bei Verbindungsverlust ist ein Stopp per Software nicht gewährleistet.

- Der UR3e ist unter `192.168.1.100` eingetragen. Vorgesehen sind PolyScope 5 ab 5.11, ein aktiver 2F-85 mit Robotiq-URCap auf Port 63352 und `ur_rtde==1.6.6`. Für die Fahrt sind exklusiver Fernbetrieb und ein gestopptes Programm erforderlich. Kein separates URP laden.
- Prüfe den aktiven TCP, beide Lastprofile einschließlich unmittelbarem Lastwechsel, Voröffnung, Fingerkraft und -tempo. Der URCap muss unter anderem POS, PRE, SPE, FOR und OBJ numerisch liefern. Die eingestellte TCP-Geschwindigkeit beträgt 20 mm/s, die Beschleunigung 50 mm/s². Der betriebliche Stoppversuch verwendet 0,5 m/s².
- Bei Störungen die vorgesehenen Schutzeinrichtungen benutzen. Die Tastatur ist kein Not-Halt. Bei ungeklärtem Ablauf bleiben Sperrdateien bestehen. Vor Ort Stillstand, Programm, Last und Greifzustand prüfen. Keine Freigabe durch bloßes Löschen von Sperren erzwingen.

**Software** · Die vorhandene PiUR-Umgebung benötigt NumPy, OpenCV mit grafischer Ausgabe, Picamera2, libcamera und Ultralytics. Die Modellgewichte sind nicht im ZIP enthalten. Der Startcheck prüft den Modellstart anhand einer Aufnahme oder ersatzweise eines leeren Bilds.

[YOLOv8](https://docs.ultralytics.com/models/yolov8/) · [ur_rtde](https://sdurobotics.gitlab.io/ur_rtde/pages/reference/api.html) · [Inbetriebnahme des UR3e](https://www.universal-robots.com/manuals/EN/HTML/SW5_23/Content/prod-usr-man/complianceUR3e/H_g5_sections/safety_g5/commissioning.htm)
