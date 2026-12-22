"""Einen Würfel dreimal messen und drei davon unabhängige Bildmerkmale prüfen.

Nur die Taste T liest eine bereits am Bediengerät hergestellte Istpose.
Keine Steuerungsverbindung, keine Greiferbefehle und keine automatische Fahrt.
"""
from collections import deque
import unicodedata

import cv2 as cv
import numpy as np

import marken
import rot

TITEL = "afcal | UR3e | Wuerfel"
B, H, KOPF = 768, 576, 35
DUNKEL = (38, 31, 21)
WEISS, GELB, GRUEN = (245, 245, 245), (75, 215, 255), (136, 239, 110)
ENTER = (10, 13)
ZURUECK = (8, 127)
BILDER = 5


def tcp_lesen():
    """Aktuelle Basis-X/Y in mm. Nur lesend, zwei Stillstandsproben."""
    import testbewegung as arm
    from rtde_receive import RTDEReceiveInterface
    nr = arm.dashboard(remote=False)
    r = RTDEReceiveInterface(arm.IP)
    try:
        a, b = arm.snapshot(r), arm.snapshot(r)
        arm.abgleich(a, b)
        arm.pruefe(np.linalg.norm(np.subtract(a.pose[:3], b.pose[:3])) <= .0002,
                   "TCP während der Messung verändert.")
    finally:
        r.disconnect()
    if arm.dashboard(remote=False) != nr:
        raise ValueError("Roboter während der Messung gewechselt.")
    return [1000.*v for v in b.pose[:2]], nr


def eingabe_mm(text):
    try:
        xy = [float(t.replace(",", ".")) for t in text.split()]
    except ValueError:
        xy = []
    if len(xy) != 2 or not np.isfinite(xy).all():
        raise ValueError("Zwei Zahlen in mm durch ein Leerzeichen trennen.")
    return xy


def druck(text):
    for a,b in (("ä","ae"),("ö","oe"),("ü","ue"),("ß","ss"),("Ä","Ae"),("Ö","Oe"),("Ü","Ue")):
        text = text.replace(a,b)
    return unicodedata.normalize("NFKD", text).encode("ascii","ignore").decode("ascii")


def zeile(view, text, y, farbe):
    text = druck(text)
    w = cv.getTextSize(text, cv.FONT_HERSHEY_SIMPLEX, .59, 1)[0][0]
    faktor = .59 * min(1., (B-24)/max(1, w))
    cv.putText(view, text, (12, y), 0, faktor, farbe, 1, cv.LINE_AA)


def fenster(frame, kopf, status, tasten, bereit=False):
    klein = cv.resize(frame, (B, H), interpolation=cv.INTER_AREA)
    view = cv.copyMakeBorder(klein, KOPF, 66, 0, 0, cv.BORDER_CONSTANT, value=DUNKEL)
    zeile(view, kopf, 27, WEISS)
    zeile(view, status, KOPF+H+24, GRUEN if bereit else GELB)
    zeile(view, tasten, KOPF+H+52, WEISS)
    return view


class Anzeige:
    def __init__(self, geschlossen):
        self.geschlossen = geschlossen
        self.klick = None
        cv.namedWindow(TITEL, cv.WINDOW_AUTOSIZE)
        cv.setMouseCallback(TITEL, self.maus)

    def maus(self, event, x, y, flags, param):
        if event == cv.EVENT_LBUTTONDOWN and 0 <= x < B and KOPF <= y < KOPF+H:
            self.klick = [round((x+.5)*1280/B-.5), round((y-KOPF+.5)*960/H-.5)]

    def zeigen(self, *args):
        self.klick = None
        cv.imshow(TITEL, fenster(*args))
        k = cv.waitKey(30) & 255
        if k in (27,ord("q"),ord("Q")) or self.geschlossen(cv, TITEL):
            raise KeyboardInterrupt
        return k+32 if 65 <= k <= 90 else k


def kreuz(bild, uv, label, farbe):
    x, y = np.rint(uv).astype(int).tolist()
    cv.drawMarker(bild, (x,y), (32,30,20), cv.MARKER_CROSS, 37, 6)
    cv.drawMarker(bild, (x,y), farbe, cv.MARKER_CROSS, 37, 2)
    cv.putText(bild, label, (min(x+20, 1200), max(27, y-18)), 0, .8, (32,30,20), 4, cv.LINE_AA)
    cv.putText(bild, label, (min(x+20, 1200), max(27, y-18)), 0, .8, farbe, 2, cv.LINE_AA)


def feste_punkte(grab, ui):
    """Alle Referenzausschnitte stammen von derselben unveränderten Aufnahme."""
    original, punkte = grab(), []
    fehler = ""
    while True:
        show = original.copy()
        for i, p in enumerate(punkte, 1):
            kreuz(show, p, f"F{i}", GRUEN)
        voll = len(punkte) == 3
        status = ("Auswahl pruefen. Alle drei Merkmale muessen dauerhaft sichtbar bleiben." if voll
                  else f"F{len(punkte)+1} anklicken. Feste Ecke oder Schraube waehlen, keinen Wuerfel.")
        k = ui.zeigen(show, "1 / 2     Drei feste Merkmale der Zelle  |  Standbild",
                      fehler or status, "LEER  Weiter       Z  Zurueck       R  Neues Bild       Q  Abbrechen", voll and not fehler)
        if k == ord("r"):
            original, punkte, fehler = grab(), [], ""
        elif k in (*ZURUECK, ord("z")):
            punkte = punkte[:-1]
            fehler = ""
        elif ui.klick is not None and not voll:
            p = ui.klick
            if min(p[0],p[1],1279-p[0],959-p[1]) < marken.RAND:
                fehler = "Zu nah am Bildrand. Weiter innen klicken."
            elif any(np.linalg.norm(np.subtract(p, q)) < 2*marken.SUCHE for q in punkte):
                fehler = "Merkmale weiter auseinander waehlen."
            else:
                punkte.append(p)
                fehler = ""
        elif k == 32 and voll:
            try:
                muster = marken.einlernen(original, None, punkte)
                check = marken.Pruefung(None, muster, punkte)
                for _ in range(3):
                    ok, msg = check.pruefen(grab())
                    if not ok:
                        raise ValueError(msg)
            except ValueError as exc:
                print("Referenzen erneut wählen.",exc)
                fehler = str(exc) + "  R fuer neues Bild."
            else:
                return punkte, muster, check


class Stabil:
    """Fünf konsistente Zentren, getrennte Aufnahmen für jeden Messpunkt."""
    def __init__(self):
        self.werte = deque(maxlen=BILDER)

    def neu(self, frame, check, rows, seiten, erwartet=None):
        try:
            ok, msg = check.pruefen(frame)
            if not ok:
                raise ValueError(msg + " | Sicht freigeben, bei Kameraversatz neu beginnen.")
            uv, s = rot.erkennen(frame)
            if any(np.linalg.norm(uv-row[2:]) < 76 for row in rows):
                raise ValueError("Wuerfel auf einen weiter entfernten Messpunkt stellen.")
            if any(abs(s/alt-1) > .15 for alt in seiten):
                raise ValueError("Groesse weicht ab. Gleichen Wuerfel auf derselben Ebene verwenden.")
            if erwartet is not None:
                pos, breite = erwartet
                if np.linalg.norm(uv-pos) > 2. or abs(s/breite-1) > .08:
                    raise ValueError("Wuerfel hat sich bewegt. R fuer neue Messung dieses Punktes.")
        except ValueError:
            self.werte.clear()
            raise
        if any(np.linalg.norm(uv-p) > 2. or abs(s/b-1) > .08 for p,b in self.werte):
            self.werte.clear()
        self.werte.append((uv,s))
        return np.median([p for p,_ in self.werte], axis=0), float(np.median([b for _,b in self.werte]))


def koordinaten(ui, show, nr, serial):
    text, hinweis, gelesen = "", "", None
    while True:
        status = ("TCP   X %.2f   Y %.2f mm   |   UR %s" % (*gelesen[0], gelesen[1])
                  if gelesen else "Basis-X Y in mm eingeben   >  " + text + "_")
        k = ui.zeigen(show, f"P{nr}    Standbild  |  Wuerfel liegen lassen  |  T nur bei TCP ueber der Mitte",
                      hinweis or status, "ENTER  Uebernehmen     T  TCP lesen     R  Neu messen     Q  Abbrechen", bool(gelesen))
        if k == ord("r"):
            return None
        if k in ZURUECK:
            text, hinweis, gelesen = text[:-1], "", None
        elif k == ord("t"):
            text, hinweis, gelesen = "", "", None
            try:
                werte, roboter = tcp_lesen()
                if serial and serial != roboter:
                    raise ValueError("Anderer Roboter als bei der letzten Messung.")
                gelesen = werte, roboter
            except Exception as exc:
                print("TCP konnte nicht übernommen werden.",exc,flush=True)
                hinweis = "TCP-Lesefehler. Terminal pruefen, T wiederholen oder X Y in mm eintippen."
        elif k in ENTER:
            try:
                return gelesen if gelesen else (eingabe_mm(text), None)
            except ValueError as exc:
                hinweis = str(exc)
        elif chr(k) in "0123456789-+., " and len(text) < 40:
            hinweis, gelesen = "", None
            text += chr(k)


def messen(grab, ui, check, gueltig):
    rows, seiten, serien, bilder = [], [], [], []
    stabil = Stabil()
    auswahl = None
    fehler = ""
    while len(rows) < 3:
        nr = len(rows)+1
        frame = grab()
        show = frame.copy()
        bereit = False
        try:
            uv, s = stabil.neu(frame, check, rows, seiten, auswahl)
            bereit = len(stabil.werte) == BILDER
            kreuz(show, uv, f"P{nr}", GRUEN if bereit else GELB)
            status = f"P{nr}   Bild ({uv[0]:.1f}, {uv[1]:.1f}) px     {len(stabil.werte)}/{BILDER}"
            if bereit:
                status += "   |   Kreuz mittig auf der Oberseite?"
        except ValueError as exc:
            status = str(exc)
        check.anzeigen(show)
        for i,r in enumerate(rows,1):
            kreuz(show, r[2:], f"P{i}", (255,204,44))
        if auswahl is None:
            titel = f"2 / 2     P{nr} von 3  |  Roten Wuerfel platzieren und ruhig halten"
            tasten = "LEER  Bild fixieren      Z  Letzten Punkt loeschen      Q  Abbrechen"
        else:
            titel = f"P{nr}   Kontrollbild  |  Sicht freigeben, Wuerfel noch liegen lassen"
            tasten = "Bei 5/5 wird der Punkt gespeichert.     R  Neu messen     Q  Abbrechen"
        k = ui.zeigen(show,titel,fehler or status,tasten,bereit and not fehler)
        if k == ord("z") and rows and auswahl is None:
            for seq in (rows,seiten,serien):
                seq.pop()
            del bilder[-2:]
            stabil, fehler = Stabil(), ""
        elif k == ord("r"):
            stabil, auswahl, fehler = Stabil(), None, ""
        elif bereit and auswahl is None and k == 32:
            serial = next((v for v in serien if v), None)
            paar = koordinaten(ui, show, nr, serial)
            stabil, fehler = Stabil(), ""
            if paar is None:
                continue
            xy, seriennummer = paar
            auswahl = uv, s
            fixiert = frame
        elif bereit and auswahl is not None:
            row = [*xy, *auswahl[0].tolist()]
            try:
                gueltig(rows + [row])
            except ValueError as exc:
                print(exc, flush=True)
                fehler = str(exc) + "  LEER zum Wiederholen."
            else:
                rows.append(row)
                seiten.append(auswahl[1])
                serien.append(seriennummer)
                bilder.extend([fixiert,frame])
                print(f"P{nr}   X {xy[0]:.2f}   Y {xy[1]:.2f} mm   Bild {row[2]:.1f} {row[3]:.1f}", flush=True)
            stabil, auswahl = Stabil(), None
    return rows, next((v for v in serien if v), None), bilder


def abschluss(grab, ui, check, rows):
    """Erst bei erneut belegter Sicht auf die festen Merkmale übernehmen."""
    stabil = 0
    while True:
        original = grab()
        ok, msg = check.pruefen(original)
        if ok:
            try:
                rot.erkennen(original)
            except ValueError:
                pass
            else:
                ok, msg = False, "Zum Abschluss den roten Wuerfel entfernen."
        stabil = (stabil+1) if ok else 0
        bereit = stabil >= BILDER
        show = original.copy()
        check.anzeigen(show)
        cv.polylines(show, [np.rint(np.array(rows)[:,2:]).astype(np.int32)], True, (255,190,20), 3)
        for i, (x,y,u,v) in enumerate(rows,1):
            kreuz(show,(u,v),f"P{i}",GELB)
        status = "   |   ".join(f"P{i}  {r[0]:.2f}  {r[1]:.2f}" for i,r in enumerate(rows,1))
        k = ui.zeigen(show,"Abschluss   |   X und Y in mm pruefen   |   Griff und Ablage im Dreieck",
                      status if bereit else msg,
                      "S  Speichern     Danach Greifprofil mit E neu einlernen     Q  Abbrechen",bereit)
        if k == ord('s') and bereit:
            for _ in range(3):
                ok,msg = check.pruefen(grab())
                if not ok:
                    raise ValueError(f"{msg}. Kameraposition prüfen und Kalibrierung wiederholen.")
            return
