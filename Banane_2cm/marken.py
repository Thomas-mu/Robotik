"""Vergleich der drei festen Referenzmarken mit dem unveränderten Kalibrierbild."""
from base64 import b64encode, b64decode
import cv2 as cv
import numpy as np

R = 24                           # Halbe Seitenlänge des Bildausschnitts
SEITE = 2*R + 1
RAND = 40
SUCHE = 38                        # Suchradius in Pixeln
MIN_SCORE = 0.82
MAX_PX = 3.0
MAX_MM = 2.0


def _punkte(rows, punkte=None):
    """Feste Bildmerkmale sind unabhängig von den drei beweglichen Würfelpositionen."""
    if punkte is None:
        a = np.asarray(rows, dtype=float)
        if a.shape != (3, 4):
            raise ValueError("Drei vollständige Markenpositionen erforderlich.")
        a = a[:, 2:]
        name = "P"
    else:
        a = np.asarray(punkte, dtype=float)
        name = "F"
    if a.shape != (3, 2) or not np.isfinite(a).all() or np.max(np.abs(a)) > 2000:
        raise ValueError("Drei feste Bildpunkte mit je zwei Pixelkoordinaten nötig.")
    pts = np.rint(a).astype(int)
    for i, (x, y) in enumerate(pts, 1):
        if min(x, y, 1279-x, 959-y) < RAND:
            raise ValueError(f"{name}{i} zu nah am Rand. Mindestens {RAND} Pixel Abstand.")
    if min(np.linalg.norm(p-q) for i,p in enumerate(pts) for q in pts[:i]) < 2*SUCHE:
        raise ValueError("Feste Merkmale weiter auseinander wählen.")
    if punkte is not None and np.linalg.cond(pts[1:] - pts[0]) > 30:
        raise ValueError("Drei feste Merkmale in einem breiten Dreieck wählen.")
    return pts


def _grau(frame):
    if frame.shape != (960, 1280, 3) or frame.dtype != np.uint8:
        raise ValueError("Bildgröße für die Markenprüfung stimmt nicht.")
    return cv.GaussianBlur(cv.cvtColor(frame, cv.COLOR_BGR2GRAY), (3,3), 0)


def einlernen(frame, rows, punkte=None):
    """Speichert nur drei kleine Grauwertfelder, kein vollständiges Kamerafoto."""
    grau = _grau(frame)
    muster = []
    for x, y in _punkte(rows, punkte):
        teil = grau[y-R:y+R+1, x-R:x+R+1]
        muster.append(b64encode(teil.tobytes()).decode("ascii"))
    gueltig, meldung = Pruefung(rows, muster, punkte).pruefen(frame)
    if not gueltig:
        raise ValueError("Marken nicht eindeutig erkennbar. " + meldung)
    return muster


class Pruefung:
    def __init__(self, rows, muster, punkte=None):
        self.punkte = _punkte(rows, punkte)
        self.name = "F" if punkte is not None else "P"
        if not isinstance(muster, list) or len(muster) != 3:
            raise ValueError("Die drei gespeicherten Bildmarken fehlen.")
        self.vorlagen = []
        for i, daten in enumerate(muster, 1):
            if not isinstance(daten, str) or len(daten) > 4000:
                raise ValueError(f"Ungültige Referenz {self.name}{i}.")
            bild = np.frombuffer(b64decode(daten, validate=True), np.uint8).reshape(SEITE, SEITE)
            if bild.std() < 15 or bild[R-9:R+10, R-9:R+10].std() < 12:
                raise ValueError(f"{self.name}{i} hat zu wenig Kontrast. Deutliche Ecke wählen.")
            self.vorlagen.append(bild)
        # Beim Einlernen vor P1 gibt es noch keinen Maßstab. Vor dem Speichern
        # und bei jeder späteren Verwendung gelten BEIDE Versatzgrenzen.
        self.mm_pro_pixel = None
        if rows is not None:
            a = np.asarray(rows, dtype=float)
            if a.shape != (3,4) or not np.isfinite(a).all():
                raise ValueError("Ungültige Kalibrierung für die Bildkontrolle.")
            self.mm_pro_pixel = np.linalg.solve(a[1:, 2:]-a[0, 2:], a[1:, :2]-a[0, :2])
        self.status = [False]*3

    def reihenfolge_pruefen(self, frame):
        """Bei Übernahme alter X/Y eine deutlich besser passende Fremdmarke abweisen."""
        grau = _grau(frame)
        rand = R + 5
        for i, (x, y) in enumerate(self.punkte):
            feld = grau[y-rand:y+rand+1, x-rand:x+rand+1]
            werte = [cv.matchTemplate(feld, ref, cv.TM_CCOEFF_NORMED).max()
                     for ref in self.vorlagen]
            j = int(np.argmax(werte))
            if j != i and werte[j] > MIN_SCORE and werte[j] - werte[i] > .10:
                raise ValueError(f"P{i+1} sieht aus wie die frühere Marke P{j+1}. "
                                 "Reihenfolge kontrollieren und Kalibrierung wiederholen.")

    def pruefen(self, frame):
        """Niemals nachführen. Eine erkannte Abweichung sperrt den Griff."""
        grau = _grau(frame)
        self.status = [False]*3
        fehler = []
        for i, ((x, y), ref) in enumerate(zip(self.punkte, self.vorlagen)):
            x0, y0 = max(0,x-R-SUCHE), max(0,y-R-SUCHE)
            feld = grau[y0:y+R+SUCHE+1, x0:x+R+SUCHE+1]
            score = cv.matchTemplate(feld, ref, cv.TM_CCOEFF_NORMED)
            _, wert, _, (u, v) = cv.minMaxLoc(score)
            versatz = np.array([x0+u+R-x, y0+v+R-y])
            # Ein zweiter, fast gleich guter Ort macht die Zuordnung mehrdeutig.
            score[max(0,v-5):v+6, max(0,u-5):u+6] = -1
            if (not np.isfinite(wert) or wert < MIN_SCORE or score.max() > wert-0.045
                    or feld[v:v+SEITE, u:u+SEITE].std() < 12):
                fehler.append(f"{self.name}{i+1} unklar")
            elif (np.linalg.norm(versatz) > MAX_PX
                  or (self.mm_pro_pixel is not None and
                      np.linalg.norm(versatz @ self.mm_pro_pixel) > MAX_MM)):
                fehler.append(f"{self.name}{i+1} verschoben")
            else:
                self.status[i] = True
        return not fehler, ", ".join(fehler) if fehler else "3/3 Marken OK"

    def anzeigen(self, frame):
        for i, ((x, y), ok) in enumerate(zip(self.punkte, self.status), 1):
            farbe = (65, 215, 90) if ok else (30, 45, 245)
            cv.rectangle(frame, (x-R, y-R), (x+R, y+R), farbe, 3)
            cv.putText(frame, f"{self.name}{i}", (min(x+26,1234), min(max(75,y+6),892)), 0, .7, farbe, 2)
