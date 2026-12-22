"""Mittelpunkt einer einzelnen roten, quadratischen Fläche in der Draufsicht.

Die Farbmaske erkennt die sichtbare Silhouette. Sie kann weder die Würfelhöhe
noch die Identität des Gegenstands bestimmen. Das Fadenkreuz vor Ort prüfen.
"""
import cv2 as cv
import numpy as np


MIN_SEITE = 20  # Pixel in der Originalaufnahme
RAND = 6


def _quadrat(kontur, maske):
    flaeche = cv.contourArea(kontur)
    if flaeche < .8 * MIN_SEITE**2:
        return None

    ecken = cv.approxPolyDP(kontur, .025 * cv.arcLength(kontur, True), True)
    if len(ecken) != 4 or not cv.isContourConvex(ecken):
        return None
    p = ecken.reshape(4, 2).astype(float)
    kanten = np.roll(p, -1, axis=0) - p
    laengen = np.linalg.norm(kanten, axis=1)
    if laengen.min() < MIN_SEITE or laengen.max() > 1.22 * laengen.min():
        return None
    einheit = kanten / laengen[:, None]
    winkel = (einheit * np.roll(einheit, 1, axis=0)).sum(axis=1)
    if np.max(np.abs(winkel)) > .22:  # annähernd rechte Winkel
        return None

    _, (breite, hoehe), _ = cv.minAreaRect(kontur)
    if flaeche < .87 * breite * hoehe or flaeche < .94 * cv.contourArea(cv.convexHull(kontur)):
        return None
    # Ein roter Rahmen oder ein stark verdeckter Würfel ist ungeeignet.
    x, y, w, h = cv.boundingRect(kontur)
    innen = np.zeros((h, w), np.uint8)
    cv.fillConvexPoly(innen, ecken - (x, y), 255)
    if cv.mean(maske[y:y+h, x:x+w], mask=innen)[0] < .88 * 255:
        return None

    # Der Schnittpunkt der zwei Diagonalen bleibt auch bei leicht
    # perspektivischer Projektion der Mittelpunkt der Würfeloberseite.
    t, _ = np.linalg.solve(np.column_stack((p[2]-p[0], p[1]-p[3])), p[1]-p[0])
    mitte = p[0] + t * (p[2]-p[0])
    return mitte, float(laengen.mean())


def erkennen(frame):
    """Gibt (Mittelpunkt [u,v], mittlere Seitenlänge) in Originalpixeln zurück."""
    if (not isinstance(frame, np.ndarray) or frame.shape != (960, 1280, 3)
            or frame.dtype != np.uint8):
        raise ValueError("Kamerabild mit 1280 x 960 BGR-Pixeln erforderlich.")
    hsv = cv.cvtColor(frame, cv.COLOR_BGR2HSV)
    # Rot liegt auf beiden Seiten des Farbton-Nullpunkts.
    rot = cv.inRange(hsv, (0, 85, 45), (10, 255, 255))
    rot |= cv.inRange(hsv, (170, 85, 45), (179, 255, 255))
    kern = cv.getStructuringElement(cv.MORPH_RECT, (3, 3))
    sauber = cv.morphologyEx(rot, cv.MORPH_OPEN, kern)
    sauber = cv.morphologyEx(sauber, cv.MORPH_CLOSE, kern)
    konturen, _ = cv.findContours(sauber, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    treffer = []
    for kontur in konturen:
        kandidat = _quadrat(kontur, rot)
        if kandidat is not None:
            treffer.append((kandidat, cv.boundingRect(kontur)))
    if not treffer:
        raise ValueError("Kein klares rotes Quadrat. Wuerfel ganz und von oben zeigen.")
    if len(treffer) > 1:
        raise ValueError("Mehrere rote Quadrate. Nur einen Wuerfel zeigen.")
    kandidat, (x, y, w, h) = treffer[0]
    if min(x, y, frame.shape[1]-x-w, frame.shape[0]-y-h) < RAND:
        raise ValueError("Wuerfel zu nah am Bildrand.")
    return kandidat
