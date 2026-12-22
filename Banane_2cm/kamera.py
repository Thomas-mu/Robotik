"""Erkennung genau einer Banane mit YOLOv8 und Live-Vorschau."""
import math
import os
import time
from pathlib import Path

import numpy as np

from afcal import ROOT, NORM, require, window_closed

MODEL = "yolov8n-seg.pt"
URL = "https://github.com/ultralytics/assets/releases/download/v8.3.0/" + MODEL
DIGEST = "a7cd8f929e1903d78a12a48efecab430209f18dc46cb96c3599a5980c63c423c"
FRAMES = 5


def gewichte():
    """Vorhandenes Projektmodell nutzen oder geprüften Original-Download speichern."""
    import hashlib
    from tempfile import NamedTemporaryFile
    from urllib.request import urlopen
    for folder in (ROOT, ROOT / "models", ROOT.parent, ROOT.parent / "models"):
        path = folder / MODEL
        if path.is_file():
            return path
    print(f"Lade {MODEL} einmalig von Ultralytics …", flush=True)
    dest = ROOT / MODEL
    try:
        with urlopen(URL, timeout=20) as response:
            data = response.read(8_000_000)
        require(hashlib.sha256(data).hexdigest() == DIGEST, "Download unvollständig oder Prüfsumme falsch.")
        with NamedTemporaryFile(dir=ROOT, delete=False) as tmp:
            tmp.write(data)
        try:
            os.link(tmp.name, dest)
        finally:
            Path(tmp.name).unlink(missing_ok=True)
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"{exc} Bitte das offizielle Modell {MODEL} in {ROOT} ablegen. {URL}") from exc
    return dest


def detector():
    os.environ["YOLO_AUTOINSTALL"] = "false"
    from ultralytics import YOLO
    path = gewichte()
    print("YOLOv8 lädt", path, flush=True)
    model = YOLO(str(path))
    ids = [k for k, v in model.names.items() if v.lower() == "banana"]
    require(len(ids) == 1 and model.task == "segment", "YOLO-Segmentierungsmodell mit Klasse banana benötigt.")

    def detect(frame):
        return model.predict(frame, classes=ids, conf=0.35, imgsz=640, retina_masks=True,
                             device="cpu", verbose=False)[0]
    return detect


def shape(mask, mapping):
    """Mittlerer Querschnitt der Maske, kein Griff an der leeren Mitte einer Biegung."""
    import cv2 as cv
    count, labels, stats, _ = cv.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    require(count >= 2, "Leere Maske")
    sizes = stats[1:, cv.CC_STAT_AREA]
    require(sizes.sum() <= 1.01 * sizes.max(), "Getrennte Maskenteile")
    y, x = np.nonzero(labels == int(sizes.argmax())+1)
    require(len(x) > 400, "Maske zu klein")
    require(min(x.min(), y.min(), mask.shape[1]-1-x.max(), mask.shape[0]-1-y.max()) > 4,
            "Rand angeschnitten")
    pixels = np.column_stack((x, y))
    plane = pixels if mapping is None else mapping.xy(pixels)
    values, basis = np.linalg.eigh(np.cov(plane.T))
    require(values[0] > 0 and values[1] > 1.5 * values[0], "Laengsrichtung unklar")
    axis = basis[:, 1]
    normal = np.array([-axis[1], axis[0]])
    along = plane @ axis
    length = float(np.ptp(along))
    mid = (along.max() + along.min()) / 2
    band = np.abs(along - mid) <= 0.025 * length
    require(band.sum() > 15, "Querschnitt unklar")
    across = plane[band] @ normal
    width = float(np.ptp(across))
    require(0 < width < length and np.max(np.diff(np.sort(across))) < 0.18 * width,
            "Maske im Griffbereich geteilt")
    center = mid * axis + (across.min() + across.max()) / 2 * normal
    delta = plane - center
    i = np.argmin(np.sum(delta ** 2, axis=1))
    require(NORM(delta[i]) < width * 0.10, "Greifpunkt ausserhalb der Banane")
    uv = pixels[i]
    if mapping is not None:
        require(mapping.inside(uv), "Greifpunkt ausserhalb des Messdreiecks")
    angle = math.degrees(math.atan2(axis[1], axis[0])) % 180
    return uv, np.array([*plane[i], angle, length, width], dtype=float)


def analyze(frame, detect, mapping=None):
    import cv2 as cv
    result = detect(frame)
    if mapping:
        cv.polylines(frame, [mapping.triangle.astype(np.int32)], True, (255, 185, 50), 2)
    for box in result.boxes:
        x, y, x2, y2 = map(int, box.xyxy[0].tolist())
        cv.rectangle(frame, (x, y), (x2, y2), (70, 220, 245), 2)
        cv.putText(frame, f"Banane {float(box.conf[0]):.0%}", (x, max(24, y-9)), 0, .7, (0, 135, 195), 2)
    try:
        n = len(result.boxes)
        require(n == 1, "Keine Banane" if not n else f"{n} Bananen - nur eine verwenden")
        require(result.masks is not None and float(result.boxes.conf[0]) >= 0.65, "Erkennung unsicher")
        mask = result.masks.data[0].cpu().numpy() > .5
        require(mask.shape == frame.shape[:2], "Aufloesung der Maske falsch")
        frame[mask] = (frame[mask] * .6 + np.array([20, 220, 120]) * .4).astype(np.uint8)
        uv, obs = shape(mask, mapping)
        cv.drawMarker(frame, tuple(map(int, uv)), (20, 20, 255), cv.MARKER_CROSS, 30, 3)
        unit = "mm" if mapping else "px"
        return obs, f"X {obs[0]:.1f}   Y {obs[1]:.1f} {unit}   Achse {obs[2]:.1f} Grad"
    except ValueError as exc:
        return None, str(exc)


def angle_gap(a, b):
    return abs((a-b+90) % 180 - 90)


def similar(a, b, mm):
    return (NORM(a[:2]-b[:2]) <= mm and angle_gap(a[2], b[2]) <= 5
            and np.all(np.abs(a[3:] / b[3:] - 1) <= 0.12 + 1e-10))


def beobachten(grab, detect, mapping, positionen, eingerichtet, kontrolle=False, *, pruefung):
    """Erst nach fünf stabilen Bildern einen Punkt zur Entscheidung anbieten."""
    import cv2 as cv
    title = "Banane | YOLOv8 | UR3e"
    history = []
    callback_aktiv = False

    def kontrollpunkt(event, x, y, flags, param):
        if event != cv.EVENT_LBUTTONDOWN or not marken_ok:
            return
        pixel = [(x + .5)*1280/800 - .5, (y + .5)*1068/668 - .5 - 54]
        if mapping.inside(pixel):
            bx, by = mapping.xy(pixel)
            print(f"Kontrollpunkt in der UR-Basis   X {bx:.1f}   Y {by:.1f} mm", flush=True)
        else:
            print("Kontrollpunkt innerhalb des Dreiecks wählen.", flush=True)
    while True:
        t = time.monotonic()
        frame = grab()
        # Immer das unbearbeitete Bild prüfen, vor Erkennung und Einblendungen.
        marken_ok, meldung = pruefung.pruefen(frame)
        if not marken_ok:
            require(not kontrolle, "Markenprüfung fehlgeschlagen. " + meldung + ". Neu kalibrieren.")
            obs, text = None, "GESPERRT   |   " + meldung
        else:
            obs, text = analyze(frame, detect, mapping)
        if time.monotonic() - t > 3:
            obs, text = None, "Bildauswertung zu langsam"
        if obs is not None:
            pick, drop = positionen(*obs[:2])
            if not mapping.contains_mm(drop):
                obs, text = None, "Ablage ausserhalb des Messdreiecks"
            else:
                p, q = (tuple(np.rint(mapping.pixel(x)).astype(int)) for x in (pick, drop))
                cv.arrowedLine(frame, p, q, (255, 220, 30), 4, tipLength=0.25)
                cv.circle(frame, q, 10, (255, 220, 30), 3)
                text = (f"Griff ({pick[0]:.1f}, {pick[1]:.1f})  ->  "
                        f"Ablage ({drop[0]:.1f}, {drop[1]:.1f}) mm")
        if obs is None:
            history.clear()
            require(not kontrolle, text)
        else:
            if not all(similar(obs, old, 2.) for old in history):
                require(not kontrolle, "Banane während der Kontrolle verschoben.")
                history.clear()
            history.append(obs)
            history = history[-FRAMES:]
        ready = len(history) == FRAMES
        if kontrolle:
            if ready:
                return history[-1]
            continue
        pruefung.anzeigen(frame)
        if marken_ok:
            text = f"3/3 fest   |   {text}   |   {len(history)}/{FRAMES}"
            keys = "G  Griff pruefen    E  Einrichten" if eingerichtet else "E  Hoehen und Greifer einrichten"
            keys += "    K  Kalibrieren    Q  Ende    |    X +20 mm"
        else:
            keys = "Sicht auf Referenzen pruefen oder mit K neu kalibrieren      Q  Ende"
        farbe = (125, 244, 148) if ready else (95, 220, 254)
        if not marken_ok:
            farbe = (125, 145, 255)
        # Status und Bedienung außerhalb des Kamerabilds halten.
        view = cv.copyMakeBorder(frame, 54, 54, 0, 0, cv.BORDER_CONSTANT, value=(34, 30, 21))
        cv.putText(view, text, (18, 36), 0, .81, farbe, 2, cv.LINE_AA)
        cv.putText(view, keys, (18, 1050), 0, .82, (255, 255, 255), 2, cv.LINE_AA)
        cv.imshow(title, cv.resize(view, (800, 668), interpolation=cv.INTER_AREA))
        if not callback_aktiv:
            cv.setMouseCallback(title, kontrollpunkt)
            callback_aktiv = True
        key = cv.waitKey(25) & 255
        if key in (ord("q"), ord("Q"), 27) or window_closed(cv, title):
            return "q", None
        if key in (ord("k"), ord("K")):
            return "k", None
        if ready and (key in (ord("E"), ord("e")) or (eingerichtet and key in (ord("G"), ord("g")))):
            cv.destroyAllWindows()
            return chr(key).lower(), obs.copy()
