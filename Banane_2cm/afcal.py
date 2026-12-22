#!/usr/bin/env python3
"""Drei-Punkt-Kalibrierung nach afcal.py. Kamera-Pixel ↔ UR-Basis in mm."""
import json
import math
import os
import sys
import time
from uuid import uuid4
from tempfile import NamedTemporaryFile
from contextlib import contextmanager, suppress
from pathlib import Path

import numpy as np
import marken

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "afcal.json"
ROBOT = ROOT / "roboter.json"
PENDING = ROOT / ".afcal_neu"
MARKEN_VERSION = "afcal-v8-20mm"
VERSION = "afcal-wuerfel-v1"
ROBOT_FIELDS = ("start", "griff", "empty", "loaded", "reference",
                "opened", "closed", "ip", "serial")
SIZE = (1280, 960)
NORM = np.linalg.norm


def require(ok, message):
    if not ok:
        raise ValueError(message)


def vector(x, n):
    a = np.asarray(x, dtype=float)
    require(a.shape == (n,) and np.isfinite(a).all(), f"Erwarte {n} endliche Zahlen.")
    return a


class NeuKalibrieren(ValueError):
    """Aktuelle Aufnahme kann nicht mit der gespeicherten Abbildung verwendet werden."""


def write_json(path, data):
    text = json.dumps(data, indent=2, allow_nan=False, ensure_ascii=False) + "\n"
    with NamedTemporaryFile("w", dir=path.parent, encoding="utf-8", delete=False) as f:
        f.write(text)
    Path(f.name).replace(path)


def read_calibration(legacy=False):
    d = json.loads(DATA.read_text(encoding="utf-8"))
    require(isinstance(d, dict) and d.get("version") in (MARKEN_VERSION, VERSION),
            "Unpassende Version von afcal.json.")
    MapXY(d["rows"])
    cam = d["camera"]
    require(isinstance(cam, dict) and cam["size"] == list(SIZE) and isinstance(cam["model"], str)
            and math.isfinite(float(cam["focus"])), "Ungültige Kameradaten.")
    vector(cam["crop"], 4)
    if not legacy:
        require(isinstance(d.get("id"), str) and d["id"], "Neue Markenbilder erforderlich.")
        referenzen(d)
        require(not any(k in d for k in ROBOT_FIELDS), "Altes kombiniertes Profil.")
    return d


def referenzen(d):
    """Bei der Würfelmethode nie P1–P3 als dauerhafte Bildmerkmale verwenden."""
    if d["version"] == VERSION:
        require(d.get("festpunkte") is not None, "Die drei festen Merkmale fehlen.")
        seriennummer = d.get("mess_ur")
        require(seriennummer is None or (isinstance(seriennummer,str) and seriennummer.isascii()
                and seriennummer.isdigit() and 6 <= len(seriennummer) <= 24), "Messroboter ungültig.")
        pruefe_punkte(d["rows"])
        return marken.Pruefung(d["rows"], d.get("muster"), d["festpunkte"])
    require(d["version"] == MARKEN_VERSION and "festpunkte" not in d,
            "Unbekannte Referenzdaten.")
    return marken.Pruefung(d["rows"], d.get("muster"))


def pruefe_punkte(rows):
    a = np.asarray(rows, dtype=float)
    require(a.ndim == 2 and a.shape[1] == 4 and 1 <= len(a) <= 3 and np.isfinite(a).all(),
            "Ein gültiger Messpunkt mit vier Werten ist nötig.")
    for i, p in enumerate(a):
        for q in a[:i]:
            require(NORM(p[2:]-q[2:]) >= 76., "Würfelpositionen weiter auseinander wählen.")
            require(NORM(p[:2]-q[:2]) > 1., "X und Y in mm prüfen. Messpunkte liegen zu dicht.")
    if len(a) == 3:
        feld = MapXY(rows)
        require(np.linalg.cond(feld.matrix[:2]) < 1.5,
                "Starke Verzerrung. X/Y, Kamerawinkel und Zuordnung prüfen.")


def load():
    """Nur das Roboterprofil der aktiven Kamerakalibrierung zulassen."""
    require(not PENDING.exists(), "Neukalibrierung offen. Bitte afcal.py starten.")
    d = read_calibration()
    ident = d.get("id")
    if ROBOT.is_file():
        try:
            profile = json.loads(ROBOT.read_text(encoding="utf-8"))
            if profile.get("kalibrierung") == ident:
                d.update({k: profile[k] for k in ROBOT_FIELDS})
        except (ValueError, KeyError, TypeError, AttributeError):
            print("Roboterprofil nicht lesbar. Bitte über E neu einrichten.")
    return d


def save_robot(d):
    require(not PENDING.exists(), "Neukalibrierung offen.")
    current = read_calibration()
    require(all(current.get(k) == d.get(k) for k in ("version", "id", "rows", "camera", "muster", "festpunkte", "mess_ur")),
            "Kalibrierung hat sich geändert.")
    profile = {k: d[k] for k in ROBOT_FIELDS}
    write_json(ROBOT, dict(kalibrierung=current["id"], **profile))


def begin():
    """Ausstehende Kalibrierung bleibt nach Abbruch gesperrt."""
    if (ROOT / ".banane_offen").exists():
        raise RuntimeError("Roboterauftrag aktiv oder ungeklärt. Erst vor Ort prüfen.")
    PENDING.touch()


def prepare():
    if not DATA.is_file() or PENDING.exists():
        print("Erste Einrichtung mit einem roten Würfel. Zuerst drei feste Merkmale wählen.")
        calibrate()
    else:
        try:
            read_calibration()
        except (ValueError, KeyError, TypeError, np.linalg.LinAlgError, OverflowError):
            print("Markenbilder fehlen oder Kalibrierdaten sind ungültig. Einmal neu kalibrieren.")
            calibrate()
    d = load()
    print("Würfelkalibrierung geladen." if d["version"] == VERSION else
          "Bisherige feste Kalibrierung geladen. K startet die Würfelmethode.", "Roboterprofil geladen." if "griff" in d
          else "E richtet die Greifdaten ein.")
    return d


class MapXY:
    def __init__(self, rows):
        a = np.asarray(rows, dtype=float)
        require(a.shape == (3, 4) and np.isfinite(a).all(), "Drei Punkte mit jeweils vier Zahlen benötigt.")
        xy, uv = a[:, :2], a[:, 2:]
        require(((uv >= 0) & (uv < SIZE)).all(), "Pixel außerhalb des Kamerabilds.")
        for p in (xy, uv):
            edges = p[1:3] - p[0]
            require(np.linalg.cond(edges) < 30 and abs(np.linalg.det(edges)) > 100,
                    "Punkte weiter verteilen. Kein schmales Dreieck, Basiswerte in mm eingeben.")

        self.triangle = uv
        # Wie im Original erst Basis -> Bild, dann die inverse Transformation.
        self.inverse = np.linalg.inv(np.c_[uv, np.ones(3)])
        self.base_inverse = np.linalg.inv(np.c_[xy, np.ones(3)])
        self.forward = np.linalg.solve(np.c_[xy, np.ones(3)], uv)
        self.matrix = np.linalg.inv(np.c_[self.forward, [0., 0., 1.]])[:, :2]

    def inside(self, pixel):
        return bool(np.min(np.r_[pixel, 1.] @ self.inverse) >= -1e-8)

    def contains_mm(self, xy):
        return bool(np.min(np.r_[xy, 1.] @ self.base_inverse) >= -1e-8)

    def xy(self, pixels):
        return np.asarray(pixels) @ self.matrix[:2] + self.matrix[2]

    def pixel(self, xy):
        return np.asarray(xy) @ self.forward[:2] + self.forward[2]


@contextmanager
def camera(settings=None):
    """Picamera2 liefert mit RGB888 die von OpenCV erwartete BGR-Bytefolge."""
    from picamera2 import Picamera2
    from libcamera import controls
    cam = Picamera2(0)
    try:
        cam.configure(cam.create_video_configuration(
            main={"size": SIZE, "format": "RGB888"}, buffer_count=4, queue=False))
        ident = str(cam.camera_properties["Model"])
        require("imx708" in ident.lower(), "Erwarte Camera Module 3 am ersten CSI-Kameraindex.")
        cam.start()
        time.sleep(1.0)
        if settings is None:
            ok = cam.autofocus_cycle(wait=10.0)
            require(ok, "Autofokus fehlgeschlagen. Kontrastreiches Motiv in der Bildmitte auf die Messebene legen.")
            focus = float(cam.capture_metadata(wait=4.0)["LensPosition"])
        else:
            focus = float(settings["focus"])
        require(math.isfinite(focus), "Fokus ungültig.")
        cam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": focus})
        for _ in range(10):
            meta = cam.capture_metadata(wait=4.0)
        current = dict(model=ident, size=list(SIZE), crop=list(meta["ScalerCrop"]), focus=focus)
        if settings is not None and settings != current:
            raise NeuKalibrieren("Kameramodell, Auflösung oder Bildausschnitt geändert.")
        last = 0

        def grab():
            nonlocal last
            try:
                arrays, info = cam.capture_arrays(["main"], wait=4.0)
            except TimeoutError as exc:
                raise RuntimeError("Kein Kamerabild innerhalb von 4 s. CSI-Verbindung prüfen.") from exc
            frame = arrays[0]
            stamp = int(info["SensorTimestamp"])
            now = time.monotonic()
            age = time.clock_gettime(time.CLOCK_BOOTTIME) - stamp / 1e9
            require(stamp > last and -0.02 <= age < 0.8, "Kein frisches Kamerabild.")
            if (frame.shape != (*SIZE[::-1], 3) or frame.dtype != np.uint8
                    or list(info["ScalerCrop"]) != current["crop"]
                    or not abs(float(info["LensPosition"]) - focus) < 0.08):
                raise NeuKalibrieren("Bildausschnitt, Auflösung oder Fokus hat sich geändert.")
            last = stamp
            # Die Auswertung verbraucht einen Teil der drei Sekunden ab Aufnahme.
            grab.valid_until = now + 3.0 - max(0.0, age)
            return frame.copy()
        grab.valid_until = 0.0
    except TimeoutError as exc:
        cam.close()
        raise RuntimeError("Zeitüberschreitung beim Kamerastart. Fokus, Licht und CSI-Verbindung prüfen.") from exc
    except BaseException:
        cam.close()
        raise
    try:
        yield grab, current
    finally:
        cam.close()


def numbers(text):
    return [float(s.replace(",", ".")) for s in text.split()]


def window_closed(cv, title):
    if getattr(cv, "currentUIFramework", lambda: "")() == "WAYLAND":
        return False
    try:
        return cv.getWindowProperty(title, cv.WND_PROP_VISIBLE) == 0
    except cv.error:
        return True


def check_desktop():
    import cv2 as cv
    require(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY"),
            "Kamerafenster vom grafischen Pi-Desktop starten.")
    if hasattr(cv, "currentUIFramework"):
        require(cv.currentUIFramework(), "OpenCV ohne Fensterfunktion. OpenCV mit GUI in der PiUR-Umgebung verwenden.")


def kalibriere_marken():
    import cv2 as cv
    begin()
    old = None
    if DATA.is_file():
        with suppress(ValueError, KeyError, TypeError, np.linalg.LinAlgError, OverflowError):
            previous = read_calibration(legacy=True)
            if previous["version"] == MARKEN_VERSION:
                old = previous
    reuse = False
    if old:
        print("Bisherige Marken in der UR-Basis [mm]")
        for i, row in enumerate(old["rows"], 1):
            print(f"P{i}  X {row[0]:.2f}  Y {row[1]:.2f}")
        reuse = input("Sind alle drei Marken unverändert am Tisch? JA übernimmt deren X/Y > ").strip() == "JA"
        if reuse:
            print("P1, P2, P3 in derselben Reihenfolge anklicken.")
    print("Feste, kontrastreiche Marken P1 bis P3 verwenden. Mindestens 40 Pixel Abstand zum Bildrand.")
    print("Gleiche Messebene wie der sichtbare Greifbereich. X Y in mm im UR-Basissystem.")
    print("P1 bis P3 weit verteilt wählen. Aufnahme und Ablage müssen im Dreieck liegen.")
    with camera() as (grab, settings):
        original = grab()
    frame = original.copy()
    rows = []
    title = "Kalibrierung | Klick auf Punkt | T = alle vier Werte tippen | Q = Abbruch"
    clicked = []

    def click(event, x, y, flags, param):
        if event == cv.EVENT_LBUTTONDOWN:
            clicked.append([round(x*SIZE[0]/896), round(y*SIZE[1]/672)])

    for index, label in enumerate(["P1", "P2", "P3"]):
        cv.namedWindow(title, cv.WINDOW_AUTOSIZE)
        cv.setMouseCallback(title, click)
        clicked.clear()
        show = frame.copy()
        cv.rectangle(show, (0, 0), (360, 31), (34, 30, 21), -1)
        cv.putText(show, label + " anklicken oder T", (12, 24), 0, .76, (105, 220, 255), 2, cv.LINE_AA)
        cv.imshow(title, cv.resize(show, (896, 672), interpolation=cv.INTER_AREA))
        while not clicked:
            key = cv.waitKey(30) & 255
            if key in (ord("t"), ord("T")):
                break
            if key in (27, ord("q"), ord("Q")) or window_closed(cv, title):
                raise KeyboardInterrupt
        pix = clicked[0] if clicked else []
        cv.destroyAllWindows()
        if pix:
            print(label, "Bildpixel", *pix)
        if pix and reuse:
            row = old["rows"][index][:2] + pix
            rows.append(row)
            cv.circle(frame, tuple(pix), 6, (0, 255, 0), 2)
            continue
        fields = "real_x real_y" + ("" if pix else " py_x py_y")
        while True:
            try:
                row = vector(numbers(input(f"{label} im Terminal eingeben ({fields}) > ")) + pix, 4)
                require(((row[2:] >= 0) & (row[2:] < SIZE)).all(), "Pixel außerhalb des Bilds.")
                break
            except ValueError:
                print(f"Bitte {4-len(pix)} gültige Zahlen mit Leerzeichen eingeben. Bildgröße 1280 × 960.")
        rows.append(row.tolist())
        cv.circle(frame, tuple(map(int, row[2:])), 6, (0, 255, 0), 2)

    cv.destroyAllWindows()
    m = MapXY(rows)
    muster = marken.einlernen(original, rows)
    if reuse and old.get("muster"):
        marken.Pruefung(rows, old["muster"]).reihenfolge_pruefen(original)
    print("Umrechnung von Bildpixeln nach UR-Basis [mm]")
    for label, (a, b, c) in zip("XY", m.matrix.T):
        print(f"{label} = {a:.8f} * px {b:+.8f} * py {c:+.8f}")
    print("Die Kalibrierung gilt für diese Kameramontage und Messebene.")
    if DATA.exists():
        require(input("Neue Kamerakalibrierung speichern? JA > ").strip() == "JA", "Abgebrochen.")
        if old is not None and all(k in old for k in ROBOT_FIELDS) and not ROBOT.exists():
            write_json(ROBOT, dict(kalibrierung="vorher", **{k: old[k] for k in ROBOT_FIELDS}))
    write_json(DATA, dict(version=MARKEN_VERSION, id=uuid4().hex, rows=rows, camera=settings, muster=muster))
    PENDING.unlink(missing_ok=True)
    print("afcal.json gespeichert. In der Vorschau weitere bekannte Punkte anklicken und X/Y prüfen.")
    print("Nach einer Neukalibrierung die Greifdaten mit E erneut prüfen und übernehmen.")


def calibrate():
    """Die automatische Ersteinrichtung und K benutzen denselben Würfelablauf."""
    import cv2 as cv
    import wuerfel
    begin()
    vorher = DATA.read_bytes() if DATA.exists() else None
    print("Ohne Ausdruck. Drei feste Ecken oder Schrauben im Standbild anklicken.")
    print("Danach einen roten Würfel nacheinander an drei weit verteilte Stellen setzen.")
    print("Bei 5/5 LEERTASTE. Im Kamerafenster X Y in mm eingeben oder mit T vom UR lesen.")
    print("T liest den tatsächlichen TCP. Nur verwenden, wenn seine X/Y genau zur Würfelmitte gehören.")
    print("Nach ENTER bleibt der Würfel bis zum nächsten Punkt unverändert liegen.", flush=True)
    try:
        with camera() as (grab, settings):
            ui = wuerfel.Anzeige(window_closed)
            punkte, muster, check = wuerfel.feste_punkte(grab, ui)
            rows, nr, bilder = wuerfel.messen(grab, ui, check, pruefe_punkte)
            neu = dict(version=VERSION, id=uuid4().hex, rows=rows, camera=settings,
                       muster=muster, festpunkte=punkte, mess_ur=nr)
            check = referenzen(neu)
            # Auch frühere Aufnahmen gegen die jetzt verfügbare mm-Grenze prüfen.
            for bild in bilder:
                ok, msg = check.pruefen(bild)
                require(ok, msg + ". Kamera oder Zelle während der Kalibrierung verändert.")
            wuerfel.abschluss(grab, ui, check, rows)
        require((DATA.read_bytes() if DATA.exists() else None) == vorher and PENDING.exists(),
                "Kalibrierung parallel geändert. Erneut prüfen.")
        require(not (ROOT / ".banane_offen").exists(), "Auftrag offen. Vor Ort prüfen.")
        write_json(DATA, neu)
        PENDING.unlink(missing_ok=True)
    finally:
        cv.destroyAllWindows()
    print("afcal.json gespeichert. In der Vorschau weitere bekannte Punkte anklicken und X/Y prüfen.")
    print("Greifprofil über E neu aufnehmen. Die festen Merkmale der Zelle müssen sichtbar bleiben.")


def cli():
    import argparse
    parser = argparse.ArgumentParser(description="Kalibrierung mit einem roten Würfel. Keine Fahrbefehle.",
                                     allow_abbrev=False)
    parser.add_argument("--marken", action="store_true", help="Frühere Methode mit drei festen Messpunkten")
    args = parser.parse_args()
    check_desktop()
    if args.marken:
        kalibriere_marken()
    else:
        calibrate()


if __name__ == "__main__":
    try:
        cli()
    except KeyboardInterrupt:
        sys.exit("Kalibrierung abgebrochen. Beim nächsten Start erneut kalibrieren.")
    except Exception as exc:
        sys.exit(f"Kalibrierung abgebrochen. {exc}")
    finally:
        with suppress(Exception):
            import cv2 as cv
            cv.destroyAllWindows()
