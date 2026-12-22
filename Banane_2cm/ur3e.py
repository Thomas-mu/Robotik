"""UR3e, RTDE und Robotiq 2F-85. Steuerung ausschließlich nach Einzelbestätigung."""
import math
import socket
import sys
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np

from afcal import ROOT, MapXY, NORM, require, vector, save_robot, load
from kamera import similar
import testbewegung as arm

IP = arm.IP
LOCK = ROOT / ".banane_offen"
POINTS = ("start", "griff")
SPEED, ACCEL = 0.020, 0.050     # m/s und m/s². Vor Ort prüfen.
WEG = ("oben", "griff", "oben", "ziel_oben", "ablage", "ziel_oben", "start")


def _hand_reference(ref, holding):
    fields = {"pos", "pre", "speed", "force"}
    if (type(holding) is not bool or type(ref) is not dict or set(ref) != fields
            or any(type(x) is not int or not 0 <= x <= 255 for x in ref.values())):
        raise RuntimeError("Greiferdaten ungültig. Vier ganzzahlige Rohwerte von 0 bis 255 nötig.")
    gap = ref["pre"] - ref["pos"]
    if (holding and gap <= 3) or (not holding and abs(gap) > 3):
        raise RuntimeError("Soll- und Istposition passen nicht zum eingelernten Griffzustand.")


def validate_hand(opened, closed):
    _hand_reference(opened, False)
    _hand_reference(closed, True)
    if opened["pos"] + 6 >= closed["pos"]:
        raise RuntimeError("Offene und greifende Fingerposition sind nicht eindeutig getrennt.")


class Hand:
    """Ein aktivierter 2F-85 am Robotiq-URCap. Nur act() sendet einen Stellbefehl."""

    def __init__(self, ip):
        self.ip = ip

    def __enter__(self):
        self.sock = socket.create_connection((self.ip, 63352), timeout=1.0)
        return self

    def __exit__(self, *_):
        self.sock.close()

    def _exchange(self, command, *, ack=False):
        data = b""
        end = time.monotonic() + 0.25
        try:
            self.sock.settimeout(0.25)
            self.sock.sendall((command + "\n").encode("ascii"))
            while len(data) < 32:
                self.sock.settimeout(max(0.001, end - time.monotonic()))
                chunk = self.sock.recv(32 - len(data))
                if not chunk or time.monotonic() > end:
                    break
                data += chunk
                if ack and len(data) >= 3:
                    if data == b"ack":
                        return data
                    break
                if not ack and b"\n" in data:
                    if data.endswith(b"\n") and data.count(b"\n") == 1:
                        return data
                    break
        except OSError as exc:
            raise RuntimeError(f"Robotiq-Verbindung gestört ({command[:7]}).") from exc
        raise RuntimeError(f"Keine eindeutige Robotiq-Bestätigung ({command[:7]}).")

    def _get(self, name):
        parts = self._exchange("GET " + name).split()
        if (len(parts) != 2 or parts[0] != name.encode("ascii") or
                not parts[1].isdigit() or len(parts[1]) > 3 or int(parts[1]) > 255):
            raise RuntimeError(f"Ungültige Robotiq-Antwort für {name}. URCap und Greifer-ID prüfen.")
        return int(parts[1])

    def _healthy(self):
        for name, required in (("FLT", 0), ("ACT", 1), ("STA", 3), ("GTO", 1)):
            value = self._get(name)
            if value != required:
                raise RuntimeError(f"Greifer nicht bereit ({name}={value}, erwartet {required}).")

    def _read_ref(self):
        return dict(pos=self._get("POS"), pre=self._get("PRE"),
                    speed=self._get("SPE"), force=self._get("FOR"))

    def sample(self, holding):
        self._healthy()
        ref = self._read_ref()
        self.check(ref, holding)
        return ref

    def _matches(self, ref, holding):
        actual = self._read_ref()
        _hand_reference(actual, holding)
        if (self._get("OBJ") != (2 if holding else 3) or abs(actual["pos"] - ref["pos"]) > 3
                or any(actual[k] != ref[k] for k in ("pre", "speed", "force"))):
            raise RuntimeError("Greifer weicht von der eingelernten Stellung oder Kontaktmeldung ab.")

    def check(self, ref, holding):
        _hand_reference(ref, holding)
        for i in range(3):
            if i:
                time.sleep(0.05)
            self._healthy()
            self._matches(ref, holding)

    def monitor(self, ref):
        _hand_reference(ref, True)
        if (self._get("OBJ") != 2 or abs(self._get("POS") - ref["pos"]) > 3
                or self._get("GTO") != 1 or self._get("FLT") != 0):
            raise RuntimeError("Greifkontakt beim Transport nicht mehr bestätigt.")

    def act(self, ref, holding, guard):
        _hand_reference(ref, holding)
        self._healthy()
        previous = self._get("PRE")
        if (self._get("OBJ") != (3 if holding else 2) or previous == ref["pre"]
                or (ref["pos"] - self._get("POS")) * (1 if holding else -1) <= 3):
            raise RuntimeError("Unerwartete Ausgangslage des Greifers vor dem Stellbefehl.")
        command = f"SET POS {ref['pre']} SPE {ref['speed']} FOR {ref['force']} GTO 1"
        guard()
        self._exchange(command, ack=True)
        end = time.monotonic() + 5.0
        accepted = False
        stable = 0
        while time.monotonic() < end:
            guard()
            self._healthy()
            echo = self._get("PRE")
            if echo == ref["pre"]:
                accepted = True
                status = self._get("OBJ")
                if status == (2 if holding else 3):
                    self._matches(ref, holding)
                    stable += 1
                    if stable == 3 and time.monotonic() < end:
                        guard()
                        return
                elif status != 0 or stable:
                    raise RuntimeError(f"Greifer hat den erwarteten Kontaktzustand verfehlt (OBJ={status}).")
            elif accepted or echo != previous:
                raise RuntimeError("Unerwartete Sollposition am Greifer.")
            time.sleep(0.05)
        raise RuntimeError("Zeitüberschreitung beim Greifen oder Öffnen. Zustand vor Ort prüfen.")


def dashboard(remote=False):
    return arm.dashboard(remote=remote, ip=IP)


@contextmanager
def receiver():
    from rtde_receive import RTDEReceiveInterface
    r = RTDEReceiveInterface(IP)
    try:
        yield r
    finally:
        r.disconnect()


def fresh(r):
    t = r.getTimestamp()
    time.sleep(.025)
    require(r.isConnected() and 0 < r.getTimestamp() - t < .5, "Veraltete RTDE-Daten.")


def state(r, running=False):
    fresh(r)
    require(r.getRobotMode() == 7 and r.getSafetyStatusBits() in (1, 2)
            and r.getSafetyMode() in (1, 2) and not r.isEmergencyStopped() and not r.isProtectiveStopped(),
            "Roboter oder Sicherheitszustand nicht bereit. An der Zelle prüfen.")
    require(r.getRuntimeState() == (2 if running else 1)
            and r.getRobotStatus() == (3 if running else 1), "Programm- oder Betriebszustand unerwartet.")


def actual(r):
    return vector(r.getActualTCPPose(), 6)


def joints(r):
    return vector(r.getActualQ(), 6)


def payload(r):
    return vector([r.getPayload(), *r.getPayloadCog(), *r.getPayloadInertia()], 10)


def still(r):
    return NORM(vector(r.getActualTCPSpeed(), 6)) < .001 and NORM(vector(r.getActualQd(), 6)) < .002


def pose_close(a, b):
    import cv2 as cv
    a, b = vector(a, 6), vector(b, 6)
    return (NORM(a[:3]-b[:3]) <= .0008
            and NORM(cv.Rodrigues(a[3:])[0] - cv.Rodrigues(b[3:])[0]) < .007)


def verify_at(r, point, load, running=False):
    state(r, running)
    require(still(r) and pose_close(actual(r), point["pose"]), "TCP nicht am erwarteten Punkt oder in Bewegung.")
    require(np.max(np.abs(joints(r)-vector(point["q"], 6))) < .025, "Andere Gelenkstellung als eingelernt.")
    require(np.max(np.abs(payload(r)-vector(load, 10))) < .00002, "Aktive Last stimmt nicht mit Lernwert überein.")


def load_ok(raw):
    a = vector(raw, 10)
    require(0 < a[0] <= 3 and np.max(np.abs(a[4:])) <= 133, "Lastdaten prüfen.")
    ix, iy, iz, xy, xz, yz = a[4:]
    e = np.linalg.eigvalsh([[ix, xy, xz], [xy, iy, yz], [xz, yz, iz]])
    require(e[0] >= -1e-8 and e[2] <= e[0] + e[1] + 1e-8, "Trägheitstensor prüfen.")
    return a


def positionen(x_mm, y_mm):
    """Erst in die Roboterbasis umrechnen, dann entlang der positiven X-Achse ablegen."""
    griff = np.array([x_mm, y_mm], dtype=float)
    ablage = np.array([x_mm + 20.0, y_mm], dtype=float)
    return griff, ablage


def plan(d, obs):
    """X und Y kommen aus YOLOv8 und afcal. Z und Ausrichtung kommen vom UR3e."""
    require(all(k in d for k in POINTS), "Einmal die beiden Höhen mit E aufnehmen.")
    obs = vector(obs, 5)
    ref = vector(d["reference"], 5)
    require(np.all(ref[3:] > 0) and similar(obs, ref, np.inf),
            "Abweichende Fruchtgröße oder Drehung. Wie beim Einrichten ausrichten.")
    validate_hand(d["opened"], d["closed"])
    empty, loaded = load_ok(d["empty"]), load_ok(d["loaded"])
    require(loaded[0] > empty[0] and (NORM(empty[1:4]) == 0) == (NORM(loaded[1:4]) == 0),
            "Lastprofile prüfen.")
    start = vector(d["start"]["pose"], 6)
    taught = vector(d["griff"]["pose"], 6)
    require(start[2] > taught[2] and pose_close(start, np.r_[start[:3], taught[3:]]),
            "Transporthöhe über der Greifhöhe und gleiche Werkzeugausrichtung erforderlich.")
    require(NORM(taught[:2]*1000-ref[:2]) <= 5, "Referenzgriff und Kamera weichen über 5 mm ab.")
    field = MapXY(d["rows"])
    pick, place = positionen(*obs[:2])
    require(field.contains_mm(pick) and field.contains_mm(place), "Griff oder Ablage außerhalb des Messdreiecks.")

    def at(xy_mm, z_m):
        pose = start.copy()
        pose[:2] = xy_mm / 1000.0
        pose[2] = z_m
        return {"pose": pose}

    return {
        "start": {"pose": start.copy(), "q": vector(d["start"]["q"], 6).copy()},
        "oben": at(pick, start[2]),
        "griff": at(pick, taught[2]),
        "ziel_oben": at(place, start[2]),
        "ablage": at(place, taught[2]),
    }


def einrichten(d, obs):
    """Zwei Istzustände erfassen. Weder Bewegungsbefehle noch Greiferbefehle senden."""
    print("Einrichten am Bediengerät. Nur geprüfte Zustände übernehmen.")
    print("Gleiche Ausrichtung für beide Aufnahmen. Banane an der markierten Stelle belassen.")
    setup = dict(d, serial=dashboard(), reference=obs.tolist(), ip=IP)
    require(d.get("mess_ur") in (None, setup["serial"]), "Anderer UR als bei der Würfelkalibrierung.")
    for name in POINTS:
        held = name == "griff"
        text = ("Greifhöhe mit geprüftem Griff und beladenem Lastprofil" if held else
                "Start auf geprüfter Transporthöhe, Greifer offen, leeres Lastprofil")
        input(text + ". Im Stillstand mit Enter auslesen > ")
        require(dashboard() == setup["serial"], "UR gewechselt.")
        with receiver() as r, Hand(IP) as h:
            state(r)
            require(still(r), "Roboter steht nicht still.")
            point = dict(pose=actual(r).tolist(), q=joints(r).tolist())
            active = payload(r).tolist()
            fingers = h.sample(held)
            verify_at(r, point, active)
            print(name, "XYZ [mm]", np.round(1000*np.array(point["pose"][:3]), 2),
                  "Gesamtlast [kg]", active[0], "Greifer", fingers)
            setup[name] = point
            setup["loaded" if held else "empty"] = active
            setup["closed" if held else "opened"] = fingers
    plan(setup, obs)
    require(input("Beide Zustände übernehmen? JA > ").strip() == "JA", "Aufnahme abgebrochen.")
    require(load() == d, "Kalibrierung zwischenzeitlich geändert.")
    save_robot(setup)
    print("Gespeichert. Geprüfte Startpose mit leerem, offenem Greifer wiederherstellen.")


def preflight(ctrl, pts):
    """Erreichbarkeit und konfigurierte UR-Grenzen prüfen. Keine Hinderniserkennung."""
    prev = pts["start"]["pose"]
    q = pts["start"]["q"]
    found = {"start": q.copy()}
    for key in WEG:
        goal = pts[key]["pose"]
        steps = max(1, math.ceil(NORM(goal[:3]-prev[:3]) / .025))
        require(steps <= 48, "Segmentlänge unplausibel.")
        for i in range(1, steps+1):
            p = goal.copy()
            p[:3] = prev[:3] + (goal[:3]-prev[:3]) * i/steps
            require(ctrl.isPoseWithinSafetyLimits(p.tolist())
                    and ctrl.getInverseKinematicsHasSolution(p.tolist(), q.tolist()),
                    f"UR-Grenze oder Erreichbarkeit auf dem Weg nach {key}.")
            nxt = vector(ctrl.getInverseKinematics(p.tolist(), q.tolist()), 6)
            require(np.max(np.abs(nxt-q)) < .45 and ctrl.isJointsWithinSafetyLimits(nxt.tolist()),
                    f"Gelenkgrenze oder großer Winkelsprung vor {key}.")
            q = nxt
        require(np.max(np.abs(q-found.setdefault(key, q.copy()))) < .025,
                f"Abweichende Gelenkstellung auf dem Rückweg nach {key}.")
        prev = goal
    for key, solved in found.items():
        pts[key]["q"] = solved


def cycle(c, r, h, pts, d, fresh_until):
    """Genau ein Zyklus. Keine automatische Rückfahrt oder Öffnung im Fehlerfall."""
    source = "start"
    first_move = True
    holding = False
    load = d["empty"]

    def guard():
        verify_at(r, pts[source], load, running=True)
        require(c.isConnected() and c.isProgramRunning() and c.isSteady(), "Steuerung nicht bereit.")

    def check_hand():
        h.check(d["closed" if holding else "opened"], holding)

    def travel(dest):
        nonlocal source, first_move
        goal = pts[dest]["pose"]
        check_hand()
        guard()
        require(c.isPoseWithinSafetyLimits(goal.tolist()), "UR-Grenze am Ziel.")
        if NORM(goal[:3]-pts[source]["pose"][:3]) < 0.00005:
            verify_at(r, pts[dest], load, running=True)
            source = dest
            return
        before = c.getAsyncOperationProgressEx()
        require(not before.isAsyncOperationRunning(), "Andere Bewegung aktiv.")
        length = NORM(goal[:3]-pts[source]["pose"][:3])
        end = time.monotonic() + 6 + 4*length/SPEED
        if first_move:
            require(time.monotonic() < fresh_until, "Letzte Sichtprüfung zu alt.")
            first_move = False
        print("Fahrt nach", dest, flush=True)
        try:
            require(c.moveL(goal.tolist(), SPEED, ACCEL, True), "moveL fehlgeschlagen.")
            while True:
                state(r, running=True)
                require(c.isConnected() and c.isProgramRunning(), "Steuerung getrennt.")
                if holding:
                    h.monitor(d["closed"])
                require(time.monotonic() < end, "Bewegungszeit überschritten.")
                status = c.getAsyncOperationProgressEx()
                if arm.fahrt_fertig(before, status):
                    break
            wait_ready(c, r)
            verify_at(r, pts[dest], load, running=True)
            check_hand()
        except BaseException:
            # Nur ein betrieblicher Stoppversuch. Schutzfunktionen bleiben Sache der Zelle.
            arm.stoppversuch(c, r)
            raise
        source = dest

    def change_grip(take):
        nonlocal holding, load
        require(source == ("griff" if take else "ablage") and holding != take, "Falscher Greifort.")
        check_hand()
        guard()
        print("Greifen" if take else "Ablegen", flush=True)
        h.act(d["closed" if take else "opened"], take, guard)
        holding = take
        check_hand()
        guard()
        load = d["loaded" if take else "empty"]
        require(c.setTargetPayload(load[0], load[1:4], load[4:]), "Lastwechsel nicht bestätigt.")
        time.sleep(.25)
        wait_ready(c, r)
        guard()
        check_hand()

    travel("oben")
    travel("griff")
    change_grip(True)
    travel("oben")
    travel("ziel_oben")
    travel("ablage")
    change_grip(False)
    travel("ziel_oben")
    travel("start")


def wait_ready(c, r):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        fresh(r)
        if r.getRuntimeState() == 2 and c.isProgramRunning() and still(r) and c.isSteady():
            state(r, running=True)
            return
    raise TimeoutError("Steuerskript oder Stillstand nicht bestätigt.")


def execute(d, pts, seen, recheck):
    """Einziger Einstieg, der das Steuerskript lädt und Geräte ansteuert."""
    from importlib.metadata import version
    require(version("ur_rtde") == "1.6.6", "Für Bewegung ur_rtde 1.6.6 einsetzen.")
    from rtde_control import RTDEControlInterface
    serial = dashboard(remote=True)
    require(d.get("mess_ur") in (None, serial), "Anderer UR als bei der Würfelkalibrierung.")
    require(d["ip"] == IP and serial == d["serial"], "UR-Seriennummer weicht ab.")
    shared = Path.home() / ".local" / "state" / "piur" / f"UR-{serial}.offen"
    shared.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    for path in (shared, LOCK, ROOT / ".piur-offen"):
        require(not path.exists(), f"Vorgang aktiv oder ungeklärt. Vor Ort prüfen. Sperre {path}")
    with receiver() as r, Hand(IP) as hand:
        verify_at(r, pts["start"], d["empty"])
        hand.check(d["opened"], False)
        print(f"UR3e {serial} | {IP} | {SPEED*1000:g} mm/s | {ACCEL*1000:g} mm/s²")
        print("Nur bei geprüfter Bahn mit Greifer und Last, wirksamen Schutzeinrichtungen,")
        print("korrektem TCP, freier Ablage und exklusiver Bedienung von außerhalb der Zelle starten.")
        print("Bestätigung lädt das RTDE-Skript. Kein Eingriff in die Zelle während des Zyklus.")
        start = time.monotonic()
        require(input("Genau einen geprüften Zyklus bestätigen mit GREIFEN > ").strip() == "GREIFEN"
                and time.monotonic()-start < 45, "Abgebrochen oder Bestätigung abgelaufen.")
        require(load() == d, "Zellendaten geändert.")
        # Erst prüfen, dann den aktiven RTDE-Treiber öffnen. Kein Upload bei verdeckter Marke.
        check, gueltig_bis = recheck()
        require(time.monotonic() < gueltig_bis, "Sichtprüfung vor dem Skriptstart zu alt.")
        plan(d, check)
        require(similar(check, seen, 2), "Banane seit Vorschau verschoben.")
        require(serial == dashboard(remote=True), "Roboter gewechselt.")
        hand.check(d["opened"], False)
        verify_at(r, pts["start"], d["empty"])
        try:
            with shared.open("x") as f:
                f.write(f"Banane {IP} {ROOT}\n")
        except FileExistsError:
            raise RuntimeError("Anderer Auftrag aktiv. Kein Start.")
        try:
            LOCK.touch(exist_ok=False)
            require(serial == dashboard(remote=True), "Roboter gewechselt.")
            verify_at(r, pts["start"], d["empty"])
            c = RTDEControlInterface(IP)
            try:
                wait_ready(c, r)
                verify_at(r, pts["start"], d["empty"], True)
                offset = vector(c.getTCPOffset(), 6)
                for k in POINTS:
                    calculated = c.getForwardKinematics(d[k]["q"], offset.tolist())
                    require(pose_close(calculated, d[k]["pose"]), f"TCP oder Kinematik bei {k} abweichend.")
                preflight(c, pts)
                print("Letzte Sichtprüfung vor der Bewegung …", flush=True)
                now, deadline = recheck()
                plan(d, now)
                require(similar(now, seen, 2), "Banane seit Vorschau verschoben.")
                require(load() == d, "Zellendaten geändert.")
                cycle(c, r, hand, pts, d, deadline)
            finally:
                try:
                    if c.isConnected() and c.isProgramRunning():
                        c.stopScript()
                finally:
                    c.disconnect()
            arm.ruhe_abwarten(r, programm_aus=True)
            verify_at(r, pts["start"], d["empty"])
        except BaseException:
            print("Ablauf ungeklärt. Zelle sichern. Haltezustand, Last und Programm vor Ort prüfen.",
                  f"Sperren bleiben bestehen:\n{LOCK}\n{shared}", file=sys.stderr)
            raise
        LOCK.unlink()
        shared.unlink()
        print("Einzelzyklus abgeschlossen. Ablage vor Ort kontrollieren.")


