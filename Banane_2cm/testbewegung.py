#!/usr/bin/env python3
"""UR3e, Basis-X +20 mm. Keine Kamera, Kalibrierung, Greiferbefehle oder JSON-Dateien.

python3 testbewegung.py --demo       Nur eine Beispielrechnung, keine Verbindung
python3 testbewegung.py --vorschau   Nur Istpose über RTDE lesen
python3 testbewegung.py              Nach TEST reale Fahrt, nach ZURUECK zurück

Nur mit leerem Werkzeug, geprüftem TCP, korrekter Last und freigegebener Bahn
in einer gesicherten Zelle einsetzen. Das Skript ist keine Sicherheitsfunktion.
"""
import argparse
import math
import re
import socket
import sys
import time
from contextlib import contextmanager, suppress
from dataclasses import dataclass
from pathlib import Path

IP = "192.168.1.100"
ROOT = Path(__file__).resolve().parent
WEG = 0.020       # 20 mm in der positiven X-Richtung der UR-Basis
TEMPO = 0.010     # 10 mm/s
BESCHL = 0.030    # 30 mm/s²


def pruefe(ok, text):
    if not ok:
        raise ValueError(text)


def zahlen(werte, n=6):
    pruefe(isinstance(werte, (list, tuple)) and len(werte) == n
           and all(type(x) in (float, int) and math.isfinite(x) for x in werte),
           f"Erwarte {n} endliche Zahlen vom UR3e.")
    return list(werte)


def zielpose(start):
    ziel = zahlen(start)
    ziel[0] += WEG
    return ziel


def anzeigen(name, pose):
    x, y, z, rx, ry, rz = zahlen(pose)
    print(f"{name:10}  X {x*1000:8.2f}   Y {y*1000:8.2f}   Z {z*1000:8.2f} mm"
          f"    Drehvektor [{rx:.4f}, {ry:.4f}, {rz:.4f}] rad")


def vorschau(pose):
    anzeigen("Start", pose)
    anzeigen("Ziel", zielpose(pose))
    print("UR-Basis   X +20,00 mm   |   Y, Z und Ausrichtung bleiben gleich.")


def dashboard(remote=True, ip=None):
    """Nur Abfragen. Kein Programmstart, keine Entriegelung oder Umschaltung."""
    with socket.create_connection((ip or IP, 29999), timeout=2) as sock, sock.makefile("rb") as stream:
        def lesen():
            line = stream.readline(512)
            pruefe(line.endswith(b"\n"), "Dashboard unvollständig.")
            return line.decode("utf-8").strip()

        def frage(cmd):
            sock.sendall((cmd + "\n").encode("ascii"))
            return lesen()

        lesen()
        pruefe(frage("get robot model").lower() in ("ur3", "ur3e"), "UR3e erwartet.")
        nr = frage("get serial number")
        pruefe(nr.isascii() and nr.isdigit() and 6 <= len(nr) <= 24, "Seriennummer fehlt.")
        software = frage("PolyscopeVersion")
        version = re.search(r"\b(\d+)\.(\d+)\b", software)
        pruefe(version and int(version[1]) == 5 and int(version[2]) >= 11,
               f"Für die Lastdaten wird PolyScope 5 ab 5.11 benötigt. Antwort war {software!r}.")
        if not remote:
            return nr
        pruefe(frage("is in remote control").lower() == "true", "Remote-Modus fehlt.")
        pruefe(frage("get operational mode").upper() in ("NONE", "AUTOMATIC"), "Betriebsart prüfen.")
        pruefe(frage("programState").upper().split()[:1] == ["STOPPED"]
               and frage("running").lower() == "program running: false",
               "Anderes Programm läuft oder pausiert. Am Bediengerät prüfen.")
        return nr


def frisch(r):
    t = r.getTimestamp()
    time.sleep(.025)
    pruefe(r.isConnected() and 0 < r.getTimestamp() - t < .5, "Veraltete RTDE-Daten.")


def fahrt_fertig(vorher, jetzt):
    """ur_rtde 1.6.6 zählt Einzelaufträge modulo 128. Zwischenstände können fehlen."""
    alt, neu = vorher.operationId(), jetzt.operationId()
    erwartet = (alt + 1) % 128
    pruefe(neu in (alt, erwartet), "Unerwartete RTDE-Bewegungsnummer.")
    return neu == erwartet and not jetzt.isAsyncOperationRunning()


def ruhe_abwarten(r, programm_aus):
    """Der RTDE-Empfang kann dem Programmzustand kurz hinterherlaufen."""
    ende = time.monotonic() + 3.
    while time.monotonic() < ende:
        frisch(r)
        if programm_aus and (r.getRuntimeState() != 1 or r.getRobotStatus() != 1):
            continue
        if (math.hypot(*zahlen(r.getActualTCPSpeed())) < .001
                and math.hypot(*zahlen(r.getActualQd())) < .002):
            return
    raise TimeoutError("Stillstand oder Programmende nicht bestätigt. An der Zelle prüfen.")


def stoppversuch(c, r):
    """Nur betrieblicher Stopp. Auch bei Verbindungsfehlern keine Folgefahrt."""
    with suppress(Exception):
        c.stopL(.5, True)
        ruhe_abwarten(r, programm_aus=False)


def zustand(r, running):
    frisch(r)
    pruefe(r.getRobotMode() == 7 and r.getSafetyMode() in (1, 2)
           and r.getSafetyStatusBits() in (1, 2)
           and not r.isEmergencyStopped() and not r.isProtectiveStopped(),
           "Roboter oder Sicherheitszustand nicht bereit. Vor Ort prüfen.")
    pruefe(r.getRuntimeState() == (2 if running else 1)
           and r.getRobotStatus() == (3 if running else 1), "Unerwarteter Programmzustand.")


@dataclass
class Stand:
    pose: list
    q: list
    last: list


def snapshot(r, running=False):
    zustand(r, running)
    pruefe(math.hypot(*zahlen(r.getActualTCPSpeed())) < .001
           and math.hypot(*zahlen(r.getActualQd())) < .002, "Roboter nicht im Stillstand.")
    last = zahlen([r.getPayload(), *r.getPayloadCog(), *r.getPayloadInertia()], 10)
    pruefe(0 < last[0] <= 3, "Aktive Werkzeuglast prüfen.")
    return Stand(zahlen(r.getActualTCPPose()), zahlen(r.getActualQ()), last)


def quaternion(rot):
    # Gleiche Orientierung kann durch verschiedene Drehvektoren dargestellt werden.
    a = math.hypot(*rot)
    k = math.sin(a/2)/a if a else .5
    return [math.cos(a/2), *(k*v for v in rot)]


def abgleich(ist, soll):
    q1, q2 = quaternion(ist.pose[3:]), quaternion(soll.pose[3:])
    pruefe(math.dist(ist.pose[:3], soll.pose[:3]) <= .0008
           and min(math.dist(q1,q2), math.dist(q1,[-x for x in q2])) < .002
           and math.dist(ist.q, soll.q) < .025, "Pose oder Gelenkstellung weicht ab.")
    pruefe(math.dist(ist.last, soll.last) <= .00002, "Aktive Last hat sich geändert.")


def bereit(c, r):
    ende = time.monotonic() + 3
    while time.monotonic() < ende:
        frisch(r)
        if r.getRuntimeState() == 2 and c.isConnected() and c.isProgramRunning() and c.isSteady():
            return snapshot(r, True)
    raise TimeoutError("Steuerskript oder Stillstand nicht bestätigt.")


def bahn(c, start, ziel):
    """Prüft Zwischenpunkte und UR-Grenzen. Erkennt keine Hindernisse."""
    delta = [b-a for a,b in zip(start.pose, zahlen(ziel))]
    pruefe(abs(abs(delta[0])-WEG) < 1e-9 and not any(delta[1:]), "Unerwartete Teststrecke.")
    q = start.q.copy()
    for i in range(5):
        p = start.pose.copy()
        p[0] += delta[0]*i/4
        pruefe(c.isPoseWithinSafetyLimits(p) and c.getInverseKinematicsHasSolution(p,q),
               "Bahn außerhalb der UR-Grenzen oder nicht erreichbar.")
        neu = zahlen(c.getInverseKinematics(p,q))
        pruefe(c.isJointsWithinSafetyLimits(neu) and math.dist(neu,q) < .20,
               "Gelenkgrenze oder großer Winkelsprung.")
        q = neu
    return Stand(ziel, q, start.last)


@contextmanager
def exklusiv(nr):
    lock = Path.home() / ".local" / "state" / "piur" / f"UR-{nr}.offen"
    lock.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    for p in (lock, ROOT / ".banane_offen", ROOT / ".piur-offen"):
        pruefe(not p.exists(), f"Vorgang aktiv oder ungeklärt. Vor Ort prüfen. Sperre {p}")
    with lock.open("x", encoding="utf-8") as f:
        f.write(f"Testbewegung UR3e {nr} {IP}\n")
    try:
        yield
    except BaseException:
        print(f"Ablauf ungeklärt. Zelle sichern und Stillstand prüfen. Sperre bleibt bestehen {lock}",
              file=sys.stderr)
        raise
    else:
        lock.unlink()


def fahren(rx, serial, start, ziel):
    """Genau eine bestätigte Bewegung. Jeder erneute Aufruf braucht eine eigene Bestätigung."""
    from rtde_control import RTDEControlInterface
    pruefe(dashboard() == serial, "Roboter gewechselt.")
    abgleich(snapshot(rx), start)
    with exklusiv(serial):
        pruefe(dashboard() == serial, "Roboter gewechselt.")
        abgleich(snapshot(rx), start)
        c = RTDEControlInterface(IP)  # Erst hier wird das UR-Steuerskript geladen.
        try:
            abgleich(bereit(c, rx), start)
            erwartet = bahn(c, start, ziel)
            abgleich(bereit(c, rx), start)
            vorher = c.getAsyncOperationProgressEx()
            pruefe(not vorher.isAsyncOperationRunning(), "Andere Bewegung aktiv.")
            try:
                ende = time.monotonic() + 30
                pruefe(c.moveL(ziel, TEMPO, BESCHL, True), "moveL abgelehnt.")
                while True:
                    zustand(rx, True)
                    pruefe(c.isConnected() and c.isProgramRunning(), "Steuerung getrennt.")
                    if time.monotonic() >= ende:
                        raise TimeoutError("Zeit für Testfahrt überschritten.")
                    status = c.getAsyncOperationProgressEx()
                    if fahrt_fertig(vorher, status):
                        break
                abgleich(bereit(c, rx), erwartet)
            except BaseException:
                # Betrieblicher Stoppversuch. Kein Ersatz für die Schutzfunktionen der Zelle.
                stoppversuch(c, rx)
                raise
        finally:
            try:
                if c.isConnected() and c.isProgramRunning():
                    c.stopScript()
            finally:
                c.disconnect()
        ruhe_abwarten(rx, programm_aus=True)
        ist = snapshot(rx)
        abgleich(ist, erwartet)
        anzeigen("Erreicht", ist.pose)
        # Die Rückbahn wird zwischen den beiden Sollpunkten geplant. Vor der
        # Rückfahrt muss die gemessene Istpose erneut zum Start der Bahn passen.
        return erwartet


def bestaetigt(wort):
    zeit = time.monotonic()
    try:
        eingabe = input(f"Freie Bahn geprüft? {wort} eingeben oder mit Enter beenden > ")
    except EOFError:
        return False
    return eingabe.strip() == wort and time.monotonic() - zeit < 45


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter,
                                     allow_abbrev=False)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="Nur Beispielrechnung ohne Netzwerk")
    mode.add_argument("--vorschau", action="store_true", help="Aktuelle Pose lesen, keine Steuerung")
    args = parser.parse_args(argv)
    if args.demo:
        print("Beispiel ohne Verbindung. Keine Zielvorgabe für die Zelle.")
        vorschau([.400, .018, .200, math.pi, 0., 0.])
        return

    from rtde_receive import RTDEReceiveInterface
    print(f"RTDE-Empfang von {IP} …", flush=True)
    r = RTDEReceiveInterface(IP)
    try:
        if args.vorschau:
            frisch(r)
            vorschau(r.getActualTCPPose())
            print("Nur Vorschau. Kein Steuerungsskript übertragen.")
            return
        from importlib.metadata import version
        pruefe(version("ur_rtde") == "1.6.6", "Für die Fahrt ur_rtde 1.6.6 verwenden.")
        nr = dashboard()
        start = snapshot(r)
        vorschau(start.pose)
        print(f"UR3e {nr}  |  aktive Last {start.last[0]:.3f} kg  |  10 mm/s  |  30 mm/s²")
        print("Vor dem Start Seriennummer, TCP, leeres Werkzeug und Nutzlast prüfen.")
        print("Nur bei freigegebener Bahn, wirksamen Schutzeinrichtungen und exklusiver")
        print("Bedienung von außerhalb der Zelle bestätigen. Keine Hinderniserkennung.")
        if not bestaetigt("TEST"):
            print("Keine Fahrt.")
            return
        ende = fahren(r, nr, start, zielpose(start.pose))
        print("Testfahrt beendet. Optionale Rückfahrt zur ursprünglichen Startpose.")
        anzeigen("Rückziel", start.pose)
        if bestaetigt("ZURUECK"):
            # Das absolute Rückziel stammt aus der Messung vor der ersten Fahrt.
            fahren(r, nr, ende, start.pose.copy())
        else:
            print("Keine Rückfahrt. Ein neuer Test beginnt an der dann aktuellen Position.")
    finally:
        r.disconnect()


def cli(argv=None):
    try:
        main(argv)
    except KeyboardInterrupt:
        sys.exit("Abgebrochen. Stillstand vor Ort prüfen.")
    except ModuleNotFoundError as exc:
        sys.exit(f"Modul {exc.name} fehlt. PiUR-Umgebung mit ur_rtde 1.6.6 aktivieren.")
    except Exception as exc:
        sys.exit(f"Abbruch. {exc}")


if __name__ == "__main__":
    cli()
