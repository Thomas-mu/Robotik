"""Startcheck. Nur Dashboard-Abfragen, RTDE-Empfang und GET am 2F-85.
Die Kamera wird danach freigegeben. Keine Kalibrierung, kein Steuerskript.
"""
import sys
from importlib.metadata import version
from pathlib import Path

import testbewegung as arm


def main():
    fehler = []
    print(f"Startcheck ohne Bewegung   |   {arm.IP}   |   {sys.executable}", flush=True)

    def test(name, fn, hilfe):
        print(f"Prüfe {name} …", flush=True)
        try:
            result = fn()
        except Exception as exc:
            fehler.append(name)
            print(f"[PRÜFEN] {name} · {str(exc) or type(exc).__name__}\n         {hilfe}", flush=True)
            return None
        print(f"[OK] {name}", flush=True)
        return result

    def treiber():
        import rtde_receive
        from rtde_control import RTDEControlInterface  # Nur importieren, kein Verbindungsaufbau.
        arm.pruefe(hasattr(RTDEControlInterface, "getAsyncOperationProgressEx"),
                   "RTDE-Treiber unterstützt keine Bewegungsrückmeldung.")
        arm.pruefe(version("ur_rtde") == "1.6.6", "Installiert ist ur_rtde " + version("ur_rtde"))
        return rtde_receive.RTDEReceiveInterface

    def dashboard():
        nr = arm.dashboard()
        print("UR3e", nr, "· Fernbetrieb, Programm gestoppt")
        return nr

    def sperren():
        pfade = [arm.ROOT / ".banane_offen", arm.ROOT / ".piur-offen"]
        if serial:
            pfade.append(Path.home() / ".local" / "state" / "piur" / f"UR-{serial}.offen")
        for p in pfade:
            arm.pruefe(not p.exists(), f"Vorgang aktiv oder ungeklärt. Sperre {p}")

    def empfang():
        r = rx(arm.IP)
        try:
            stand = arm.snapshot(r)
            arm.vorschau(stand.pose)
            print(f"Aktive Gesamtlast {stand.last[0]:.3f} kg. TCP und Last vor Ort abgleichen.")
            return stand
        finally:
            r.disconnect()

    def greifer():
        import ur3e
        with ur3e.Hand(arm.IP) as h:
            print(" ".join(f"{key}={h._get(key)}" for key in
                           ("ACT", "STA", "FLT", "GTO", "OBJ", "POS", "PRE", "SPE", "FOR")))
            return h.sample(False)

    def desktop():
        import afcal
        afcal.check_desktop()

    def kamera():
        import afcal
        daten = None
        if afcal.DATA.is_file() and not afcal.PENDING.exists():
            daten = afcal.load()
        with afcal.camera(daten["camera"] if daten else None) as (grab, settings):
            frame = grab()
        print(settings["model"], "·", frame.shape[1], "×", frame.shape[0])
        if daten:
            ok, msg = afcal.referenzen(daten).pruefen(frame)
            arm.pruefe(ok, msg)
            print(msg)
            if "griff" not in daten:
                print("[INFO] Greifprofil fehlt. Im Kamerafenster mit E einrichten.")
        else:
            print("[INFO] Ein roter Würfel genügt. Kalibrieren mit python3 afcal.py oder beim ersten Start.")
        return frame, daten

    def modell():
        import kamera
        import numpy as np
        model = kamera.detector()
        frame = bild[0] if bild is not None else np.zeros((960, 1280, 3), dtype=np.uint8)
        obs, text = kamera.analyze(frame.copy(), model)
        if bild is not None:
            print("Einzelbild ohne Fahrfreigabe ·", text)
        else:
            print("Modell mit leerem Testbild ausgeführt. Kamera separat prüfen.")

    def profil():
        import ur3e
        daten = bild[1]
        arm.pruefe(daten["ip"] == arm.IP and daten["serial"] == serial, "Anderer UR3e eingelernt.")
        arm.pruefe(daten.get("mess_ur") in (None, serial), "Kalibrierung stammt von einem anderen UR.")
        ur3e.plan(daten, daten["reference"])
        arm.abgleich(stand, arm.Stand(daten["start"]["pose"], daten["start"]["q"], daten["empty"]))
        soll = daten["opened"]
        arm.pruefe(abs(hand["pos"]-soll["pos"]) <= 3 and
                   all(hand[k] == soll[k] for k in ("pre","speed","force")),
                   "Greifer weicht von der eingelernten Öffnung ab.")

    rx = test("RTDE-Module", treiber, "In der PiUR-Umgebung ausführen. Benötigt wird ur_rtde==1.6.6.")
    serial = test("Dashboard", dashboard, "IP, Ethernet, Port 29999, Fernbetrieb und gestopptes Programm prüfen.")
    test("Lokale Auftragssperren" if not serial else "Auftragssperren", sperren,
         "Stillstand und Zustand an der Zelle klären. Sperren nicht umgehen.")
    stand = None
    if serial and rx:
        stand = test("RTDE-Status und Testziel", empfang, "Port 30004 und Betriebszustand am Bediengerät prüfen.")
    else:
        print("[INFO] RTDE-Istpose ausgelassen, bis Dashboard und Treiber bereit sind.")
    hand = test("2F-85 und Positionsrückmeldung", greifer,
                "Robotiq-URCap, Port 63352, Greifer-ID und geprüfte offene Position kontrollieren.")
    test("Pi-Desktop und OpenCV", desktop, "Grafisches Terminal und OpenCV mit Fensterfunktion verwenden.")
    bild = test("Camera Module 3", kamera, "CSI-Kamera, Picamera2, Licht und Marken prüfen. Bei Versatz neu kalibrieren.")
    test("YOLOv8-Segmentierung", modell, "Ultralytics und das Modell yolov8n-seg.pt prüfen. Siehe START.md.")
    if bild and bild[1] and "griff" in bild[1] and stand and hand:
        test("Startzustand laut gespeichertem Profil", profil, "Startpose, Greifer, Last und Profil vor Ort abgleichen.")
    if fehler:
        print("\nOffen ·", " | ".join(fehler))
    else:
        print("\nDie geprüften Schnittstellen haben geantwortet. Nächste Schritte in START.md.")
    print("Keine Fahrfreigabe. Schutzfunktionen, TCP und gesamte Bahn an der Zelle prüfen.")
    return int(bool(fehler))


if __name__ == "__main__":
    sys.exit(main())
