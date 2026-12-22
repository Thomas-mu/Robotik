#!/usr/bin/env python3
"""Eine Banane greifen und auf derselben Ebene 20 mm in Basis-X versetzen."""
import sys

# Testbewegung funktioniert bereits vor der Installation der Kamera-Pakete.
if __name__ == "__main__" and len(sys.argv) > 1:
    if sys.argv[1] == "--test":
        import testbewegung
        sys.exit(testbewegung.cli(sys.argv[2:]))
    if sys.argv[1:] == ["--check"]:
        import pruefen
        sys.exit(pruefen.main())
    print("python3 banane.py --check      Startcheck ohne Fahr- oder Greiferbefehle\n"
          "python3 banane.py --test       Armtest, reale Fahrt nur nach TEST\n"
          "python3 banane.py              Kalibrierung und Kameravorschau")
    sys.exit(0 if sys.argv[1:] in (["-h"], ["--help"]) else 2)

import cv2

import afcal
import kamera
import ur3e


def main():
    afcal.check_desktop()
    yolo = None
    while True:
        daten = afcal.prepare()  # Beim ersten Start kalibrieren, danach lokal laden.
        abbildung = afcal.MapXY(daten["rows"])
        pruefung = afcal.referenzen(daten)
        if yolo is None:
            yolo = kamera.detector()

        auftrag = False
        try:
            with afcal.camera(daten["camera"]) as (bild, _):
                def messen(kontrolle=False):
                    return kamera.beobachten(bild, yolo, abbildung, ur3e.positionen,
                                             "griff" in daten, kontrolle, pruefung=pruefung)

                taste, banane = messen()
                if taste == "q":
                    return
                if taste == "e":
                    return ur3e.einrichten(daten, banane)
                if taste == "g":
                    auftrag = True
                    punkte = ur3e.plan(daten, banane)
                    for name in ("griff", "ablage"):
                        x, y, z = punkte[name]["pose"][:3] * 1000
                        print(f"{name.upper():7}   X {x:.2f}   Y {y:.2f}   Z {z:.2f} mm")
                    def erneut_pruefen():
                        aktuell = messen(kontrolle=True)
                        return aktuell, bild.valid_until

                    return ur3e.execute(daten, punkte, banane, erneut_pruefen)
                afcal.require(taste == "k", "Unbekannte Taste.")
        except afcal.NeuKalibrieren as exc:
            if auftrag:
                raise
            print(exc)
        # K oder unpassende Bildgeometrie. Kamera zuerst freigeben, danach neu öffnen.
        cv2.destroyAllWindows()
        afcal.calibrate()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("Abgebrochen.")
    except Exception as exc:
        sys.exit(f"Abbruch. {exc}")
    finally:
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
