import json
import time
import serial

PORT = "/dev/ttyUSB0"   # später: /dev/serial/by-id/usb-Silicon_Labs_CP2102N_...
BAUD = 115200

with serial.Serial(port=PORT, baudrate=BAUD, timeout=1) as ser:
    # ESP32 startet beim Öffnen evtl. neu -> kurz warten und alten Müll wegwerfen
    time.sleep(2)
    ser.reset_input_buffer()

    # 1. Befehl als Dictionary: T=105 = "aktuelle Position abfragen"
    befehl = {"T": 105}

    # 2. Dictionary -> JSON-Text, plus Zeilenumbruch als "Befehl fertig"-Zeichen
    text = json.dumps(befehl) + "\n"

    # 3. Text -> Bytes und senden
    ser.write(text.encode())
    print("Gesendet:", text.strip())

    # 4. Bis zu 10 Zeilen lesen, bis eine gültige Antwort kommt
    for _ in range(10):
        zeile = ser.readline().decode(errors="ignore").strip()
        if not zeile:
            continue                      # Timeout, leere Zeile -> nochmal

        try:
            daten = json.loads(zeile)     # Text -> Dictionary
        except json.JSONDecodeError:
            print("Kein JSON:", zeile)    # z. B. Boot-Meldung
            continue

        if daten.get("T") == 1051:        # 1051 = Feedback mit Position
            print("Position (mm): x={:.1f} y={:.1f} z={:.1f}".format(
                daten["x"], daten["y"], daten["z"]))
            for gelenk in ["b", "s", "e", "t", "r", "g"]:
                rad = daten[gelenk]
                print(f"  {gelenk}: {rad:.3f} rad = {rad * 57.2958:.1f}°")
            break
    else:
        print("Keine gültige Antwort bekommen.")