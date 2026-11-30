import json
import time
import serial

PORT = "/dev/ttyUSB0"
BAUD = 115200

with serial.Serial(port=PORT, baudrate=BAUD, timeout=1) as ser:
    time.sleep(2)

    while True:
        # 1. Alte Zeilen wegwerfen, dann neu fragen
        ser.reset_input_buffer()
        ser.write((json.dumps({"T": 105}) + "\n").encode())

        # 2. Bis zu 10 Zeilen lesen, bis eine gültige Antwort kommt
        for _ in range(10):
            zeile = ser.readline().decode(errors="ignore").strip()
            if not zeile:
                continue
            try:
                daten = json.loads(zeile)
            except json.JSONDecodeError:
                continue                  # halbe Zeile -> still überspringen

            if daten.get("T") == 1051:
                winkel = "  ".join(
                    f"{g}={daten[g] * 57.2958:6.1f}°"
                    for g in ["b", "s", "e", "t", "r", "g"])
                print(f"x={daten['x']:6.1f} y={daten['y']:6.1f} "
                      f"z={daten['z']:6.1f} | {winkel}")
                break

        # 3. Kurz warten bis zur nächsten Abfrage
        time.sleep(0.2)