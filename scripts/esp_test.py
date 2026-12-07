import serial, json, time

ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.1)
time.sleep(2)
ser.reset_input_buffer()

for versuch in range(3):
    start = time.monotonic()
    ser.write((json.dumps({"T": 105}) + "\n").encode())
    for _ in range(15):
        zeile = ser.readline()
        dt = time.monotonic() - start
        print(f"{dt:.2f}s  {zeile!r}")
    print("-----")
ser.close()