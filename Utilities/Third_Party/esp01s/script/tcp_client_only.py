import serial, time, sys

ser = serial.Serial("COM3", 115200, timeout=2, write_timeout=3)
time.sleep(0.5)
ser.reset_input_buffer()

def cmd(c, w=4):
    ser.reset_input_buffer()
    c = c if c.endswith("\r\n") else c + "\r\n"
    print(f">>> {c.strip()}")
    sys.stdout.flush()
    ser.write(c.encode())
    deadline = time.time() + w + 2
    r = b""
    while time.time() < deadline:
        while ser.in_waiting:
            r += ser.read(ser.in_waiting)
        if b"OK" in r or b"CONNECT" in r or b"ERROR" in r or b">" in r:
            time.sleep(0.3)
            while ser.in_waiting:
                r += ser.read(ser.in_waiting)
            break
        time.sleep(0.05)
    t = r.decode(errors="replace").strip()
    for l in t.split("\r\n"):
        l = l.strip()
        if l:
            print(f"<<< {l[:200]}")
    sys.stdout.flush()
    return r

print("=== ESP01S TCP Client ===")
cmd("AT", 2)
cmd("AT+CIPMUX=0", 2)
r = cmd(f'AT+CIPSTART="TCP","10.187.168.115",8080', 10)

if b"CONNECT" in r or b"ALREADY" in r:
    print("\n[CONNECTED!]")
    req = "GET /test HTTP/1.1\r\nHost: 10.187.168.115\r\n\r\n"
    r2 = cmd(f"AT+CIPSEND={len(req)}", 5)
    if b">" in r2:
        time.sleep(0.2)
        ser.write(req.encode())
        print(">>> [HTTP data sent]")
        sys.stdout.flush()
        time.sleep(2)
        resp = b""
        dl = time.time() + 8
        while time.time() < dl:
            while ser.in_waiting:
                resp += ser.read(ser.in_waiting)
            if b"CLOSED" in resp or b"CLOSING" in resp:
                break
            time.sleep(0.05)
        text = resp.decode(errors="replace")
        if text.strip():
            print(f"\n<<< Response ({len(text)} chars):")
            print(text[:500])
    cmd("AT+CIPCLOSE", 2)
else:
    print("\n[CONNECTION FAILED]")

ser.close()
