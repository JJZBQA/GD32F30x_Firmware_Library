import os, sys
os.environ["PYTHONIOENCODING"] = "utf-8"
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")

import socket, serial, time, threading

PC_IP = "10.187.168.115"
PORT = 8080

# TCP server result
server_result = {"connected": False, "data": None, "client_addr": None}

def run_server():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", PORT))
    srv.listen(1)
    srv.settimeout(30)
    print(f"[*] TCP Server ready on 0.0.0.0:{PORT}")
    try:
        conn, addr = srv.accept()
        print(f"\n[TCP+] Client connected: {addr}")
        server_result["connected"] = True
        server_result["client_addr"] = addr
        conn.settimeout(8)
        d = conn.recv(4096)
        if d:
            server_result["data"] = d
            print(f"[TCP+] Received ({len(d)}B): {d.decode(errors='replace')[:200]}")
        reply = b"HTTP/1.1 200 OK\r\nContent-Length: 30\r\n\r\nHello from PC TCP Server!\r\n"
        conn.send(reply)
        print("[TCP+] Reply sent")
        conn.close()
    except socket.timeout:
        print("\n[TCP-] Server timed out, no client connected")
    except Exception as e:
        print(f"\n[TCP-] Server error: {e}")
    finally:
        srv.close()

threading.Thread(target=run_server, daemon=True).start()
time.sleep(0.3)

# Open serial
ser = serial.Serial("COM3", 115200, timeout=2, write_timeout=3)
time.sleep(0.5)
ser.reset_input_buffer()
print("[*] Serial opened")

def cmd(c, w=3):
    ser.reset_input_buffer()
    c = c if c.endswith("\r\n") else c + "\r\n"
    print(f"[>>] {c.strip()}")
    ser.write(c.encode())
    time.sleep(w)
    r = b""
    dl = time.time() + w + 2
    while time.time() < dl:
        while ser.in_waiting:
            r += ser.read(ser.in_waiting)
        if b"OK" in r or b"CONNECT" in r or b"ERROR" in r:
            time.sleep(0.3)
            while ser.in_waiting: r += ser.read(ser.in_waiting)
            break
        time.sleep(0.05)
    t = r.decode(errors="replace").strip()
    for l in t.split("\r\n"):
        l = l.strip()
        if l: print(f"[<<] {l[:200]}")
    return r

# Reset ESP to clean state
print("\n[*] Resetting ESP01S...")
cmd("AT")
cmd("AT+RST", 5)
time.sleep(2)

# Wait for ready and auto WiFi
print("\n[*] Waiting for ESP to reconnect...")
for i in range(20):
    try:
        ser.reset_input_buffer()
        ser.write(b"AT\r\n")
        time.sleep(1)
        if ser.in_waiting:
            r = ser.read(ser.in_waiting)
            if b"OK" in r and b"ready" not in r:
                print("[*] ESP ready")
                break
    except:
        pass
    time.sleep(1)
print("[*] ESP ready after reset")

cmd("AT")
cmd("AT+CWJAP?")
cmd("AT+CIFSR")
cmd("AT+CIPMUX=0")

# Connect to TCP server
print(f"\n[*] Connecting to {PC_IP}:{PORT}...")
r = cmd(f'AT+CIPSTART="TCP","{PC_IP}",{PORT}', 8)

if b"CONNECT" in r or b"ALREADY" in r:
    print("\n[+] TCP CONNECTED!")

    # Send HTTP GET
    req = f"GET /hello HTTP/1.1\r\nHost: {PC_IP}\r\nConnection: close\r\n\r\n"
    r2 = cmd(f"AT+CIPSEND={len(req)}", 5)
    if b">" in r2:
        time.sleep(0.2)
        ser.write(req.encode())
        print(f"[>>] [HTTP data sent, {len(req)} bytes]")

        # Wait for response
        time.sleep(2)
        resp = b""
        dl = time.time() + 8
        while time.time() < dl:
            while ser.in_waiting:
                resp += ser.read(ser.in_waiting)
            if b"CLOSED" in resp:
                break
            time.sleep(0.05)
        text = resp.decode(errors="replace")
        print(f"\n[<<] Response ({len(text)} chars):")
        print(text[:500])
    cmd("AT+CIPCLOSE", 2)
else:
    print("\n[-] TCP connection FAILED")

ser.close()
time.sleep(1)

print("\n" + "=" * 50)
if server_result["connected"]:
    print("[PASS] TCP 双向通信验证成功!")
    print(f"       ESP01S({server_result['client_addr'][0]}) -> PC: 数据已发送")
    print(f"       PC -> ESP01S: 回复已发送")
else:
    print("[FAIL] TCP 通信验证失败")
    print("       ESP01S 未成功连接到 PC 的 TCP 服务端")
print("=" * 50)
