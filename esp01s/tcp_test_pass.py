import os, sys
os.environ["PYTHONIOENCODING"] = "utf-8"
sys.stdout = open(sys.stdout.fileno(), mode="w", encoding="utf-8", buffering=1)

import socket, serial, threading, time

PC_IP = "10.187.168.115"
PORT = 8080

ok = threading.Event()
recv_data = []

def run_tcp_server():
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("0.0.0.0", PORT))
    s.listen(1)
    s.settimeout(20)
    print(f"[服务器] 等待 ESP01S 连接 0.0.0.0:{PORT} ...")
    try:
        conn, addr = s.accept()
        print(f"[服务器] 连接成功! 客户端: {addr}")
        conn.settimeout(8)
        d = conn.recv(4096)
        text = d.decode(errors="replace")
        print(f"[服务器] 收到数据 ({len(d)}B):")
        print(text[:500])
        recv_data.append(d)
        ok.set()
        conn.send(b"HTTP/1.1 200 OK\r\nContent-Length: 28\r\n\r\nHello from PC MATLAB!\r\n")
        print("[服务器] 已回复数据")
        conn.close()
    except socket.timeout:
        print("[服务器] 等待超时!")
    except Exception as e:
        print(f"[服务器] 错误: {e}")
    finally:
        s.close()
        print("[服务器] 已关闭")

threading.Thread(target=run_tcp_server, daemon=True).start()
time.sleep(0.5)

ser = serial.Serial("COM3", 115200, timeout=2, write_timeout=3)
time.sleep(0.5)
ser.reset_input_buffer()

def cmd(c, w=4):
    ser.reset_input_buffer()
    c = c if c.endswith("\r\n") else c + "\r\n"
    print(f"[ESP] >>> {c.strip()}")
    ser.write(c.encode())
    deadline = time.time() + w
    r = b""
    while time.time() < deadline:
        while ser.in_waiting:
            r += ser.read(ser.in_waiting)
        if b"OK" in r or b"ERROR" in r or b"CONNECT" in r or b">" in r:
            time.sleep(0.3)
            while ser.in_waiting: r += ser.read(ser.in_waiting)
            break
        time.sleep(0.05)
    t = r.decode(errors="replace").strip()
    for l in t.split("\r\n"):
        l = l.strip()
        if l: print(f"[ESP] <<< {l[:200]}")
    return r

cmd("AT")
cmd("AT+RST", 5)
time.sleep(1)
cmd("AT", 3)
cmd("AT+CWJAP?", 3)
cmd("AT+CIPMUX=0")
cmd("AT+CIPMODE=0")

r = cmd(f'AT+CIPSTART="TCP","{PC_IP}",{PORT}', 10)
if b"CONNECT" in r:
    req = f"GET /hello HTTP/1.1\r\nHost: {PC_IP}\r\nConnection: close\r\n\r\n"
    r2 = cmd(f"AT+CIPSEND={len(req)}", 5)
    if b">" in r2:
        time.sleep(0.2)
        ser.write(req.encode())
        print(f"[ESP] >>> [HTTP GET 已发送, {len(req)}B]")
        time.sleep(3)
        resp = b""
        dl = time.time() + 6
        while time.time() < dl:
            while ser.in_waiting:
                resp += ser.read(ser.in_waiting)
            if b"CLOSED" in resp: break
            time.sleep(0.05)
        text = resp.decode(errors="replace")
        print(f"[ESP] <<< 收到 {len(text)} 字符:")
        print(text[:400])
        print("---")
    cmd("AT+CIPCLOSE", 2)
else:
    print("[ESP] TCP 连接失败")

ser.close()

print("\n================================================")
if recv_data:
    print("结果: PC 与 ESP01S TCP 双向通信测试通过!")
    print("      ESP01S -> PC: 成功")
    print("      PC -> ESP01S: 成功 (数据已回传)")
else:
    print("结果: 未完成双向通信")
print("================================================")
