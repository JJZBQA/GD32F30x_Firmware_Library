import os
os.environ["PYTHONIOENCODING"] = "utf-8"
import sys, io
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", errors="replace")

import socket, serial, threading, time

SERVER_IP = "192.168.0.107"
SERVER_PORT = 8080

recv_data = [None]

def tcp_server():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", SERVER_PORT))
    server.listen(1)
    server.settimeout(20)
    print("[TCP] 服务器 0.0.0.0:8080 等待连接...")
    try:
        conn, addr = server.accept()
        print(f"[TCP] 客户端已连接: {addr}")
        conn.settimeout(10)
        time.sleep(1)
        d = conn.recv(4096)
        if d:
            print(f"[TCP] 收到 ({len(d)} 字节): {d.decode(errors='replace')[:200]}")
            recv_data[0] = d
        reply = b"HTTP/1.1 200 OK\r\nContent-Length: 19\r\n\r\nHello from MATLAB!\r\n"
        conn.send(reply)
        print(f"[TCP] 已回复")
        conn.close()
    except socket.timeout:
        print("[TCP] 等待超时")
    server.close()

def serial_control():
    time.sleep(0.3)
    ser = serial.Serial(COM_PORT, BAUD, timeout=3, write_timeout=3)
    time.sleep(0.5)
    ser.reset_input_buffer()
    print(f"[SERIAL] 已打开 {COM_PORT}")

    def cmd(c, wait=3):
        ser.reset_input_buffer()
        c = c if c.endswith("\r\n") else c + "\r\n"
        print(f"[SERIAL] >>> {c.strip()}")
        ser.write(c.encode())
        time.sleep(wait)
        r = b""
        while ser.in_waiting:
            r += ser.read(ser.in_waiting)
            time.sleep(0.1)
        t = r.decode(errors="replace").strip()
        if t:
            for l in t.split("\r\n"):
                l = l.strip()
                if l: print(f"[SERIAL] <<< {l}")
        return r

    cmd("AT")
    cmd("AT+CIPCLOSE", 1)
    cmd("AT+CIPMUX=0")
    cmd("AT+CIPMODE=0")

    r = cmd(f'AT+CIPSTART="TCP","{SERVER_IP}",{SERVER_PORT}', 8)
    if b"CONNECT" in r or b"ALREADY" in r:
        req = f"GET / HTTP/1.1\r\nHost: {SERVER_IP}\r\nConnection: close\r\n\r\n"
        cmd(f"AT+CIPSEND={len(req)}", 3)
        time.sleep(0.3)
        ser.write(req.encode())
        print(f"[SERIAL] >>> [HTTP 请求已发送, {len(req)} 字节]")
        time.sleep(3)
        r2 = b""
        dl = time.time() + 5
        while time.time() < dl:
            while ser.in_waiting:
                r2 += ser.read(ser.in_waiting)
            if b"CLOSED" in r2: break
            time.sleep(0.05)
        t2 = r2.decode(errors="replace")
        print(f"[SERIAL] <<< 收到 {len(t2)} 字符")
        for l in t2.split("\r\n"):
            l = l.strip()
            if l: print(f"[SERIAL] <<< {l[:120]}")
    else:
        print(f"[SERIAL] TCP 连接失败")

    ser.close()

if __name__ == "__main__":
    COM_PORT = "COM3"
    BAUD = 115200

    print("=" * 50)
    print("Step 1: 验证基本 TCP 通信 (非透传模式)")
    print(f"PC: {SERVER_IP}:{SERVER_PORT}")
    print("=" * 50)

    threading.Thread(target=tcp_server, daemon=True).start()
    serial_control()

    print("\n" + "=" * 50)
    if recv_data[0]:
        print("ESP01S -> PC: 成功")
    else:
        print("ESP01S -> PC: 未收到数据")
    print("=" * 50)
