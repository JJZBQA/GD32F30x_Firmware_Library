import os, sys
os.environ["PYTHONIOENCODING"] = "utf-8"
sys.stdout = open(sys.stdout.fileno(), mode="w", encoding="utf-8", buffering=1)

import socket, serial, threading, time

SERVER_IP = "10.187.168.115"
SERVER_PORT = 8080
COM_PORT = "COM3"
BAUD = 115200

result = [None]

def tcp_server():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", SERVER_PORT))
    server.listen(1)
    server.settimeout(15)
    print(f"[TCP] 服务端 0.0.0.0:{SERVER_PORT} 等待连接...")
    try:
        conn, addr = server.accept()
        print(f"[TCP] 客户端已连接: {addr}")
        result[0] = addr
        conn.settimeout(5)
        d = conn.recv(4096)
        print(f"[TCP] 收到: {d.decode(errors='replace')[:200]}")
        conn.send(b"Hello from PC TCP Server!\r\n")
        conn.close()
    except socket.timeout:
        print("[TCP] 等待超时")
    server.close()

def serial_task():
    time.sleep(0.5)
    try:
        ser = serial.Serial(COM_PORT, BAUD, timeout=2, write_timeout=3)
        time.sleep(0.5)
        ser.reset_input_buffer()
    except Exception as e:
        print(f"[SERIAL] 打开失败: {e}")
        return

    def cmd(c, w=3):
        ser.reset_input_buffer()
        c = c if c.endswith("\r\n") else c + "\r\n"
        print(f"[SERIAL] >>> {c.strip()}")
        ser.write(c.encode())
        time.sleep(w)
        r = b""
        dl = time.time() + w
        while time.time() < dl:
            while ser.in_waiting:
                r += ser.read(ser.in_waiting)
            if b"OK" in r or b"ERROR" in r or b"CONNECT" in r:
                time.sleep(0.2)
                while ser.in_waiting: r += ser.read(ser.in_waiting)
                break
            time.sleep(0.05)
        t = r.decode(errors="replace").strip()
        for l in t.split("\r\n"):
            l = l.strip()
            if l: print(f"[SERIAL] <<< {l[:200]}")
        return r

    cmd("AT")
    cmd("AT+CIPSERVER=0", 1)
    cmd("AT+CIPMUX=0")
    cmd("AT+CIPMODE=0")

    r = cmd(f'AT+CIPSTART="TCP","{SERVER_IP}",{SERVER_PORT}', 8)
    if b"CONNECT" in r:
        cmd(f'AT+CIPSEND=25', 3)
        time.sleep(0.2)
        ser.write(b"Hello from ESP01S client!\r\n")
        print("[SERIAL] >>> [透传数据已发送]")
        time.sleep(2)
        r2 = b""
        dl = time.time() + 4
        while time.time() < dl:
            while ser.in_waiting:
                r2 += ser.read(ser.in_waiting)
            time.sleep(0.05)
        t2 = r2.decode(errors="replace").strip()
        if t2:
            print(f"[SERIAL] <<< {t2[:200]}")
        cmd("AT+CIPCLOSE", 1)
    else:
        print("[SERIAL] 连接失败，尝试重启ESP后重试...")
        cmd("AT+RST", 3000)
        print("[SERIAL] 等待WiFi重新连接...")
        cmd("AT+CWJAP?", 3000)
        r2 = cmd(f'AT+CIPSTART="TCP","{SERVER_IP}",{SERVER_PORT}', 8)
        if b"CONNECT" in r2:
            print("[SERIAL] 重启后连接成功!")
        else:
            print("[SERIAL] 仍无法连接本地PC，可能原因：路由器开启了AP隔离")

    ser.close()

t = threading.Thread(target=tcp_server, daemon=True)
t.start()
serial_task()
t.join()

if result[0]:
    print("\n结果: PC <-> ESP01S TCP 通信测试通过!")
else:
    print("\n结果: PC <-> ESP01S TCP 通信测试失败")
    print("建议: 检查路由器 TP-TruePower-P 是否开启了 客户端隔离(AP Isolation)")
    print("      或尝试将 ESP01S 连回校园网 JJYBQA，PC也在该网络下")
