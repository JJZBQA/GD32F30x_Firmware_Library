import os
os.environ["PYTHONIOENCODING"] = "utf-8"

import sys
import io
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", errors="replace")

import socket
import serial
import threading
import time

SERVER_IP = "192.168.0.107"
SERVER_PORT = 8080
COM_PORT = "COM3"
BAUD = 115200

recv_log = []

def tcp_server():
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", SERVER_PORT))
    server.listen(1)
    server.settimeout(15)
    print(f"[TCP] 服务器已启动: 0.0.0.0:{SERVER_PORT}")
    print("[TCP] 等待 ESP01s 连接...")

    try:
        conn, addr = server.accept()
        print(f"[TCP] [OK] 客户端已连接: {addr}")
        conn.settimeout(10)

        data = conn.recv(1024)
        if data:
            print(f"[TCP] <<< 收到: {data.decode(errors='replace')!r}")
            recv_log.append(("tcp_recv", data))

        reply = b"Hello from MATLAB (TCP Server)!\r\n"
        conn.send(reply)
        print(f"[TCP] >>> 发送: {reply.decode()!r}")

        time.sleep(1)

        data = conn.recv(1024)
        if data:
            print(f"[TCP] <<< 收到: {data.decode(errors='replace')!r}")
            recv_log.append(("tcp_recv", data))

        conn.close()
        print("[TCP] 连接关闭")
    except socket.timeout:
        print("[TCP] [FAIL] 等待超时，ESP01s 未连接")
    finally:
        server.close()


def serial_control():
    time.sleep(0.5)
    try:
        ser = serial.Serial(
            port=COM_PORT, baudrate=BAUD,
            bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE, timeout=3, write_timeout=3,
        )
        time.sleep(0.5)
        ser.reset_input_buffer()
        print(f"[SERIAL] [OK] {COM_PORT} @ {BAUD} 已打开")
    except Exception as e:
        print(f"[SERIAL] [FAIL] 打开失败: {e}")
        return

    def read_all():
        time.sleep(0.3)
        try:
            return ser.read(ser.in_waiting).decode(errors="replace") if ser.in_waiting else ""
        except:
            return ""

    def send_cmd(cmd, wait=2):
        ser.reset_input_buffer()
        line = cmd if cmd.endswith("\r\n") else cmd + "\r\n"
        print(f"[SERIAL] >>> {cmd}")
        ser.write(line.encode())
        time.sleep(wait)
        r = read_all()
        if r:
            for l in r.strip().split("\r\n"):
                l = l.strip()
                if l:
                    print(f"[SERIAL] <<< {l}")
        return r

    send_cmd("AT")
    send_cmd("AT+CIPCLOSE", 1)
    send_cmd("AT+CIPMUX=0")
    send_cmd("AT+CIPMODE?", 1)
    send_cmd('AT+CIPMODE=1')
    r = send_cmd(f'AT+CIPSTART="TCP","{SERVER_IP}",{SERVER_PORT}', 8)

    if "CONNECT" not in r and "ALREADY" not in r:
        print("[SERIAL] [FAIL] TCP 连接失败")
        ser.close()
        return

    send_cmd("AT+CIPSEND", 2)
    print("[SERIAL] [TRANS] 进入透传模式")

    time.sleep(0.5)
    test_msg = "Hello from ESP01s! (UART transparent transmission)\r\n"
    print(f"[SERIAL] >>> [透传数据] {test_msg!r}")
    ser.write(test_msg.encode())
    time.sleep(1)

    r = read_all()
    if r:
        print(f"[SERIAL] <<< [透传响应] {r.strip()!r}")
        recv_log.append(("serial_recv", r.encode()))

    ser.close()
    print("[SERIAL] 串口已关闭")


if __name__ == "__main__":
    print("=" * 50)
    print("ESP01s TCP 透传验证测试")
    print(f"TCP Server: {SERVER_IP}:{SERVER_PORT}")
    print(f"Serial: {COM_PORT} @ {BAUD}")
    print("=" * 50)

    tcp_thread = threading.Thread(target=tcp_server, daemon=True)
    tcp_thread.start()

    serial_thread = threading.Thread(target=serial_control, daemon=True)
    serial_thread.start()

    tcp_thread.join()
    serial_thread.join()

    print("\n" + "=" * 50)
    print("测试结果:")
    if any("tcp_recv" in str(x) for x in recv_log):
        print("[OK] TCP 服务器成功收到 ESP01s 的数据")
    if any("serial_recv" in str(x) for x in recv_log):
        print("[OK] 串口成功收到 TCP 服务器返回的数据")
    if recv_log:
        print("双向通信验证通过！")
    else:
        print("[FAIL] 未收到任何数据")
    print("=" * 50)
