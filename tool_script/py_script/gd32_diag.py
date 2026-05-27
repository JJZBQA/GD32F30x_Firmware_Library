#!/usr/bin/env python3
"""
GD32 + ESP01s 综合诊断工具
- 串口 (COM8) 监视 MCU printf 输出
- TCP 连接 esp01s.local:3333 逐命令测试
- 显示完整的时间线：MCU 收到什么 → MCU 处理 → MCU 回复 → TCP 收到
"""

import serial, socket, time, struct, threading, sys

TCP_HOST = "esp01s.local"
TCP_PORT = 3333
SERIAL_PORT = "COM8"
SERIAL_BAUD = 115200
CMD_DELAY = 1.5  # seconds between commands

tests = [
    ("PING",       b"PING\r\n",         "text"),
    ("HELP",       b"HELP\r\n",         "text"),
    ("STATUS",     b"STATUS\r\n",       "text"),
    ("ECHO hello", b"ECHO hello\r\n",   "text"),
    ("GET IMU",    b"GET IMU\r\n",      "bin"),
]

mcu_lines = []
mcu_lock = threading.Lock()

def serial_reader(ser):
    buf = b""
    while True:
        try:
            c = ser.read(1)
            if c:
                buf += c
                if c == b"\n":
                    line = buf.decode("utf-8", errors="replace").rstrip("\r\n")
                    with mcu_lock:
                        mcu_lines.append((time.time(), line))
                    print(f"  [MCU] {line}")
                    buf = b""
        except serial.SerialException:
            break
        except:
            break

def read_tcp_line(sock, timeout=3):
    """Read TCP until \\n"""
    sock.settimeout(timeout)
    data = b""
    try:
        while True:
            c = sock.recv(1)
            if not c:
                break
            data += c
            if c == b"\n":
                break
    except socket.timeout:
        pass
    except:
        pass
    return data

def read_tcp_exact(sock, n, timeout=3):
    """Read exactly n bytes"""
    sock.settimeout(timeout)
    data = b""
    try:
        while len(data) < n:
            chunk = sock.recv(n - len(data))
            if not chunk:
                break
            data += chunk
    except socket.timeout:
        pass
    except:
        pass
    return data

def test_command(tcp, label, cmd_bytes, mode):
    t0 = time.time()
    print(f"\n{'='*60}")
    print(f"[{t0-t0:6.1f}s] >>> SEND: {label}")
    print(f"      bytes: {cmd_bytes!r}")

    # flush MCU buffer before
    with mcu_lock:
        before_idx = len(mcu_lines)

    tcp.sendall(cmd_bytes)
    t1 = time.time()
    print(f"[{t1-t0:6.1f}s] >>> sent ({len(cmd_bytes)}B)")

    time.sleep(0.2)  # let MCU process

    if mode == "text":
        resp = read_tcp_line(tcp)
        t2 = time.time()
        if resp:
            print(f"[{t2-t0:6.1f}s] <<< TCP recv: {resp!r}")
            print(f"      decoded: {resp.decode(errors='replace').strip()}")
        else:
            print(f"[{t2-t0:6.1f}s] <<< TCP recv: (empty / timeout)")

    elif mode == "bin":
        # Read header line
        resp = read_tcp_line(tcp)
        t2 = time.time()
        if not resp:
            print(f"[{t2-t0:6.1f}s] <<< TCP recv: (timeout on header)")
            return
        print(f"[{t2-t0:6.1f}s] <<< TCP header: {resp!r}")
        print(f"      {resp.decode(errors='replace').strip()}")

        # Parse header
        parts = resp.decode(errors='replace').strip().split()
        if len(parts) >= 5 and parts[0] == "OK" and parts[1] == "BIN":
            nbytes = int(parts[4])
            raw = read_tcp_exact(tcp, nbytes)
            t3 = time.time()
            print(f"[{t3-t0:6.1f}s] <<< TCP payload: {len(raw)}/{nbytes} bytes")
            if len(raw) >= 40:
                vals = struct.unpack("<10f", raw[:40])
                print(f"      imu10: [{', '.join(f'{v:+.3f}' for v in vals)}]")
            elif len(raw) > 0:
                print(f"      raw({len(raw)}B): {raw.hex()}")
            else:
                print(f"      (empty payload - TIMEOUT)")
        else:
            print(f"      (not a BIN response, got: {resp})")

    time.sleep(0.3)
    # Show MCU lines that appeared during this command
    with mcu_lock:
        new_lines = mcu_lines[before_idx:]
    if new_lines:
        print(f"  [MCU during cmd:]")
        for ts, line in new_lines:
            print(f"    [{ts-t0:6.1f}s] {line}")
    else:
        print(f"  [MCU: no output during this command]")

    time.sleep(CMD_DELAY - 0.5)  # rest between commands

def main():
    print("=" * 60)
    print("GD32 + ESP01s 综合诊断")
    print("=" * 60)
    print()

    # --- Serial ---
    print(f"[SYS] Opening {SERIAL_PORT} @ {SERIAL_BAUD}...")
    try:
        ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=0.1)
        print(f"[SYS] Serial OK")
        threading.Thread(target=serial_reader, args=(ser,), daemon=True).start()
    except Exception as e:
        print(f"[SYS] Serial FAIL: {e}")
        ser = None
        print("[SYS] Continuing without serial monitor")

    time.sleep(0.5)
    # Flush any early MCU boot messages
    with mcu_lock:
        mcu_lines.clear()
    time.sleep(0.3)

    # --- TCP ---
    print(f"[SYS] Resolving {TCP_HOST}...")
    try:
        ip = socket.gethostbyname(TCP_HOST)
        print(f"[SYS] {TCP_HOST} -> {ip}")
    except:
        ip = TCP_HOST
        print(f"[SYS] Using {ip} as-is")

    print(f"[SYS] Connecting TCP {ip}:{TCP_PORT}...")
    tcp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tcp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    tcp.settimeout(5)
    try:
        tcp.connect((ip, TCP_PORT))
        print(f"[SYS] TCP connected")
    except Exception as e:
        print(f"[SYS] TCP FAIL: {e}")
        if ser: ser.close()
        sys.exit(1)

    time.sleep(0.5)
    # flush any stale MCU lines from TCP connect event
    with mcu_lock:
        mcu_lines.clear()

    # --- Run tests ---
    t_start = time.time()
    try:
        for label, cmd_bytes, mode in tests:
            test_command(tcp, label, cmd_bytes, mode)
    finally:
        tcp.close()
        if ser:
            ser.close()

    print(f"\n{'='*60}")
    print("DONE")
    print(f"{'='*60}")

if __name__ == "__main__":
    main()
