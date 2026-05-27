#!/usr/bin/env python3
"""Loss test with retry + reconnect on failure"""
import serial, socket, time, struct, threading

TCP_HOST = "esp01s.local"
TCP_PORT = 3333
SERIAL_PORT = "COM8"
SERIAL_BAUD = 115200

mcu_log = []
mcu_lock = threading.Lock()

def serial_reader(ser):
    buf = b""
    while True:
        try:
            d = ser.read(1)
            if d:
                buf += d
                if d == b"\n":
                    with mcu_lock:
                        mcu_log.append((time.time(), buf.decode("utf-8", errors="replace").rstrip("\r\n")))
                    buf = b""
        except: break

def flush_serial(ser, ms=500):
    if not ser: return
    ser.timeout = 0.1
    t = time.time()
    while time.time() - t < ms/1000:
        ser.read(1024)
    ser.timeout = 0.5

class TcpClient:
    def __init__(self):
        self.sock = None
        self._buf = b""

    def connect(self):
        ip = socket.gethostbyname(TCP_HOST)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(5)
        self.sock.connect((ip, TCP_PORT))
        self._buf = b""

    def close(self):
        if self.sock:
            try: self.sock.close()
            except: pass
        self.sock = None
        self._buf = b""

    def reconnect(self):
        self.close()
        time.sleep(0.3)
        self.connect()

    def read_until(self, marker, timeout=5):
        deadline = time.time() + timeout
        while marker not in self._buf:
            remaining = deadline - time.time()
            if remaining <= 0: break
            self.sock.settimeout(min(remaining, 1))
            try:
                chunk = self.sock.recv(4096)
                if not chunk: break
                self._buf += chunk
            except socket.timeout: continue
            except: break
        if marker in self._buf:
            idx = self._buf.index(marker) + len(marker)
            data = self._buf[:idx]
            self._buf = self._buf[idx:]
            return data
        return b""

    def read_exact(self, n, timeout=5):
        deadline = time.time() + timeout
        while len(self._buf) < n:
            remaining = deadline - time.time()
            if remaining <= 0: break
            self.sock.settimeout(min(remaining, 1))
            try:
                chunk = self.sock.recv(4096)
                if not chunk: break
                self._buf += chunk
            except socket.timeout: continue
            except: break
        if len(self._buf) >= n:
            data = self._buf[:n]
            self._buf = self._buf[n:]
            return data
        return b""


def run_test():
    print("=" * 60)
    print("GD32 + ESP01s loss/RTT test (retry + reconnect)")
    print("=" * 60)

    ser = None
    try:
        ser = serial.Serial(SERIAL_PORT, SERIAL_BAUD, timeout=0.5)
        print(f"[SYS] Serial {SERIAL_PORT} OK")
        threading.Thread(target=serial_reader, args=(ser,), daemon=True).start()
        flush_serial(ser, 800)
    except Exception as e:
        print(f"[SYS] Serial FAIL: {e}")
    with mcu_lock: mcu_log.clear()

    def do_one(cmd, resp_chk, max_retry=2):
        """send command, wait for response, retry on any failure.
        resp_chk(text) returns parsed result or None."""
        for attempt in range(max_retry):
            try:
                tcp.sock.sendall(cmd)
            except:
                break

            resp = tcp.read_until(b"\n", timeout=5)
            if not resp:
                print(f"         [retry #{attempt+1} timeout]", end="")
                continue

            text = resp.decode(errors="replace").strip()
            result = resp_chk(text)
            if result is not None:
                return (0, result)
            print(f"         [retry #{attempt+1} bad: {text[:40]}]", end="")

        print()
        return (1, None)

    # --- PING x50 ---
    print(f"\n{'='*60}")
    print("TEST 1: PING x50")
    print(f"{'='*60}")
    tcp = TcpClient()
    tcp.connect()
    time.sleep(0.3)

    def chk_ping(text):
        return text if "OK PONG" in text else None

    rtts = []
    ok = 0
    for i in range(50):
        t0 = time.time()
        err, result = do_one(b"PING\r\n", chk_ping, max_retry=2)
        t1 = time.time()
        if not err:
            ok += 1
            rtt = (t1 - t0) * 1000
            rtts.append(rtt)
            if i < 5 or (i+1) % 10 == 0:
                print(f"  [{i+1:3d}/50] OK  RTT={rtt:6.1f}ms")
        else:
            print(f"  [{i+1:3d}/50] --- FAIL after retry")
    tcp.close()
    print(f"\n  PING: {ok}/50 OK, loss={(50-ok)/50*100:.1f}%")
    if rtts: print(f"  RTT: min={min(rtts):.1f}  avg={sum(rtts)/len(rtts):.1f}  max={max(rtts):.1f}")

    time.sleep(2)
    with mcu_lock: mcu_log.clear()

    # --- GET IMU x30 ---
    print(f"\n{'='*60}")
    print("TEST 2: GET IMU x30")
    print(f"{'='*60}")
    tcp = TcpClient()
    tcp.connect()
    time.sleep(0.3)

    def chk_imu(text):
        if not text.startswith("OK BIN"):
            return None
        parts = text.split()
        if len(parts) < 5:
            return None
        try:
            nbytes = int(parts[4])
        except:
            return None
        raw = tcp.read_exact(nbytes, timeout=5)
        if len(raw) < nbytes:
            return None
        try:
            vals = struct.unpack("<10f", raw[:nbytes])
        except:
            return None
        sane = abs(vals[9] - 1000) < 500 and all(-500 < v < 500 for v in vals[:9])
        if not sane:
            return None
        return vals

    rtts = []
    ok = 0
    for i in range(30):
        t0 = time.time()
        err, result = do_one(b"GET IMU\r\n", chk_imu, max_retry=2)
        t1 = time.time()
        if not err:
            ok += 1
            rtt = (t1 - t0) * 1000
            rtts.append(rtt)
            if ok <= 3 or (i+1) % 5 == 0:
                print(f"  [{i+1:3d}/30] OK  RTT={rtt:6.1f}ms  "
                      f"[{result[0]:+.1f},{result[1]:+.1f},{result[2]:+.1f}...]")
        else:
            print(f"  [{i+1:3d}/30] --- FAIL after retry")
    tcp.close()

    loss = 30 - ok
    print(f"\n  GET IMU: {ok}/30 OK, {loss}/30 fail ({loss/30*100:.1f}%)")
    if rtts: print(f"  RTT: min={min(rtts):.1f}  avg={sum(rtts)/len(rtts):.1f}  max={max(rtts):.1f}")

    if ser: ser.close()
    print(f"\n{'='*60}\nDONE\n{'='*60}")

if __name__ == "__main__":
    run_test()
