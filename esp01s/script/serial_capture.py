"""Capture serial output from COM8 (MCU debug UART)."""
import time
import sys
import re
from pathlib import Path

try:
    import serial
except ImportError:
    print("Install pyserial: pip install pyserial")
    sys.exit(1)

PORT = "COM8"
BAUD = 115200
TIMEOUT = 60

def capture(duration=30, label=""):
    out = []
    out.append(f"=== Serial Capture: {PORT} @ {BAUD} ===")
    out.append(f"=== {label} ===")
    out.append(f"=== Started: {time.strftime('%Y-%m-%d %H:%M:%S')} ===\n")

    try:
        ser = serial.Serial(PORT, BAUD, timeout=1)
    except serial.SerialException as e:
        print(f"[ERR] Cannot open {PORT}: {e}")
        return

    ser.reset_input_buffer()
    deadline = time.time() + duration
    try:
        while time.time() < deadline:
            line = ser.readline()
            if line:
                text = line.decode(errors="replace").rstrip("\r\n")
                out.append(text)
                print(text)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()

    out.append(f"\n=== Ended: {time.strftime('%Y-%m-%d %H:%M:%S')} ===")
    return "\n".join(out)

if __name__ == "__main__":
    duration = int(sys.argv[1]) if len(sys.argv) > 1 else 30
    label = sys.argv[2] if len(sys.argv) > 2 else ""
    result = capture(duration, label)
    if result:
        logpath = Path(__file__).parent.parent.parent / f"Doc/md/log/log_000010.md"
        with open(logpath, "w", encoding="utf-8") as f:
            f.write(result + "\n")
        print(f"\n[SAVED] {logpath}")
