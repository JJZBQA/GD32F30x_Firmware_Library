"""
stream_realtime.py — Serial capture engine with callback dispatch.

Receives CSV lines from GD32 via UART (STREAM mode), parses them,
and broadcasts to registered callbacks (filters, plotters, etc).

Usage:
    engine = StreamEngine(port='COM8', baud=115200)
    engine.add_callback(my_callback)
    engine.start()

    # from another thread, to stop:
    engine.stop()

Callback signature:
    def callback(frame: int, ts_us: int, data: dict, engine: StreamEngine):
        data keys: ax, ay, az, gx, gy, gz, temp, pressure, bmp_temp, altitude
"""

import threading
import time
import serial
from typing import Callable


class StreamEngine:
    def __init__(self, port='COM8', baud=115200, timeout=0.01):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self._ser = None
        self._running = False
        self._thread = None
        self._callbacks: list[Callable] = []
        self._latest = {}
        self._frame_count = 0
        self._drop_count = 0

    # ------------------------------------------------------------------
    #  Callback management
    # ------------------------------------------------------------------
    def add_callback(self, fn: Callable):
        self._callbacks.append(fn)

    def remove_callback(self, fn: Callable):
        self._callbacks.remove(fn)

    # ------------------------------------------------------------------
    #  Control
    # ------------------------------------------------------------------
    def start(self):
        self._ser = serial.Serial(self.port, self.baud, timeout=self.timeout)
        self._running = True
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()
        print(f"[StreamEngine] opened {self.port} @ {self.baud}")

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2)
        if self._ser and self._ser.is_open:
            self._ser.close()
        print("[StreamEngine] stopped")

    def send(self, cmd: str):
        """Send a command to the device (e.g. 'STREAM 100\\n' or 'STOP\\n')."""
        if self._ser and self._ser.is_open:
            self._ser.write(cmd.encode())
            if not cmd.endswith('\n'):
                self._ser.write(b'\n')

    @property
    def latest(self) -> dict:
        return dict(self._latest)

    @property
    def frame_count(self) -> int:
        return self._frame_count

    @property
    def drop_count(self) -> int:
        return self._drop_count

    # ------------------------------------------------------------------
    #  Internal
    # ------------------------------------------------------------------
    def _rx_loop(self):
        buf = b''
        expected_frame = 0
        while self._running:
            try:
                chunk = self._ser.read(1024)
                if not chunk:
                    continue
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    line = line.strip()
                    if not line:
                        continue
                    self._parse_line(line.decode('utf-8', errors='replace'), expected_frame)
                    expected_frame = self._frame_count + 1
            except serial.SerialException:
                break
            except Exception as e:
                print(f"[StreamEngine] error: {e}")

    def _parse_line(self, line: str, expected: int):
        parts = line.split(',')
        if len(parts) < 8:
            return

        try:
            frame = int(parts[0])
            ts_us = int(parts[1])
            data = {
                'ax': float(parts[2]), 'ay': float(parts[3]), 'az': float(parts[4]),
                'gx': float(parts[5]), 'gy': float(parts[6]), 'gz': float(parts[7]),
                'temp': float(parts[8]) if len(parts) > 8 else 0.0,
                'pressure': float(parts[9]) if len(parts) > 9 else 0.0,
                'bmp_temp': float(parts[10]) if len(parts) > 10 else 0.0,
                'altitude': float(parts[11]) if len(parts) > 11 else 0.0,
            }
        except ValueError:
            return

        # detect frame drops
        if expected > 0 and frame != expected:
            self._drop_count += abs(frame - expected)

        self._latest = data
        self._frame_count = frame

        for cb in self._callbacks:
            try:
                cb(frame, ts_us, data, self)
            except Exception as e:
                print(f"[StreamEngine] callback error: {e}")


# ------------------------------------------------------------------
#  Convenience context manager
# ------------------------------------------------------------------
class StreamSession:
    def __init__(self, port='COM8', baud=115200):
        self.engine = StreamEngine(port, baud)

    def __enter__(self):
        self.engine.start()
        return self.engine

    def __exit__(self, *args):
        self.engine.stop()
