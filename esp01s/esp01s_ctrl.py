import serial
import serial.tools.list_ports
import time
import logging
from typing import Union, Optional

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("ESP01S")


class ESP01S:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 5):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None
        self._buffer = b""

    def open(self):
        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.timeout,
            write_timeout=3,
        )
        log.info(f"已打开 {self.port} @ {self.baud}")
        time.sleep(0.5)
        self.ser.reset_input_buffer()

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
            log.info("串口已关闭")

    def flush(self):
        self._buffer = b""
        if self.ser:
            self.ser.reset_input_buffer()

    def _read_until(self, expect: Union[bytes, list[bytes]], timeout_s: Optional[float] = None) -> bytes:
        if timeout_s is None:
            timeout_s = self.timeout
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if self.ser and self.ser.in_waiting:
                self._buffer += self.ser.read(self.ser.in_waiting)
            if isinstance(expect, list):
                for e in expect:
                    if e in self._buffer:
                        return self._buffer
            else:
                if expect in self._buffer:
                    return self._buffer
            time.sleep(0.05)
        return self._buffer

    def command(self, cmd: str, expect: Union[bytes, list[bytes]] = b"OK", timeout_s: Optional[float] = None) -> bytes:
        self.flush()
        line = cmd if cmd.endswith("\r\n") else cmd + "\r\n"
        log.info(f">>> {cmd}")
        self.ser.write(line.encode())
        resp = self._read_until(expect, timeout_s)
        text = resp.decode("utf-8", errors="replace").strip()
        if text:
            for t in text.split("\r\n"):
                t = t.strip()
                if t:
                    log.info(f"<<< {t}")
        return resp

    def at_ready(self) -> bool:
        resp = self.command("AT")
        return b"OK" in resp

    def wifi_status(self) -> str:
        resp = self.command("AT+CWJAP?", b"OK", 8)
        text = resp.decode(errors="replace")
        if "+CWJAP:" in text:
            return text.split("+CWJAP:")[1].split("\r\n")[0].strip().strip('"')
        return "未连接 WiFi"

    def tcp_connect(self, host: str, port: int = 80, timeout_s: float = 10) -> bool:
        self.command("AT+CIPMUX=0")
        resp = self.command(f'AT+CIPSTART="TCP","{host}",{port}', [b"CONNECT", b"ALREADY CONNECTED"], timeout_s)
        return b"CONNECT" in resp or b"ALREADY CONNECTED" in resp

    def http_get(self, host: str, path: str = "/", port: int = 80) -> str:
        if not self.tcp_connect(host, port):
            return "TCP 连接失败"
        request = f"GET {path} HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\n\r\n"
        resp = self.command(f"AT+CIPSEND={len(request)}", b">", 5)
        if b">" not in resp:
            return "CIPSEND 失败"
        time.sleep(0.2)
        log.info(">>> [HTTP 数据] 发送 GET 请求...")
        self.ser.write(request.encode())
        time.sleep(3)
        self._read_until(b"CLOSED", 5)
        text = self._buffer.decode("utf-8", errors="replace")
        log.info(f"<<< [HTTP 响应] 共 {len(text)} 字符")
        return text

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *args):
        self.close()


def auto_detect_port():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        if "USB" in p.description.upper() or "SERIAL" in p.description.upper():
            log.info(f"检测到: {p.device} - {p.description}")
            return p.device
    log.warning("未自动检测到串口")
    return None


def demo():
    port = auto_detect_port() or "COM3"
    with ESP01S(port) as esp:
        if not esp.at_ready():
            log.error("ESP01S 无响应")
            return
        log.info(f"WiFi: {esp.wifi_status()}")
        html = esp.http_get("example.com")
        if "200 OK" in html:
            log.info("成功获取网页内容!")
            log.info("--- 网页 HTML 预览 ---")
            for line in html.split("\r\n"):
                print(line)
            log.info("--- 预览结束 ---")


if __name__ == "__main__":
    demo()
