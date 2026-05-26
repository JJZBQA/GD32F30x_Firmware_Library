import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox
import threading
import time
from typing import Optional
import serial
import serial.tools.list_ports


class ESP01S:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 3):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.ser: Optional[serial.Serial] = None

    def open(self) -> str:
        try:
            self.ser = serial.Serial(
                port=self.port, baudrate=self.baud,
                bytesize=serial.EIGHTBITS, parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE, timeout=self.timeout, write_timeout=3,
            )
            time.sleep(0.5)
            self.ser.reset_input_buffer()
            return f"已打开 {self.port} @ {self.baud}"
        except Exception as e:
            return f"打开失败: {e}"

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
            return "串口已关闭"
        return "串口未打开"

    def command(self, cmd: str, wait_s: float = 3) -> str:
        if not self.ser or not self.ser.is_open:
            return "错误: 串口未打开"
        try:
            self.ser.reset_input_buffer()
            line = cmd if cmd.endswith("\r\n") else cmd + "\r\n"
            self.ser.write(line.encode())
            deadline = time.time() + wait_s
            buf = b""
            while time.time() < deadline:
                if self.ser.in_waiting:
                    buf += self.ser.read(self.ser.in_waiting)
                if b"OK" in buf or b"ERROR" in buf or b">" in buf or b"CONNECT" in buf or b"CLOSED" in buf:
                    time.sleep(0.2)
                    if self.ser.in_waiting:
                        buf += self.ser.read(self.ser.in_waiting)
                    break
                time.sleep(0.05)
            text = buf.decode("utf-8", errors="replace").strip()
            return text if text else "(无响应)"
        except Exception as e:
            return f"命令错误: {e}"

    def http_get(self, host: str, path: str = "/", port: int = 80, log_callback=None):
        def log(msg):
            if log_callback:
                log_callback(msg)

        log("--- HTTP GET ---")
        r = self.command("AT+CIPMUX=0")
        log(r)
        r = self.command(f'AT+CIPSTART="TCP","{host}",{port}', 10)
        log(r)
        if "CONNECT" not in r and "ALREADY" not in r:
            return "TCP 连接失败"

        request = f"GET {path} HTTP/1.1\r\nHost: {host}\r\nConnection: close\r\n\r\n"
        r = self.command(f"AT+CIPSEND={len(request)}", 5)
        log(r)
        if ">" not in r:
            self.command("AT+CIPCLOSE")
            return "CIPSEND 失败"

        time.sleep(0.2)
        if self.ser and self.ser.is_open:
            self.ser.write(request.encode())
        log("(发送 HTTP 请求...)")
        time.sleep(3)
        try:
            buf = b""
            deadline = time.time() + 5
            while time.time() < deadline:
                if self.ser and self.ser.in_waiting:
                    buf += self.ser.read(self.ser.in_waiting)
                if b"CLOSED" in buf:
                    break
                time.sleep(0.05)
            text = buf.decode("utf-8", errors="replace").strip()
            log(text)
            return "完成" if text else "(空响应)"
        except Exception as e:
            return f"读取响应错误: {e}"

    def is_open(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def __del__(self):
        self.close()


class ESP01SGui:
    def __init__(self):
        self.esp: Optional[ESP01S] = None
        self.root = tk.Tk()
        self.root.title("ESP01S 控制终端")
        self.root.geometry("780x680")
        self.root.resizable(True, True)

        style = ttk.Style()
        style.theme_use("vista")

        main = ttk.Frame(self.root, padding=8)
        main.pack(fill=tk.BOTH, expand=True)

        # === 串口配置区 ===
        cfg = ttk.LabelFrame(main, text="串口配置", padding=6)
        cfg.pack(fill=tk.X, pady=(0, 6))

        ttk.Label(cfg, text="端口:").grid(row=0, column=0, sticky=tk.W)
        self.port_var = tk.StringVar(value="COM3")
        self.port_combo = ttk.Combobox(cfg, textvariable=self.port_var, width=28, state="normal")
        self.port_combo.grid(row=0, column=1, padx=4)
        ttk.Button(cfg, text="🔍 扫描", width=8, command=self.scan_ports).grid(row=0, column=2, padx=2)

        ttk.Label(cfg, text="波特率:").grid(row=0, column=3, sticky=tk.W, padx=(12, 0))
        self.baud_var = tk.StringVar(value="115200")
        baud_combo = ttk.Combobox(cfg, textvariable=self.baud_var, width=10,
                                   values=["9600", "19200", "38400", "57600", "74880", "115200", "230400", "921600"],
                                   state="readonly")
        baud_combo.grid(row=0, column=4, padx=4)

        self.btn_connect = ttk.Button(cfg, text="🔌 连接", width=10, command=self.toggle_connect)
        self.btn_connect.grid(row=0, column=5, padx=(12, 0))

        self.status_label = ttk.Label(cfg, text="● 未连接", foreground="gray")
        self.status_label.grid(row=0, column=6, padx=(8, 0), sticky=tk.W)

        # === 快捷操作区 ===
        actions = ttk.LabelFrame(main, text="快捷操作", padding=6)
        actions.pack(fill=tk.X, pady=(0, 6))

        ttk.Button(actions, text="AT 测试", command=lambda: self.run_cmd("AT")).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="WiFi 状态", command=lambda: self.run_cmd("AT+CWJAP?")).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="IP 地址", command=lambda: self.run_cmd("AT+CIFSR")).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="模块信息", command=lambda: self.run_cmd("AT+GMR")).pack(side=tk.LEFT, padx=2)
        ttk.Button(actions, text="重启模块", command=self.cmd_restart).pack(side=tk.LEFT, padx=2)

        # === HTTP 请求区 ===
        http_frame = ttk.LabelFrame(main, text="HTTP 请求", padding=6)
        http_frame.pack(fill=tk.X, pady=(0, 6))

        ttk.Label(http_frame, text="URL:").pack(side=tk.LEFT)
        self.url_var = tk.StringVar(value="example.com")
        ttk.Entry(http_frame, textvariable=self.url_var, width=50).pack(side=tk.LEFT, padx=4, fill=tk.X, expand=True)
        self.btn_http = ttk.Button(http_frame, text="🌐 GET 请求", command=self.cmd_http_get)
        self.btn_http.pack(side=tk.LEFT, padx=2)

        # === 命令发送区 ===
        cmd_frame = ttk.LabelFrame(main, text="AT 命令发送", padding=6)
        cmd_frame.pack(fill=tk.X, pady=(0, 6))

        self.cmd_var = tk.StringVar()
        ttk.Entry(cmd_frame, textvariable=self.cmd_var, width=60).pack(side=tk.LEFT, padx=2, fill=tk.X, expand=True)
        ttk.Button(cmd_frame, text="📤 发送", command=self.cmd_send).pack(side=tk.LEFT, padx=2)

        # === 日志输出区 ===
        log_frame = ttk.LabelFrame(main, text="交互日志", padding=4)
        log_frame.pack(fill=tk.BOTH, expand=True)

        self.log_area = scrolledtext.ScrolledText(log_frame, wrap=tk.WORD, font=("Consolas", 10), bg="#1e1e1e", fg="#d4d4d4", insertbackground="white")
        self.log_area.pack(fill=tk.BOTH, expand=True)
        self.log_area.tag_config("send", foreground="#569cd6")
        self.log_area.tag_config("recv", foreground="#ce9178")
        self.log_area.tag_config("info", foreground="#6a9955")
        self.log_area.tag_config("err", foreground="#f44747")

        self.log(">> ESP01S 控制终端已启动", "info")
        self.scan_ports()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def log(self, msg: str, tag: str = ""):
        self.log_area.insert(tk.END, msg + "\n", tag)
        self.log_area.see(tk.END)
        self.root.update_idletasks()

    def log_callback(self, msg):
        if msg.startswith(">>>"):
            self.log(msg, "send")
        elif msg.startswith("<<<") or msg.startswith("(") or msg.startswith("---"):
            self.log(msg, "info")
        else:
            self.log(msg, "recv")

    def scan_ports(self):
        ports = serial.tools.list_ports.comports()
        names = [p.device for p in ports]
        self.port_combo["values"] = names
        if names:
            if self.port_var.get() not in names:
                self.port_var.set(names[0])
            self.log(f"扫描到串口: {', '.join(names)}", "info")
        else:
            self.log("未检测到串口", "err")

    def run_cmd(self, cmd):
        if not self.esp or not self.esp.is_open():
            messagebox.showwarning("提示", "请先连接串口")
            return
        def task():
            self.log(f">>> {cmd}", "send")
            r = self.esp.command(cmd)
            self.log(r, "recv")
        threading.Thread(target=task, daemon=True).start()

    def cmd_send(self):
        cmd = self.cmd_var.get().strip()
        if not cmd:
            return
        self.cmd_var.set("")
        self.run_cmd(cmd)

    def cmd_restart(self):
        self.run_cmd("AT+RST")
        self.log("(等待模块重启 3 秒...)", "info")
        time.sleep(3)
        if self.esp:
            self.run_cmd("AT")

    def cmd_http_get(self):
        if not self.esp or not self.esp.is_open():
            messagebox.showwarning("提示", "请先连接串口")
            return

        url = self.url_var.get().strip()
        if not url:
            messagebox.showwarning("提示", "请输入 URL")
            return
        if url.startswith("http://"):
            url = url[7:]
        if url.startswith("https://"):
            messagebox.showwarning("提示", "ESP01S 不支持 HTTPS，请用 HTTP")
            return
        path = "/"
        if "/" in url:
            idx = url.index("/")
            path = url[idx:]
            url = url[:idx]
        if ":" in url:
            parts = url.split(":")
            host = parts[0]
            port = int(parts[1])
        else:
            host = url
            port = 80

        def task():
            self.btn_http.config(state=tk.DISABLED)
            self.esp.http_get(host, path, port, log_callback=self.log_callback)
            self.btn_http.config(state=tk.NORMAL)

        threading.Thread(target=task, daemon=True).start()

    def toggle_connect(self):
        if self.esp and self.esp.is_open():
            r = self.esp.close()
            self.log(r, "info")
            self.btn_connect.config(text="🔌 连接")
            self.status_label.config(text="● 未连接", foreground="gray")
        else:
            port = self.port_var.get().strip()
            try:
                baud = int(self.baud_var.get())
            except ValueError:
                messagebox.showerror("错误", "波特率无效")
                return
            self.esp = ESP01S(port, baud)
            r = self.esp.open()
            self.log(r, "info")
            if self.esp.is_open():
                self.btn_connect.config(text="🔌 断开")
                self.status_label.config(text=f"● 已连接 {port}", foreground="#4ec9b0")
                threading.Thread(target=self._auto_test, daemon=True).start()
            else:
                self.status_label.config(text="● 连接失败", foreground="red")

    def _auto_test(self):
        time.sleep(0.5)
        self.log(">>> AT", "send")
        r = self.esp.command("AT")
        self.log(r, "recv")

    def on_close(self):
        if self.esp:
            self.esp.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    app = ESP01SGui()
    app.run()
