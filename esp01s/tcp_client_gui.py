import os, sys
os.environ["PYTHONIOENCODING"] = "utf-8"

import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox
import socket, threading, time


class TCPClient:
    def __init__(self):
        self.sock = None
        self.connected = False
        self.running = False
        self.on_data = None
        self.on_status = None

    def connect(self, host, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.settimeout(5)
        self.sock.connect((host, port))
        self.connected = True
        self.running = True
        thread = threading.Thread(target=self.read_loop, daemon=True)
        thread.start()
        return f"已连接 {host}:{port}"

    def disconnect(self):
        self.running = False
        self.connected = False
        if self.sock:
            try: self.sock.close()
            except: pass
        return "已断开连接"

    def send(self, data):
        if self.sock and self.connected:
            self.sock.send((data + "\r\n").encode("utf-8"))
            return True
        return False

    def send_raw(self, data):
        if self.sock and self.connected:
            self.sock.send(data.encode("utf-8") if isinstance(data, str) else data)
            return True
        return False

    def read_loop(self):
        while self.running:
            try:
                if self.sock:
                    data = self.sock.recv(4096)
                    if data:
                        if self.on_data:
                            self.on_data(data)
                    else:
                        if self.on_status:
                            self.on_status("连接已断开")
                        self.connected = False
                        self.running = False
                        break
            except socket.timeout:
                continue
            except:
                if self.running:
                    if self.on_status:
                        self.on_status("连接异常断开")
                self.connected = False
                self.running = False
                break
            time.sleep(0.01)


class TCPClientGUI:
    def __init__(self):
        self.client = TCPClient()

        self.root = tk.Tk()
        self.root.title("PC TCP 客户端 - ESP01S 透传")
        self.root.geometry("720x620")

        style = ttk.Style()
        style.theme_use("vista")

        main = ttk.Frame(self.root, padding=8)
        main.pack(fill=tk.BOTH, expand=True)

        # === 连接配置 ===
        f1 = ttk.LabelFrame(main, text="连接配置", padding=6)
        f1.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(f1, text="IP 地址:").pack(side=tk.LEFT)
        self.ip_var = tk.StringVar(value="10.187.168.216")
        ttk.Entry(f1, textvariable=self.ip_var, width=18).pack(side=tk.LEFT, padx=3)

        ttk.Label(f1, text="端口:").pack(side=tk.LEFT, padx=(6, 0))
        self.port_var = tk.StringVar(value="8080")
        ttk.Entry(f1, textvariable=self.port_var, width=8).pack(side=tk.LEFT, padx=3)

        self.btn_con = ttk.Button(f1, text="连接", width=8, command=self.toggle_connect)
        self.btn_con.pack(side=tk.LEFT, padx=(10, 0))

        self.sta_lab = ttk.Label(f1, text="● 未连接", foreground="gray")
        self.sta_lab.pack(side=tk.LEFT, padx=(8, 0))

        # === 数据发送 ===
        f2 = ttk.LabelFrame(main, text="数据发送", padding=6)
        f2.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(f2, text="发送内容:").pack(side=tk.LEFT)
        self.send_var = tk.StringVar()
        self.send_entry = ttk.Entry(f2, textvariable=self.send_var, width=45)
        self.send_entry.pack(side=tk.LEFT, padx=3, fill=tk.X, expand=True)
        self.send_entry.bind("<Return>", lambda e: self.cmd_send())

        self.btn_send = ttk.Button(f2, text="📤 发送", command=self.cmd_send)
        self.btn_send.pack(side=tk.LEFT, padx=2)
        ttk.Button(f2, text="发送原始(无换行)", command=self.cmd_send_raw).pack(side=tk.LEFT, padx=2)

        f2b = ttk.Frame(f2)
        f2b.pack(fill=tk.X, pady=(3, 0))
        self.auto_send_var = tk.StringVar()
        ttk.Label(f2b, text="定时发送:").pack(side=tk.LEFT)
        ttk.Entry(f2b, textvariable=self.auto_send_var, width=30).pack(side=tk.LEFT, padx=3)
        self.auto_on = False
        self.btn_auto = ttk.Button(f2b, text="▶ 开始定时", width=10, command=self.toggle_auto_send)
        self.btn_auto.pack(side=tk.LEFT, padx=2)
        ttk.Label(f2b, text="间隔(ms):").pack(side=tk.LEFT, padx=(6, 0))
        self.interval_var = tk.StringVar(value="1000")
        ttk.Entry(f2b, textvariable=self.interval_var, width=6).pack(side=tk.LEFT, padx=2)

        # === 接收数据 ===
        f3 = ttk.LabelFrame(main, text="接收数据（透传）", padding=4)
        f3.pack(fill=tk.BOTH, expand=True)

        btn_frame = ttk.Frame(f3)
        btn_frame.pack(fill=tk.X)
        self.auto_scroll = tk.BooleanVar(value=True)
        ttk.Checkbutton(btn_frame, text="自动滚动", variable=self.auto_scroll).pack(side=tk.LEFT)
        ttk.Button(btn_frame, text="清空", width=6, command=self.clear_recv).pack(side=tk.RIGHT, padx=2)
        ttk.Button(btn_frame, text="保存到文件", width=10, command=self.save_to_file).pack(side=tk.RIGHT, padx=2)

        self.recv_text = scrolledtext.ScrolledText(f3, wrap=tk.WORD, font=("Consolas", 10),
                                                     bg="#1e1e1e", fg="#d4d4d4", insertbackground="white",
                                                     state=tk.DISABLED)
        self.recv_text.pack(fill=tk.BOTH, expand=True, pady=(2, 0))
        self.recv_text.tag_config("recv", foreground="#ce9178")
        self.recv_text.tag_config("send", foreground="#569cd6")
        self.recv_text.tag_config("info", foreground="#6a9955")
        self.recv_text.tag_config("err", foreground="#f44747")

        self.log_msg(">> PC TCP 客户端已启动", "info")
        self.log_msg(">> 目标: ESP01S Server 10.187.168.216:8080", "info")

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.client.on_data = self.on_tcp_data
        self.client.on_status = self.on_tcp_status

    def log_msg(self, msg, tag=""):
        self.recv_text.config(state=tk.NORMAL)
        self.recv_text.insert(tk.END, msg + "\n", tag)
        if self.auto_scroll.get():
            self.recv_text.see(tk.END)
        self.recv_text.config(state=tk.DISABLED)

    def on_tcp_data(self, data):
        text = data.decode("utf-8", errors="replace")
        self.root.after(0, lambda: self.log_msg(text.rstrip(), "recv"))

    def on_tcp_status(self, msg):
        self.root.after(0, lambda: self._update_status(msg))

    def _update_status(self, msg):
        self.log_msg(f">> {msg}", "info")
        self.btn_con.config(text="连接")
        self.sta_lab.config(text="● 未连接", foreground="gray")
        self.client.connected = False

    def toggle_connect(self):
        if self.client.connected:
            msg = self.client.disconnect()
            self.btn_con.config(text="连接")
            self.sta_lab.config(text="● 未连接", foreground="gray")
            self.log_msg(msg, "info")
        else:
            host = self.ip_var.get().strip()
            try:
                port = int(self.port_var.get().strip())
            except:
                messagebox.showerror("错误", "端口格式错误")
                return
            try:
                msg = self.client.connect(host, port)
                self.btn_con.config(text="断开")
                self.sta_lab.config(text=f"● {host}:{port}", foreground="#4ec9b0")
                self.log_msg(msg, "info")
            except Exception as e:
                messagebox.showerror("连接失败", str(e))

    def cmd_send(self):
        data = self.send_var.get()
        if not data: return
        self.send_var.set("")
        if self.client.send(data):
            self.log_msg(f">>> {data}", "send")
        else:
            self.log_msg("!! 发送失败，未连接", "err")

    def cmd_send_raw(self):
        data = self.send_var.get()
        if not data: return
        self.send_var.set("")
        if self.client.send_raw(data):
            self.log_msg(f">>> [raw] {data}", "send")
        else:
            self.log_msg("!! 发送失败，未连接", "err")

    def toggle_auto_send(self):
        if self.auto_on:
            self.auto_on = False
            self.btn_auto.config(text="▶ 开始定时")
        else:
            data = self.auto_send_var.get()
            if not data:
                messagebox.showwarning("提示", "请先输入定时发送的内容")
                return
            self.auto_on = True
            self.btn_auto.config(text="⏹ 停止定时")
            threading.Thread(target=self.auto_send_loop, daemon=True).start()

    def auto_send_loop(self):
        data = self.auto_send_var.get()
        try:
            interval = int(self.interval_var.get())
        except:
            interval = 1000
        while self.auto_on and self.client.connected:
            self.client.send(data)
            self.root.after(0, lambda: self.log_msg(f">>> [定时] {data}", "send"))
            time.sleep(interval / 1000)

    def clear_recv(self):
        self.recv_text.config(state=tk.NORMAL)
        self.recv_text.delete(1.0, tk.END)
        self.recv_text.config(state=tk.DISABLED)

    def save_to_file(self):
        from tkinter import filedialog
        fp = filedialog.asksaveasfilename(defaultextension=".log", filetypes=[("日志文件", "*.log"), ("文本文件", "*.txt")])
        if fp:
            with open(fp, "w", encoding="utf-8") as f:
                f.write(self.recv_text.get(1.0, tk.END))
            self.log_msg(f">> 已保存到 {fp}", "info")

    def on_close(self):
        self.client.disconnect()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    TCPClientGUI().run()
