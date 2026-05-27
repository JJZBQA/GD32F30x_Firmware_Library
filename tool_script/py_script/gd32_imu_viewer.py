import tkinter as tk
from tkinter import ttk, scrolledtext
import threading, time, struct, socket
from collections import deque
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

HOST = "esp01s.local"
PORT = 3333
AXIS_LABELS = ["acc_x","acc_y","acc_z","gyro_x","gyro_y","gyro_z",
               "mag_x","mag_y","mag_z","pressure"]

class IMUClient:
    def __init__(self):
        self.sock = None
        self.connected = False
        self.running = False
        self.on_log = None
        self._buf = b""  # persistent TCP recv buffer

    def connect(self, host, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(3)
        self.sock.connect((host, port))
        self.connected = True
        self.running = True
        self._buf = b""
        self._log(f"Connected {host}:{port}")

    def disconnect(self):
        self.running = False
        self.connected = False
        if self.sock:
            try: self.sock.close()
            except: pass
        self._log("Disconnected")

    def _log(self, msg):
        if self.on_log:
            self.on_log(msg)

    def get_imu(self):
        """returns (vals_list, timing_dict) or error_string"""
        if not self.connected:
            return "not connected"
        try:
            t0 = time.time()
            self.sock.sendall(b"GET IMU\r\n")

            # read until we have a complete header line
            while b"\n" not in self._buf:
                chunk = self.sock.recv(4096)
                if not chunk:
                    return "connection closed"
                self._buf += chunk
            t1 = time.time()

            idx = self._buf.index(b"\n")
            header_raw = self._buf[:idx]
            self._buf = self._buf[idx+1:]  # keep rest for next call
            header_str = header_raw.decode("utf-8", errors="replace").strip()
            parts = header_str.split()

            if len(parts) >= 5 and parts[0] == "OK" and parts[1] == "BIN":
                nbytes = int(parts[4])
                while len(self._buf) < nbytes:
                    chunk = self.sock.recv(4096)
                    if not chunk:
                        return "connection closed (payload)"
                    self._buf += chunk
                raw = self._buf[:nbytes]
                self._buf = self._buf[nbytes:]  # remove consumed payload
                vals = list(struct.unpack("<10f", raw))
                t2 = time.time()
                timing = dict(hdr=round((t1-t0)*1000,1), payload=round((t2-t1)*1000,1), total=round((t2-t0)*1000,1))
                return (vals, timing)
            else:
                t2 = time.time()
                timing = dict(hdr=round((t1-t0)*1000,1), payload=0, total=round((t2-t0)*1000,1))
                self._log(f"  <- text: {header_str}")
                return (None, timing)

        except socket.timeout:
            return "timeout"
        except Exception as e:
            return f"error: {e}"


class IMUViewer:
    def __init__(self):
        self.client = IMUClient()
        self.client.on_log = self._log
        self.bufs = [deque(maxlen=100) for _ in range(10)]
        self.t_data = deque(maxlen=100)
        self.t = 0
        self.running = False
        self._lock = threading.Lock()
        self._ok_count = 0
        self._err_count = 0

        self.root = tk.Tk()
        self.root.title("GD32 IMU Viewer (Python)")
        self.root.geometry("1280x800")

        # top
        top = ttk.Frame(self.root, padding=4)
        top.pack(fill=tk.X)

        self.btn = ttk.Button(top, text="Connect", width=10, command=self.toggle)
        self.btn.pack(side=tk.LEFT, padx=2)
        self.lbl = ttk.Label(top, text="\u25cf Disconnected", foreground="gray")
        self.lbl.pack(side=tk.LEFT, padx=6)

        ttk.Label(top, text="Window:").pack(side=tk.LEFT, padx=(10,0))
        self.win_var = tk.StringVar(value="80")
        ttk.Spinbox(top, from_=10, to=500, textvariable=self.win_var, width=4).pack(side=tk.LEFT, padx=2)

        ttk.Label(top, text="Show:").pack(side=tk.LEFT, padx=(10,0))
        self.group_var = tk.StringVar(value="all")
        ttk.Combobox(top, textvariable=self.group_var, values=["all","acc","gyro","mag","pressure"], width=8).pack(side=tk.LEFT, padx=2)
        self.group_var.trace("w", lambda *a: self._redraw())

        self.y_min_var = tk.StringVar(value="-4")
        self.y_max_var = tk.StringVar(value="4")
        ttk.Label(top, text="Y:").pack(side=tk.LEFT, padx=(10,0))
        ttk.Entry(top, textvariable=self.y_min_var, width=5).pack(side=tk.LEFT, padx=1)
        ttk.Label(top, text="~").pack(side=tk.LEFT)
        ttk.Entry(top, textvariable=self.y_max_var, width=5).pack(side=tk.LEFT, padx=1)

        self.btn_save = ttk.Button(top, text="Save .csv", command=self.save_csv)
        self.btn_save.pack(side=tk.RIGHT, padx=2)

        # paned: chart + log
        paned = ttk.PanedWindow(self.root, orient=tk.VERTICAL)
        paned.pack(fill=tk.BOTH, expand=True)

        self.fig = Figure(figsize=(12,4.5), dpi=100, tight_layout=True)
        self.ax = None
        self.canvas = FigureCanvasTkAgg(self.fig, master=paned)
        paned.add(self.canvas.get_tk_widget(), weight=2)
        self._setup_plot()

        log_frame = ttk.LabelFrame(paned, text="Log")
        paned.add(log_frame, weight=1)
        self.log_txt = scrolledtext.ScrolledText(log_frame, wrap=tk.WORD, font=("Consolas",9),
                                                  bg="#1e1e1e", fg="#d4d4d4", state=tk.DISABLED)
        self.log_txt.pack(fill=tk.BOTH, expand=True)
        self.log_txt.tag_config("info", foreground="#6a9955")
        self.log_txt.tag_config("err", foreground="#f44747")
        self.log_txt.tag_config("ok", foreground="#4ec9b0")
        self.log_txt.tag_config("data", foreground="#ce9178")
        self.log_txt.tag_config("cmd", foreground="#569cd6")

        self.sta = ttk.Label(self.root, text="Ready", relief=tk.SUNKEN, anchor=tk.W)
        self.sta.pack(fill=tk.X)

        self._log(">> Viewer started", "info")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._poll()

    def _log(self, msg, tag=""):
        self.log_txt.config(state=tk.NORMAL)
        self.log_txt.insert(tk.END, msg + "\n", tag)
        self.log_txt.see(tk.END)
        self.log_txt.config(state=tk.DISABLED)

    def _setup_plot(self):
        self.fig.clear()
        self.ax = self.fig.add_subplot(111)
        self.ax.set_title("IMU 10-axis", fontsize=11)
        self.ax.set_xlabel("Sample")
        self.ax.set_ylabel("Value")
        self.ax.grid(True, alpha=0.3)
        self.ax.axhline(y=0, color='gray', lw=0.5)
        self.lines = []
        colors = ["#e6194b","#3cb44b","#ffe119","#4363d8","#f58231",
                  "#911eb4","#42d4f4","#f032e6","#bfef45","#808080"]
        g = {"all":range(10),"acc":range(3),"gyro":range(3,6),"mag":range(6,9),"pressure":[9]}
        sel = g.get(self.group_var.get(), range(10))
        for i in sel:
            ln, = self.ax.plot([], [], label=AXIS_LABELS[i], color=colors[i], lw=1.2)
            self.lines.append(ln)
        if len(self.lines) <= 6:
            self.ax.legend(fontsize=8)
        self.canvas.draw()

    def _redraw(self):
        self._setup_plot()

    def toggle(self):
        if self.client.connected:
            self.client.disconnect()
            self.running = False
            self.btn.config(text="Connect")
            self.lbl.config(text="\u25cf Disconnected", foreground="gray")
        else:
            try:
                self.client.connect(HOST, PORT)
                self.running = True
                self._ok_count = 0
                self._err_count = 0
                self.btn.config(text="Disconnect")
                self.lbl.config(text=f"\u25cf {HOST}:{PORT}", foreground="#4ec9b0")
                threading.Thread(target=self._acq_loop, daemon=True).start()
            except Exception as e:
                self._log(f"Connect failed: {e}", "err")

    def _acq_loop(self):
        """request → wait → parse → display → repeat (no fixed frequency)"""
        while self.running and self.client.connected:
            t0 = time.time()
            result = self.client.get_imu()
            if isinstance(result, tuple):
                vals, timing = result
                if vals is not None:
                    with self._lock:
                        for i, v in enumerate(vals):
                            self.bufs[i].append(v)
                        self.t_data.append(self.t)
                        self.t += 1
                    self._ok_count += 1
                    if self._ok_count <= 3 or self._ok_count % 20 == 0:
                        self._log(f"[{self._ok_count}] OK  {timing}  "
                                  f"[{', '.join(f'{v:.1f}' for v in vals[:3])}...]", "ok")
                else:
                    # text response (shouldn't happen at steady state)
                    pass
            else:
                self._err_count += 1
                if self._err_count <= 3 or self._err_count % 10 == 0:
                    self._log(f"[err #{self._err_count}] {result}", "err")

            total = round((time.time() - t0) * 1000, 1)
            if total > 1000:
                self._log(f"[warn] cycle took {total}ms", "err")

    def _poll(self):
        if self.client.connected:
            w = int(self.win_var.get()) if self.win_var.get().isdigit() else 80
            for dq in self.bufs:
                if dq.maxlen != w: dq.maxlen = w
            if self.t_data.maxlen != w:
                self.t_data.maxlen = w

        with self._lock:
            if self.running and len(self.t_data) > 1:
                xs = list(self.t_data)
                n = len(xs)
                g = {"all":range(10),"acc":range(3),"gyro":range(3,6),"mag":range(6,9),"pressure":[9]}
                sel = g.get(self.group_var.get(), range(10))
                idx = 0
                for i in sel:
                    if len(self.bufs[i]) == n:
                        self.lines[idx].set_data(xs, list(self.bufs[i]))
                    idx += 1
                if self.ax:
                    self.ax.relim()
                    self.ax.autoscale_view(scalex=False)
                    try:
                        self.ax.set_ylim(float(self.y_min_var.get()), float(self.y_max_var.get()))
                    except: pass
                    self.ax.set_xlim(max(0, xs[-1]-w+1), max(w, xs[-1]+1))
                self.canvas.draw_idle()

        if self.client.connected:
            self.sta.config(text=f"Samples: {self._ok_count} OK, {self._err_count} err | cycle={round((time.time()-self._t_start)*1000) if hasattr(self,'_t_start') else '?'}ms")
        self.root.after(50, self._poll)

    def save_csv(self):
        from tkinter import filedialog
        fp = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV","*.csv")])
        if not fp: return
        with open(fp, "w") as f:
            f.write("sample," + ",".join(AXIS_LABELS) + "\n")
            with self._lock:
                n = len(self.t_data)
                for i in range(n):
                    vals = [str(self.bufs[j][i]) for j in range(10) if len(self.bufs[j]) > i]
                    f.write(f"{i},{','.join(vals)}\n")
        self._log(f"Saved {fp}", "info")

    def on_close(self):
        self.client.disconnect()
        self.running = False
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    IMUViewer().run()
