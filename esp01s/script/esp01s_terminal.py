import os, sys
os.environ["PYTHONIOENCODING"] = "utf-8"

import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox
import threading, time, serial, serial.tools.list_ports


class ESP01S_Serial:
    def __init__(self):
        self.ser = None
        self.port = ""
        self.baud = 115200
        self.running = False
        self.on_data = None

    def open(self, port, baud=115200):
        self.port = port
        self.baud = baud
        self.ser = serial.Serial(port=port, baudrate=baud, timeout=0.1, write_timeout=3)
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        self.running = True
        return f"已打开 {port} @ {baud}"

    def close(self):
        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
            return "串口已关闭"
        return "串口未打开"

    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def send(self, data):
        if self.ser and self.ser.is_open:
            line = data if data.endswith("\r\n") else data + "\r\n"
            self.ser.write(line.encode())

    def send_raw(self, data):
        if self.ser and self.ser.is_open:
            self.ser.write(data.encode() if isinstance(data, str) else data)

    def read_loop(self):
        while self.running:
            try:
                if self.ser and self.ser.is_open and self.ser.in_waiting:
                    data = self.ser.read(self.ser.in_waiting)
                    if data and self.on_data:
                        self.on_data(data)
            except:
                pass
            time.sleep(0.02)


# ── Scrollable Frame ──
class ScrollableFrame(ttk.Frame):
    def __init__(self, parent, *a, **kw):
        super().__init__(parent, *a, **kw)
        self.canvas = tk.Canvas(self, borderwidth=0, highlightthickness=0)
        self.scrollbar = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.scroll_frame = ttk.Frame(self.canvas)
        self.scroll_frame.bind("<Configure>", lambda e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.create_window((0, 0), window=self.scroll_frame, anchor="nw")
        self.canvas.configure(yscrollcommand=self.scrollbar.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.scrollbar.pack(side="right", fill="y")

        def _on_mousewheel(event):
            self.canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")
        self.canvas.bind("<MouseWheel>", _on_mousewheel)


class ESP01SGUI:
    def __init__(self):
        self.esp = ESP01S_Serial()
        self.reader_thread = None

        self.root = tk.Tk()
        self.root.title("ESP01S 控制终端 - 透传模式")
        self.root.geometry("820x720")

        style = ttk.Style()
        style.theme_use("vista")

        main = ttk.Frame(self.root, padding=8)
        main.pack(fill=tk.BOTH, expand=True)

        # === 串口配置 ===
        f1 = ttk.LabelFrame(main, text="串口配置", padding=6)
        f1.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(f1, text="端口:").grid(row=0, column=0, sticky=tk.W)
        self.port_var = tk.StringVar(value="COM3")
        self.port_cb = ttk.Combobox(f1, textvariable=self.port_var, width=24)
        self.port_cb.grid(row=0, column=1, padx=3)
        ttk.Button(f1, text="扫描", width=7, command=self.scan_ports).grid(row=0, column=2, padx=2)

        ttk.Label(f1, text="波特率:", pad=(12, 0)).grid(row=0, column=3, sticky=tk.W)
        self.baud_var = tk.StringVar(value="115200")
        ttk.Combobox(f1, textvariable=self.baud_var, width=10,
                     values=["9600", "19200", "38400", "57600", "74880", "115200", "921600"],
                     state="readonly").grid(row=0, column=4, padx=3)

        self.btn_con = ttk.Button(f1, text="连接", width=8, command=self.toggle_connect)
        self.btn_con.grid(row=0, column=5, padx=(10, 0))

        self.sta_lab = ttk.Label(f1, text="● 未连接", foreground="gray")
        self.sta_lab.grid(row=0, column=6, padx=(8, 0))

        # === WiFi 配置 ===
        f2 = ttk.LabelFrame(main, text="WiFi 配置", padding=6)
        f2.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(f2, text="SSID:").pack(side=tk.LEFT)
        self.ssid_var = tk.StringVar(value="JJYBQA")
        ttk.Entry(f2, textvariable=self.ssid_var, width=22).pack(side=tk.LEFT, padx=3)
        ttk.Label(f2, text="密码:").pack(side=tk.LEFT, padx=(6, 0))
        self.pwd_var = tk.StringVar(value="147258369")
        ttk.Entry(f2, textvariable=self.pwd_var, width=22, show="*").pack(side=tk.LEFT, padx=3)
        ttk.Button(f2, text="连接 WiFi", command=self.cmd_connect_wifi).pack(side=tk.LEFT, padx=3)
        ttk.Button(f2, text="WiFi 状态", command=self.cmd_wifi_status).pack(side=tk.LEFT, padx=2)
        ttk.Button(f2, text="IP 地址", command=self.cmd_ip).pack(side=tk.LEFT, padx=2)

        # === TCP 服务端 ===
        f3 = ttk.LabelFrame(main, text="TCP 透传 - ESP01S 作为 Server", padding=6)
        f3.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(f3, text="端口:").pack(side=tk.LEFT)
        self.srv_port_var = tk.StringVar(value="8080")
        ttk.Entry(f3, textvariable=self.srv_port_var, width=8).pack(side=tk.LEFT, padx=3)
        ttk.Button(f3, text="启动 TCP Server", command=self.cmd_start_server).pack(side=tk.LEFT, padx=3)
        ttk.Button(f3, text="关闭 Server", command=self.cmd_stop_server).pack(side=tk.LEFT, padx=2)
        ttk.Button(f3, text="重启模块", command=self.cmd_restart).pack(side=tk.LEFT, padx=(12, 2))

        self.tcp_status = ttk.Label(f3, text="Server: 未启动", foreground="gray")
        self.tcp_status.pack(side=tk.LEFT, padx=(10, 0))

        # === 数据发送区 ===
        f4 = ttk.LabelFrame(main, text="数据发送", padding=6)
        f4.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(f4, text="AT 命令:").pack(side=tk.LEFT)
        self.at_var = tk.StringVar()
        ttk.Entry(f4, textvariable=self.at_var, width=30).pack(side=tk.LEFT, padx=3, fill=tk.X, expand=True)
        ttk.Button(f4, text="发送 AT", command=self.cmd_send_at).pack(side=tk.LEFT, padx=2)

        f4b = ttk.Frame(f4)
        f4b.pack(fill=tk.X, pady=(3, 0))
        ttk.Label(f4b, text="透传数据:").pack(side=tk.LEFT)
        self.data_var = tk.StringVar()
        ttk.Entry(f4b, textvariable=self.data_var, width=30).pack(side=tk.LEFT, padx=3, fill=tk.X, expand=True)
        ttk.Button(f4b, text="发送数据", command=self.cmd_send_data).pack(side=tk.LEFT, padx=2)
        self.btn_trans = ttk.Button(f4b, text="进入透传模式", command=self.cmd_transparent)
        self.btn_trans.pack(side=tk.LEFT, padx=2)
        self.btn_quit_trans = ttk.Button(f4b, text="退出透传(+++)", command=self.cmd_quit_transparent)
        self.btn_quit_trans.pack(side=tk.LEFT, padx=2)

        # === AT 命令集 (可滚动列表) ===
        f_cmd = ttk.LabelFrame(main, text="AT 命令集", padding=4)
        f_cmd.pack(fill=tk.BOTH, expand=True, pady=(0, 4))

        self.cmd_scroll = ScrollableFrame(f_cmd)
        self.cmd_scroll.pack(fill=tk.BOTH, expand=True)
        self._build_commands(self.cmd_scroll.scroll_frame)

        # === 日志 ===
        f5 = ttk.LabelFrame(main, text="交互日志", padding=4)
        f5.pack(fill=tk.X, pady=(0, 0))

        self.log = scrolledtext.ScrolledText(f5, wrap=tk.WORD, font=("Consolas", 10),
                                              bg="#1e1e1e", fg="#d4d4d4", insertbackground="white", height=10)
        self.log.pack(fill=tk.BOTH, expand=True)
        self.log.tag_config("send", foreground="#569cd6")
        self.log.tag_config("recv", foreground="#ce9178")
        self.log.tag_config("info", foreground="#6a9955")
        self.log.tag_config("err", foreground="#f44747")

        self.log_msg(">> ESP01S 控制终端已启动", "info")
        self.scan_ports()

        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.esp.on_data = self.on_serial_data

    # ── Command List Builders ───────────────────────────────────
    def _btn(self, text, cmd, width=8):
        return lambda p: ttk.Button(p, text=text, width=width, command=cmd).pack(side=tk.LEFT, padx=2)

    def _entry(self, width=14, default=""):
        var = tk.StringVar(value=default)
        return var, lambda p: ttk.Entry(p, textvariable=var, width=width).pack(side=tk.LEFT, padx=2)

    def _cmd_section(self, parent, text):
        ttk.Separator(parent, orient="horizontal").pack(fill=tk.X, pady=(6, 2))
        ttk.Label(parent, text=text, font=("Microsoft YaHei", 10, "bold")).pack(anchor=tk.W, pady=(0, 3))

    def _cmd_row(self, parent, label, *builders):
        row = ttk.Frame(parent)
        row.pack(fill=tk.X, pady=2)
        ttk.Label(row, text=label, width=36, anchor=tk.W, font=("Consolas", 9)).pack(side=tk.LEFT)
        for b in builders:
            b(row)

    def _build_commands(self, parent):
        _btn = self._btn
        _e = self._entry

        # ── 基础命令 ──
        self._cmd_section(parent, "基础命令")

        self._cmd_row(parent, "AT (测试启动)", _btn("发送", lambda: self._send_at_cmd("AT")))
        self._cmd_row(parent, "AT+RST (重启模块)", _btn("发送", lambda: self._send_at_cmd("AT+RST")))
        self._cmd_row(parent, "AT+GMR (版本信息)", _btn("发送", lambda: self._send_at_cmd("AT+GMR")))
        self._cmd_row(parent, "AT+CMD? (列出命令)", _btn("发送", lambda: self._send_at_cmd("AT+CMD?")))
        v_gslp, eb_gslp = _e(10, "5000")
        self._cmd_row(parent, "AT+GSLP (深度睡眠)", eb_gslp,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+GSLP={v_gslp.get()}")))
        self._cmd_row(parent, "ATE (回显开关)", _btn("开启(ATE1)", lambda: self._send_at_cmd("ATE1")),
                      _btn("关闭(ATE0)", lambda: self._send_at_cmd("ATE0")))
        self._cmd_row(parent, "AT+RESTORE (恢复出厂)", _btn("⚠ 发送", lambda: self._send_at_cmd("AT+RESTORE")))
        v_cur, eb_cur = _e(22, "115200,8,1,0,0")
        self._cmd_row(parent, "AT+UART_CUR (串口参数)", eb_cur,
                      _btn("查询", lambda: self._send_at_cmd("AT+UART_CUR?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+UART_CUR={v_cur.get()}")))
        v_def, eb_def = _e(22, "115200,8,1,0,0")
        self._cmd_row(parent, "AT+UART_DEF (默认参数)", eb_def,
                      _btn("查询", lambda: self._send_at_cmd("AT+UART_DEF?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+UART_DEF={v_def.get()}")))
        v_slp, eb_slp = _e(8, "0")
        self._cmd_row(parent, "AT+SLEEP (睡眠模式)", eb_slp,
                      _btn("查询", lambda: self._send_at_cmd("AT+SLEEP?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+SLEEP={v_slp.get()}")))
        self._cmd_row(parent, "AT+SYSRAM? (内存信息)", _btn("查询", lambda: self._send_at_cmd("AT+SYSRAM?")))
        v_sysmsg, eb_sysmsg = _e(8, "2")
        self._cmd_row(parent, "AT+SYSMSG (系统消息)", eb_sysmsg,
                      _btn("查询", lambda: self._send_at_cmd("AT+SYSMSG?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+SYSMSG={v_sysmsg.get()}")))
        v_usram, eb_usram = _e(24, "")
        self._cmd_row(parent, "AT+USERRAM (用户RAM)", eb_usram,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+USERRAM={v_usram.get()}")))
        v_sflash, eb_sflash = _e(24, "")
        self._cmd_row(parent, "AT+SYSFLASH (系统Flash)", eb_sflash,
                      _btn("查询", lambda: self._send_at_cmd("AT+SYSFLASH?")),
                      _btn("发送", lambda: self._send_at_cmd(f"AT+SYSFLASH={v_sflash.get()}")))
        v_rfp, eb_rfp = _e(6, "78")
        self._cmd_row(parent, "AT+RFPOWER (射频功率)", eb_rfp,
                      _btn("查询", lambda: self._send_at_cmd("AT+RFPOWER?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+RFPOWER={v_rfp.get()}")))
        self._cmd_row(parent, "AT+SYSROLLBACK (系统回滚)", _btn("发送", lambda: self._send_at_cmd("AT+SYSROLLBACK")))
        v_ts, eb_ts = _e(14, "")
        self._cmd_row(parent, "AT+SYSTIMESTAMP (时间戳)", eb_ts,
                      _btn("查询", lambda: self._send_at_cmd("AT+SYSTIMESTAMP?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+SYSTIMESTAMP={v_ts.get()}")))
        v_syslog, eb_syslog = _e(14, "")
        self._cmd_row(parent, "AT+SYSLOG (系统日志)", eb_syslog,
                      _btn("查询", lambda: self._send_at_cmd("AT+SYSLOG?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+SYSLOG={v_syslog.get()}")))
        v_swk, eb_swk = _e(24, "")
        self._cmd_row(parent, "AT+SLEEPWKCFG (唤醒配置)", eb_swk,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+SLEEPWKCFG={v_swk.get()}")))
        v_sstore, eb_sstore = _e(8, "0")
        self._cmd_row(parent, "AT+SYSSTORE (系统存储)", eb_sstore,
                      _btn("查询", lambda: self._send_at_cmd("AT+SYSSTORE?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+SYSSTORE={v_sstore.get()}")))
        v_sreg, eb_sreg = _e(30, "")
        self._cmd_row(parent, "AT+SYSREG (系统寄存器)", eb_sreg,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+SYSREG={v_sreg.get()}")))

        # ── WiFi 命令 ──
        self._cmd_section(parent, "WiFi 命令")

        self._cmd_row(parent, "AT+CWMODE? (模式查询)", _btn("查询", lambda: self._send_at_cmd("AT+CWMODE?")))
        self._cmd_row(parent, "AT+CWMODE (设置模式)",
                      _btn("Null(0)", lambda: self._send_at_cmd("AT+CWMODE=0")),
                      _btn("Station(1)", lambda: self._send_at_cmd("AT+CWMODE=1")),
                      _btn("SoftAP(2)", lambda: self._send_at_cmd("AT+CWMODE=2")),
                      _btn("混合(3)", lambda: self._send_at_cmd("AT+CWMODE=3")))
        self._cmd_row(parent, "AT+CWJAP? (已连AP)", _btn("查询", lambda: self._send_at_cmd("AT+CWJAP?")))
        v_recon, eb_recon = _e(14, "")
        self._cmd_row(parent, "AT+CWRECONNCFG (重连配置)", eb_recon,
                      _btn("查询", lambda: self._send_at_cmd("AT+CWRECONNCFG?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWRECONNCFG={v_recon.get()}")))
        v_lapopt, eb_lapopt = _e(22, "0,1,2,3,4,5,6,7,8,9,10,11")
        self._cmd_row(parent, "AT+CWLAPOPT (扫描选项)", eb_lapopt,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWLAPOPT={v_lapopt.get()}")))
        self._cmd_row(parent, "AT+CWLAP (扫描WiFi)", _btn("扫描", lambda: self._send_at_cmd("AT+CWLAP")))
        self._cmd_row(parent, "AT+CWQAP (断开AP)", _btn("断开", lambda: self._send_at_cmd("AT+CWQAP")))
        v_sap, eb_sap = _e(24, '"ESP_AP","12345678",5,3')
        self._cmd_row(parent, "AT+CWSAP (SoftAP参数)", eb_sap,
                      _btn("查询", lambda: self._send_at_cmd("AT+CWSAP?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWSAP={v_sap.get()}")))
        self._cmd_row(parent, "AT+CWLIF (已连Station)", _btn("查询", lambda: self._send_at_cmd("AT+CWLIF")))
        v_qif, eb_qif = _e(20, "")
        self._cmd_row(parent, "AT+CWQIF (断开Station)", eb_qif,
                      _btn("全部断开", lambda: self._send_at_cmd("AT+CWQIF")),
                      _btn("指定断开", lambda: self._send_at_cmd(f"AT+CWQIF={v_qif.get()}")))
        v_dhcp, eb_dhcp = _e(12, "")
        self._cmd_row(parent, "AT+CWDHCP (DHCP状态)", eb_dhcp,
                      _btn("查询", lambda: self._send_at_cmd("AT+CWDHCP?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWDHCP={v_dhcp.get()}")))
        v_dhcps, eb_dhcps = _e(24, "")
        self._cmd_row(parent, "AT+CWDHCPS (DHCP服务器)", eb_dhcps,
                      _btn("查询", lambda: self._send_at_cmd("AT+CWDHCPS?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWDHCPS={v_dhcps.get()}")))
        self._cmd_row(parent, "AT+CWAUTOCONN (自动连接)",
                      _btn("开启", lambda: self._send_at_cmd("AT+CWAUTOCONN=1")),
                      _btn("关闭", lambda: self._send_at_cmd("AT+CWAUTOCONN=0")))
        v_approto, eb_approto = _e(6, "1")
        self._cmd_row(parent, "AT+CWAPPROTO (SoftAP协议)", eb_approto,
                      _btn("查询", lambda: self._send_at_cmd("AT+CWAPPROTO?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWAPPROTO={v_approto.get()}")))
        v_staproto, eb_staproto = _e(6, "1")
        self._cmd_row(parent, "AT+CWSTAPROTO (Station协议)", eb_staproto,
                      _btn("查询", lambda: self._send_at_cmd("AT+CWSTAPROTO?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWSTAPROTO={v_staproto.get()}")))
        v_stamac, eb_stamac = _e(20, "")
        self._cmd_row(parent, "AT+CIPSTAMAC (Station MAC)", eb_stamac,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPSTAMAC?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSTAMAC={v_stamac.get()}")))
        v_apmac, eb_apmac = _e(20, "")
        self._cmd_row(parent, "AT+CIPAPMAC (SoftAP MAC)", eb_apmac,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPAPMAC?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPAPMAC={v_apmac.get()}")))
        v_staip, eb_staip = _e(24, "")
        self._cmd_row(parent, "AT+CIPSTA (Station IP)", eb_staip,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPSTA?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSTA={v_staip.get()}")))
        v_apip, eb_apip = _e(24, "")
        self._cmd_row(parent, "AT+CIPAP (SoftAP IP)", eb_apip,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPAP?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPAP={v_apip.get()}")))
        self._cmd_row(parent, "AT+CWSTARTSMART (智能配网)",
                      _btn("开始", lambda: self._send_at_cmd("AT+CWSTARTSMART=3")),
                      _btn("停止", lambda: self._send_at_cmd("AT+CWSTOPSMART")))
        v_wps, eb_wps = _e(14, "7,1")
        self._cmd_row(parent, "AT+WPS (WPS配网)", eb_wps,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+WPS={v_wps.get()}")))
        v_mdns, eb_mdns = _e(24, "")
        self._cmd_row(parent, "AT+MDNS (MDNS)", eb_mdns,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+MDNS={v_mdns.get()}")))
        v_hostname, eb_hostname = _e(16, "ESP_XXXX")
        self._cmd_row(parent, "AT+CWHOSTNAME (主机名)", eb_hostname,
                      _btn("查询", lambda: self._send_at_cmd("AT+CWHOSTNAME?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWHOSTNAME={v_hostname.get()}")))
        v_cc, eb_cc = _e(12, "")
        self._cmd_row(parent, "AT+CWCOUNTRY (国家码)", eb_cc,
                      _btn("查询", lambda: self._send_at_cmd("AT+CWCOUNTRY?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CWCOUNTRY={v_cc.get()}")))

        # ── TCP/IP 命令 ──
        self._cmd_section(parent, "TCP/IP 命令")

        self._cmd_row(parent, "AT+CIPV6 (IPv6)",
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPV6?")),
                      _btn("开启", lambda: self._send_at_cmd("AT+CIPV6=1")),
                      _btn("关闭", lambda: self._send_at_cmd("AT+CIPV6=0")))
        self._cmd_row(parent, "AT+CIPSTATUS (连接状态)", _btn("查询", lambda: self._send_at_cmd("AT+CIPSTATUS")))
        v_dom, eb_dom = _e(18, "iot.espressif.cn")
        self._cmd_row(parent, "AT+CIPDOMAIN (域名解析)", eb_dom,
                      _btn("解析", lambda: self._send_at_cmd(f'AT+CIPDOMAIN="{v_dom.get()}"')))
        v_cs, eb_cs = _e(30, '"TCP","192.168.1.100",8080')
        self._cmd_row(parent, "AT+CIPSTART (建立连接)", eb_cs,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+CIPSTART={v_cs.get()}")))
        v_send, eb_send = _e(30, "")
        self._cmd_row(parent, "AT+CIPSEND (发送数据)", eb_send,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+CIPSEND={v_send.get()}")))
        v_sendex, eb_sendex = _e(30, "")
        self._cmd_row(parent, "AT+CIPSENDEX (扩展发送)", eb_sendex,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+CIPSENDEX={v_sendex.get()}")))
        v_close, eb_close = _e(8, "")
        self._cmd_row(parent, "AT+CIPCLOSE (关闭连接)", eb_close,
                      _btn("全部关闭", lambda: self._send_at_cmd("AT+CIPCLOSE")),
                      _btn("指定关闭", lambda: self._send_at_cmd(f"AT+CIPCLOSE={v_close.get()}")))
        self._cmd_row(parent, "AT+CIFSR (本地IP/MAC)", _btn("查询", lambda: self._send_at_cmd("AT+CIFSR")))
        self._cmd_row(parent, "AT+CIPMUX (多连接)",
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPMUX?")),
                      _btn("单连接(0)", lambda: self._send_at_cmd("AT+CIPMUX=0")),
                      _btn("多连接(1)", lambda: self._send_at_cmd("AT+CIPMUX=1")))
        v_serv, eb_serv = _e(12, "1,8080")
        self._cmd_row(parent, "AT+CIPSERVER (TCP服务器)", eb_serv,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPSERVER?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSERVER={v_serv.get()}")))
        v_sc, eb_sc = _e(8, "4")
        self._cmd_row(parent, "AT+CIPSERVERMAXCONN (最大连接)", eb_sc,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPSERVERMAXCONN?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSERVERMAXCONN={v_sc.get()}")))
        self._cmd_row(parent, "AT+CIPMODE (传输模式)",
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPMODE?")),
                      _btn("普通(0)", lambda: self._send_at_cmd("AT+CIPMODE=0")),
                      _btn("透传(1)", lambda: self._send_at_cmd("AT+CIPMODE=1")))
        v_stl, eb_stl = _e(30, "")
        self._cmd_row(parent, "AT+SAVETRANSLINK (保存透传)", eb_stl,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+SAVETRANSLINK={v_stl.get()}")))
        v_sto, eb_sto = _e(6, "5000")
        self._cmd_row(parent, "AT+CIPSTO (超时时间)", eb_sto,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPSTO?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSTO={v_sto.get()}")))
        v_sntp, eb_sntp = _e(30, '0,8,"ntp.aliyun.com"')
        self._cmd_row(parent, "AT+CIPSNTPCFG (SNTP配置)", eb_sntp,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPSNTPCFG?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSNTPCFG={v_sntp.get()}")))
        self._cmd_row(parent, "AT+CIPSNTPTIME? (SNTP时间)", _btn("查询", lambda: self._send_at_cmd("AT+CIPSNTPTIME?")))
        self._cmd_row(parent, "AT+CIUPDATE (OTA升级)", _btn("开始", lambda: self._send_at_cmd("AT+CIUPDATE")))
        self._cmd_row(parent, "AT+CIPDINFO (+IPD详情)",
                      _btn("开启", lambda: self._send_at_cmd("AT+CIPDINFO=1")),
                      _btn("关闭", lambda: self._send_at_cmd("AT+CIPDINFO=0")))
        v_ssl, eb_ssl = _e(30, "")
        self._cmd_row(parent, "AT+CIPSSLCCONF (SSL配置)", eb_ssl,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPSSLCCONF?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSSLCCONF={v_ssl.get()}")))
        v_sslcn, eb_sslcn = _e(30, "")
        self._cmd_row(parent, "AT+CIPSSLCCN (SSL CN)", eb_sslcn,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSSLCCN={v_sslcn.get()}")))
        v_sslcsni, eb_sslcsni = _e(30, "")
        self._cmd_row(parent, "AT+CIPSSLCSNI (SSL SNI)", eb_sslcsni,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSSLCSNI={v_sslcsni.get()}")))
        v_sslc, eb_sslc = _e(30, "")
        self._cmd_row(parent, "AT+CIPSSLCALPN (SSL ALPN)", eb_sslc,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSSLCALPN={v_sslc.get()}")))
        v_sslpsk, eb_sslpsk = _e(30, "")
        self._cmd_row(parent, "AT+CIPSSLCPSK (SSL PSK)", eb_sslpsk,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPSSLCPSK={v_sslpsk.get()}")))
        v_rintv, eb_rintv = _e(6, "2000")
        self._cmd_row(parent, "AT+CIPRECONNINTV (重连间隔)", eb_rintv,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPRECONNINTV?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPRECONNINTV={v_rintv.get()}")))
        self._cmd_row(parent, "AT+CIPRECVMODE (接收模式)",
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPRECVMODE?")),
                      _btn("正常(0)", lambda: self._send_at_cmd("AT+CIPRECVMODE=0")),
                      _btn("被动(1)", lambda: self._send_at_cmd("AT+CIPRECVMODE=1")))
        v_recv, eb_recv = _e(14, "0,1024")
        self._cmd_row(parent, "AT+CIPRECVDATA (接收数据)", eb_recv,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPRECVDATA={v_recv.get()}")))
        self._cmd_row(parent, "AT+CIPRECVLEN? (接收长度)", _btn("查询", lambda: self._send_at_cmd("AT+CIPRECVLEN?")))
        v_ping, eb_ping = _e(16, "192.168.1.1")
        self._cmd_row(parent, "AT+PING (Ping测试)", eb_ping,
                      _btn("Ping", lambda: self._send_at_cmd(f'AT+PING="{v_ping.get()}"')))
        v_dns, eb_dns = _e(30, "")
        self._cmd_row(parent, "AT+CIPDNS (DNS设置)", eb_dns,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPDNS?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPDNS={v_dns.get()}")))
        v_tcpopt, eb_tcpopt = _e(14, "")
        self._cmd_row(parent, "AT+CIPTCPOPT (TCP选项)", eb_tcpopt,
                      _btn("查询", lambda: self._send_at_cmd("AT+CIPTCPOPT?")),
                      _btn("设置", lambda: self._send_at_cmd(f"AT+CIPTCPOPT={v_tcpopt.get()}")))

        # ── MQTT 命令 ──
        self._cmd_section(parent, "MQTT 命令")

        v_mqttcfg, eb_mqttcfg = _e(30, '0,"client_id",0,"username","password",0,0')
        self._cmd_row(parent, "AT+MQTTUSERCFG (用户配置)", eb_mqttcfg,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+MQTTUSERCFG={v_mqttcfg.get()}")))
        v_mqttcid, eb_mqttcid = _e(20, '"myclient"')
        self._cmd_row(parent, "AT+MQTTCLIENTID (客户端ID)", eb_mqttcid,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+MQTTCLIENTID={v_mqttcid.get()}")))
        v_mqttun, eb_mqttun = _e(20, '"user"')
        self._cmd_row(parent, "AT+MQTTUSERNAME (用户名)", eb_mqttun,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+MQTTUSERNAME={v_mqttun.get()}")))
        v_mqttpw, eb_mqttpw = _e(20, '"pass"')
        self._cmd_row(parent, "AT+MQTTPASSWORD (密码)", eb_mqttpw,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+MQTTPASSWORD={v_mqttpw.get()}")))
        v_mqttcc, eb_mqttcc = _e(30, '0,1,0,""')
        self._cmd_row(parent, "AT+MQTTCONNCFG (连接配置)", eb_mqttcc,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+MQTTCONNCFG={v_mqttcc.get()}")))
        v_mqttconn, eb_mqttconn = _e(30, '"broker.emqx.io",1883,0')
        self._cmd_row(parent, "AT+MQTTCONN (连接Broker)", eb_mqttconn,
                      _btn("查询", lambda: self._send_at_cmd("AT+MQTTCONN?")),
                      _btn("连接", lambda: self._send_at_cmd(f"AT+MQTTCONN={v_mqttconn.get()}")))
        v_mqttpub, eb_mqttpub = _e(30, '0,"topic","data",0,0')
        self._cmd_row(parent, "AT+MQTTPUB (发布消息)", eb_mqttpub,
                      _btn("发布", lambda: self._send_at_cmd(f"AT+MQTTPUB={v_mqttpub.get()}")))
        v_mqttpubr, eb_mqttpubr = _e(30, '0,"topic",10,0,0')
        self._cmd_row(parent, "AT+MQTTPUBRAW (原始发布)", eb_mqttpubr,
                      _btn("发布", lambda: self._send_at_cmd(f"AT+MQTTPUBRAW={v_mqttpubr.get()}")))
        v_mqttsub, eb_mqttsub = _e(24, '0,"topic",0')
        self._cmd_row(parent, "AT+MQTTSUB (订阅主题)", eb_mqttsub,
                      _btn("查询", lambda: self._send_at_cmd("AT+MQTTSUB?")),
                      _btn("订阅", lambda: self._send_at_cmd(f"AT+MQTTSUB={v_mqttsub.get()}")))
        v_mqttunsub, eb_mqttunsub = _e(20, '0,"topic"')
        self._cmd_row(parent, "AT+MQTTUNSUB (取消订阅)", eb_mqttunsub,
                      _btn("取消", lambda: self._send_at_cmd(f"AT+MQTTUNSUB={v_mqttunsub.get()}")))
        v_mqttclean, eb_mqttclean = _e(6, "0")
        self._cmd_row(parent, "AT+MQTTCLEAN (清理MQTT)", eb_mqttclean,
                      _btn("清理", lambda: self._send_at_cmd(f"AT+MQTTCLEAN={v_mqttclean.get()}")))

        # ── HTTP 命令 ──
        self._cmd_section(parent, "HTTP 命令")

        v_httpc, eb_httpc = _e(30, '"GET","http://example.com"')
        self._cmd_row(parent, "AT+HTTPCLIENT (HTTP请求)", eb_httpc,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+HTTPCLIENT={v_httpc.get()}")))
        v_httpgs, eb_httpgs = _e(30, '0,"http://example.com/file.bin"')
        self._cmd_row(parent, "AT+HTTPGETSIZE (获取大小)", eb_httpgs,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+HTTPGETSIZE={v_httpgs.get()}")))
        v_httpcp, eb_httpcp = _e(30, '0,"http://example.com/upload"')
        self._cmd_row(parent, "AT+HTTPCPOST (POST请求)", eb_httpcp,
                      _btn("发送", lambda: self._send_at_cmd(f"AT+HTTPCPOST={v_httpcp.get()}")))

        # ── Web Server 及其他 ──
        self._cmd_section(parent, "Web Server 及其他")

        v_ws, eb_ws = _e(24, "")
        self._cmd_row(parent, "AT+WEBSERVER (Web服务器)", eb_ws,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+WEBSERVER={v_ws.get()}")))
        v_ftplcp, eb_ftplcp = _e(24, "")
        self._cmd_row(parent, "AT+FACTPLCP (工厂配置)", eb_ftplcp,
                      _btn("设置", lambda: self._send_at_cmd(f"AT+FACTPLCP={v_ftplcp.get()}")))

        # ── 组合快捷 ──
        self._cmd_section(parent, "快捷组合")
        quick = [
            ("初始化 Station 并连接 WiFi",
             'AT+CWMODE=1\r\nAT+CWJAP="SSID","PASSWORD"'),
            ("初始化 SoftAP",
             'AT+CWMODE=2\r\nAT+CWSAP="ESP_AP","12345678",5,3'),
            ("启动 TCP Server 透传",
             'AT+CWMODE=1\r\nAT+CWJAP="SSID","PASS"\r\nAT+CIPMUX=1\r\nAT+CIPSERVER=1,8080'),
            ("恢复出厂 → 设 Station → 连 WiFi",
             'AT+RESTORE\r\nAT+CWMODE=1\r\nAT+CWJAP="SSID","PASS"'),
        ]
        for label, cmds in quick:
            f = ttk.Frame(parent)
            f.pack(fill=tk.X, pady=2)
            ttk.Label(f, text=label, width=36, anchor=tk.W).pack(side=tk.LEFT)
            ttk.Button(f, text="发送序列", command=lambda c=cmds: self._send_multi(c)).pack(side=tk.LEFT, padx=4)

    def _send_multi(self, cmds):
        if not self.esp.is_open():
            messagebox.showwarning("提示", "请先连接串口")
            return
        def _do():
            for c in cmds.split("\r\n"):
                c = c.strip()
                if c:
                    self.root.after(0, lambda cc=c: self.log_msg(f">>> {cc}", "send"))
                    self.esp.send(c)
                    time.sleep(0.4)
        threading.Thread(target=_do, daemon=True).start()

    def log_msg(self, msg, tag=""):
        self.log.insert(tk.END, msg + "\n", tag)
        self.log.see(tk.END)

    def on_serial_data(self, data):
        text = data.decode("utf-8", errors="replace")
        self.root.after(0, lambda: self.log_msg(text.rstrip(), "recv"))

    def scan_ports(self):
        ports = serial.tools.list_ports.comports()
        names = [p.device for p in ports]
        self.port_cb["values"] = names
        if names:
            if self.port_var.get() not in names:
                self.port_var.set(names[0])
            self.log_msg(f"扫描到: {', '.join(names)}", "info")

    def toggle_connect(self):
        if self.esp.is_open():
            self.esp.close()
            self.btn_con.config(text="连接")
            self.sta_lab.config(text="● 未连接", foreground="gray")
            self.log_msg("串口已关闭", "info")
        else:
            try:
                msg = self.esp.open(self.port_var.get().strip(), int(self.baud_var.get()))
                self.btn_con.config(text="断开")
                self.sta_lab.config(text=f"● {self.port_var.get()}", foreground="#4ec9b0")
                self.log_msg(msg, "info")
                self.reader_thread = threading.Thread(target=self.esp.read_loop, daemon=True)
                self.reader_thread.start()
                threading.Thread(target=self.auto_at, daemon=True).start()
            except Exception as e:
                messagebox.showerror("错误", str(e))

    def auto_at(self):
        time.sleep(0.5)
        self._send_at_cmd("AT")

    def _send_at_cmd(self, cmd):
        self.log_msg(f">>> {cmd}", "send")
        self.esp.send(cmd)

    def cmd_send_at(self):
        cmd = self.at_var.get().strip()
        if not cmd: return
        self.at_var.set("")
        self._send_at_cmd(cmd)

    def cmd_send_data(self):
        data = self.data_var.get()
        if not data: return
        self.data_var.set("")
        self.log_msg(f">>> [透传] {data}", "send")
        self.esp.send_raw(data + "\r\n")

    def cmd_connect_wifi(self):
        ssid = self.ssid_var.get().strip()
        pwd = self.pwd_var.get()
        if not ssid: return
        self._send_at_cmd(f'AT+CWJAP="{ssid}","{pwd}"')

    def cmd_wifi_status(self):
        self._send_at_cmd("AT+CWJAP?")

    def cmd_ip(self):
        self._send_at_cmd("AT+CIFSR")

    def cmd_start_server(self):
        port = self.srv_port_var.get().strip()
        self._send_at_cmd("AT+CIPMUX=1")
        time.sleep(0.3)
        self._send_at_cmd(f"AT+CIPSERVER=1,{port}")
        self.tcp_status.config(text=f"Server: {self.esp.port}:{port}", foreground="#4ec9b0")

    def cmd_stop_server(self):
        self._send_at_cmd("AT+CIPSERVER=0")
        self._send_at_cmd("AT+CIPMUX=0")
        self.tcp_status.config(text="Server: 已关闭", foreground="gray")

    def cmd_restart(self):
        self._send_at_cmd("AT+RST")
        self.tcp_status.config(text="Server: 重启中...", foreground="orange")

    def cmd_transparent(self):
        self._send_at_cmd("AT+CIPMODE=1")
        time.sleep(0.3)
        self._send_at_cmd("AT+CIPSEND")
        self.log_msg(">> 已进入透传模式，输入框输入的数据将直接发送到 TCP 客户端", "info")

    def cmd_quit_transparent(self):
        self.esp.send_raw("+++")
        time.sleep(0.5)
        self._send_at_cmd("AT")
        self.log_msg(">> 已退出透传模式", "info")

    def on_close(self):
        self.esp.close()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    ESP01SGUI().run()
