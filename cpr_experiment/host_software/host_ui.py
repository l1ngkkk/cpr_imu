# -*- coding: utf-8 -*-
"""
CPR 上位机（ESP 全计算版，参考旧 serial_logger 思路）
- 平台蓝牙：参考平台 bt_pd（ble_reader）；未连接则平台列全部置 0
- ESP 链路：ESP 串口 / ESP 蓝牙(NUS, IMU-CPR) 二选一
- 采集：主机端限时（到时自动 stop）；#RAW 落盘供训练；#SOLVED/#SESSION 画图
- 线程安全：所有链路回调只往 queue 塞，UI 主线程 _poll 处理
"""
import os, sys, io, json, time, queue, threading, datetime, struct, base64, bisect
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import asyncio
import serial
from serial.tools import list_ports

HERE = os.path.dirname(os.path.abspath(__file__))
BS_DIR = HERE if os.path.exists(os.path.join(HERE, "capture_analysis.py")) else r"C:\Users\Han_y\Desktop\本科毕业设计\imu_process_04"
sys.path.insert(0, BS_DIR)
import numpy as np
import capture_analysis as ca
import ble_reader
from voice_tts import Speaker

PREPARE_TEXT = "请准备，将手轻放在假人上"
START_TEXT = "开始按压"
END_TEXT = "时间到"
PREP_SECONDS = 5

import matplotlib
matplotlib.use("TkAgg")
matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "sans-serif"]
matplotlib.rcParams["axes.unicode_minus"] = False
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.gridspec import GridSpec

NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
ESP_NAME_PREFIX = "IMU-CPR"


class EspSerialLink:
    def __init__(self, port, on_line):
        self.ser = serial.Serial(port, 115200, timeout=0.1)
        self.on_line = on_line
        self.alive = True
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        buf = b""
        while self.alive:
            try:
                d = self.ser.read(512)
            except Exception:
                break
            if not d:
                continue
            buf += d
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                self.on_line(ln.decode("utf-8", "replace").strip())

    def send(self, s):
        try:
            self.ser.write((s + "\n").encode())
        except Exception:
            pass

    def close(self):
        self.alive = False
        try: self.ser.close()
        except Exception: pass


class EspBleLink:
    def __init__(self, address, on_line, on_status):
        self.address = address
        self.on_line = on_line
        self.on_status = on_status
        self.loop = asyncio.new_event_loop()
        self.client = None
        self.buf = ""
        threading.Thread(target=self._thread, daemon=True).start()

    def _thread(self):
        asyncio.set_event_loop(self.loop)
        self.loop.run_until_complete(self._connect())
        self.loop.run_forever()

    async def _connect(self):
        from bleak import BleakScanner, BleakClient
        dev = None
        if self.address:
            self.on_status("ESP BLE 查找 %s …" % self.address)
            try:
                dev = await BleakScanner.find_device_by_address(self.address, timeout=8.0)
            except Exception:
                dev = None
        if dev is None:
            self.on_status("ESP BLE 扫描 IMU-CPR…")
            for _ in range(8):
                devs = await BleakScanner.discover(timeout=3.0)
                for d in devs:
                    if (d.name or "").startswith(ESP_NAME_PREFIX):
                        dev = d; break
                if dev:
                    break
        if not dev:
            self.on_status("未找到 ESP(IMU-CPR)"); return
        self.client = BleakClient(dev)
        await self.client.connect()
        def cb(_, data):
            self.buf += data.decode("utf-8", "replace")
            while "\n" in self.buf:
                ln, self.buf = self.buf.split("\n", 1)
                self.on_line(ln.strip().rstrip("\r"))
        await self.client.start_notify(NUS_TX, cb)
        self.on_status("ESP BLE 已连接 %s %s" % (dev.name or "", dev.address))

    def send(self, s):
        if self.client and self.client.is_connected:
            asyncio.run_coroutine_threadsafe(
                self.client.write_gatt_char(NUS_RX, (s + "\n").encode(), response=False), self.loop)

    def close(self):
        if self.client:
            try: asyncio.run_coroutine_threadsafe(self.client.disconnect(), self.loop)
            except Exception: pass


class App:
    def __init__(self, root):
        self.root = root
        root.title("CPR 上位机（ESP 解算版）")
        root.geometry("1180x840")
        self.q = queue.Queue()          # 链路回调 -> UI 主线程
        self.esp = None
        self.ble_store = ble_reader.BleDataStore()
        self.ble_mgr = ble_reader.BleManager(self.ble_store, self.q)
        self.raw_vals = []
        self.solved = []
        self.mae = None              # 逐拍深度 MAE（ESP vs 平台，按时间匹配；未连平台为 None）
        self.esp_curve = []          # 板载解算重建的连续深度曲线 [(t_s, depth_mm)]
        self.esp_recoil = []         # 板载解算回弹顶点 [(t_s, residual_mm)]
        self._solve_lines = []       # 板载解算输出行（采集结束后追加到原始文件末尾）
        self._raw_done = True
        self._report_done = True
        self._report_guard = None
        self._raw_last_t = 0.0
        self._last_line_t = 0.0
        self._stop_sent = False
        self._end_guard = None
        # 采集窗口内的平台参考数据快照（避免 ble_store 环形覆盖丢早期数据；供写 raw 列用）
        self._cap_plat = False
        self._cap_pd_t = []; self._cap_pd_v = []
        self._cap_blow_t = []; self._cap_blow_v = []
        self._pd_take_t = 0.0; self._blow_take_t = 0.0
        self._cap_link = ""
        self.session = None
        self.raw_file = None
        self.raw_path = ""
        self.t0 = None
        self.deadline = None
        self.capturing = False
        self.pd_curve = []
        self.plat_connected = False
        self._dirty = True
        self._last_draw = 0
        self._esp_choices = {}
        self._prepping = False
        self._end_spoken = False
        self.t_end = None
        self.speaker = Speaker()
        threading.Thread(target=self.speaker.warmup, daemon=True).start()

        top = ttk.Frame(root); top.pack(fill="x", padx=8, pady=6)
        self.var_mode = tk.StringVar(value="serial")
        ttk.Label(top, text="ESP 链路:").pack(side="left")
        ttk.Radiobutton(top, text="ESP 串口", variable=self.var_mode, value="serial").pack(side="left", padx=4)
        ttk.Radiobutton(top, text="ESP 蓝牙", variable=self.var_mode, value="ble").pack(side="left", padx=4)
        self.cmb_port = ttk.Combobox(top, width=10, state="readonly", values=self._ports())
        self.cmb_port.pack(side="left", padx=4)
        if self.cmb_port["values"]: self.cmb_port.set(self.cmb_port["values"][0])
        ttk.Button(top, text="刷新", width=6, command=self._refresh_ports).pack(side="left")
        ttk.Button(top, text="连接 ESP", width=10, command=self.conn_esp).pack(side="left", padx=6)
        self.lbl_esp = ttk.Label(top, text="ESP 未连接", width=28)
        self.lbl_esp.pack(side="left", padx=6)

        row_ble = ttk.Frame(root); row_ble.pack(fill="x", padx=8, pady=(0, 4))
        ttk.Label(row_ble, text="ESP 蓝牙设备:").pack(side="left")
        ttk.Button(row_ble, text="扫描 ESP 蓝牙", width=12, command=self.scan_esp_ble).pack(side="left", padx=4)
        self.cmb_ble_dev = ttk.Combobox(row_ble, width=30, state="readonly")
        self.cmb_ble_dev.pack(side="left", padx=4)
        ttk.Label(row_ble, text="或手动地址:").pack(side="left", padx=(8, 2))
        self.var_esp_addr = tk.StringVar(value="")
        ttk.Entry(row_ble, textvariable=self.var_esp_addr, width=18).pack(side="left")
        ttk.Label(row_ble, text="(留空=用上方选中设备)").pack(side="left", padx=4)

        self.lbl_cur = tk.Label(root, text="当前解算深度: -- mm",
                                font=("Microsoft YaHei", 24, "bold"), fg="#888888")
        self.lbl_cur.pack(fill="x", padx=8, pady=(2, 2))

        top2 = ttk.Frame(root); top2.pack(fill="x", padx=8, pady=(0, 6))
        ttk.Label(top2, text="平台蓝牙(bt_pd):").pack(side="left")
        self.var_plat = tk.StringVar(value="24:D5:FA:B8:78:AF")
        ttk.Entry(top2, textvariable=self.var_plat, width=22).pack(side="left", padx=4)
        ttk.Button(top2, text="连接平台", width=10, command=self.conn_platform).pack(side="left", padx=4)
        self.lbl_plat = ttk.Label(top2, text="平台未连接", width=18)
        self.lbl_plat.pack(side="left", padx=6)
        ttk.Label(top2, text="体重kg:").pack(side="left", padx=(10, 2))
        self.var_wt = tk.StringVar(value="")     # 必填；写入 raw 文件头 wt_kg 与模型第 27 维特征
        ttk.Entry(top2, textvariable=self.var_wt, width=5).pack(side="left")
        ttk.Label(top2, text="时长s:").pack(side="left", padx=(8, 2))
        self.var_sec = tk.StringVar(value="40")
        ttk.Entry(top2, textvariable=self.var_sec, width=4).pack(side="left")
        ttk.Button(top2, text="开始采集", width=10, command=self.start_cap).pack(side="left", padx=8)
        ttk.Button(top2, text="停止", width=6, command=self.stop_cap).pack(side="left")
        ttk.Button(top2, text="保存图片", width=8, command=self.save_png).pack(side="left", padx=8)

        self.lbl_status = ttk.Label(root, text="就绪")
        self.lbl_status.pack(fill="x", padx=8)

        self.txt = tk.Text(root, height=5)
        self.txt.pack(fill="x", padx=8, pady=4)
        self.txt.configure(state="disabled")

        self.fig = Figure(figsize=(11.5, 5.8), dpi=100)
        self.canvas = FigureCanvasTkAgg(self.fig, master=root)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=8, pady=4)
        self._draw()

        self.root.after(100, self._poll)

    def _ports(self):
        return [p.device for p in list_ports.comports()]

    def _refresh_ports(self):
        v = self._ports(); self.cmb_port["values"] = v
        if v: self.cmb_port.set(v[0])

    def log(self, s):
        self.txt.configure(state="normal")
        self.txt.insert("end", s + "\n")
        if int(self.txt.index("end-1c").split(".")[0]) > 200:
            self.txt.delete("1.0", "50.0")
        self.txt.see("end")
        self.txt.configure(state="disabled")

    # ---------------- 链路 ----------------
    def conn_esp(self):
        try:
            if self.esp: self.esp.close()
        except Exception:
            pass
        mode = self.var_mode.get()
        if mode == "serial":
            port = self.cmb_port.get()
            if not port:
                messagebox.showwarning("提示", "选择串口"); return
            try:
                self.esp = EspSerialLink(port, lambda s: self.q.put(("line", s)))
                self.lbl_esp.config(text="ESP 串口已连接 %s" % port)
            except Exception as e:
                messagebox.showerror("串口失败", str(e))
        else:
            addr = self.var_esp_addr.get().strip()
            if not addr:
                label = self.cmb_ble_dev.get().strip()
                addr = self._esp_choices.get(label, "")
            self.lbl_esp.config(text="ESP BLE 连接中…")
            self.esp = EspBleLink(addr, lambda s: self.q.put(("line", s)),
                                  lambda s: self.q.put(("esp_status", s)))

    def scan_esp_ble(self):
        def work():
            async def scan():
                from bleak import BleakScanner
                self.q.put(("esp_status", "扫描 ESP 蓝牙中…"))
                found = []
                for _ in range(3):
                    devs = await BleakScanner.discover(timeout=4.0)
                    for d in devs:
                        if d.name and d.name.startswith(ESP_NAME_PREFIX):
                            found.append((d.name, d.address))
                    if found:
                        break
                # 去重
                seen = set(); uniq = []
                for n, a in found:
                    if a not in seen:
                        seen.add(a); uniq.append((n, a))
                self.q.put(("esp_devs", uniq))
            asyncio.run(scan())
        threading.Thread(target=work, daemon=True).start()

    def conn_platform(self):
        addr = self.var_plat.get().strip()
        if not addr:
            return
        try:
            self.ble_mgr.connect(addr)
            self.lbl_plat.config(text="平台连接中…")
        except Exception as e:
            messagebox.showerror("平台 BLE", str(e))

    def start_cap(self):
        if not self.esp:
            messagebox.showwarning("提示", "先连接 ESP"); return
        if self.capturing or self._prepping:
            return
        # 体重必填门槛（与旧上位机一致）：空则取消本次测量并语音提示
        wt_text = self.var_wt.get().strip()
        if not wt_text:
            self.lbl_status.config(text="未输入体重：本次测量已取消，请输入体重后再开始")
            threading.Thread(target=self.speaker.speak, args=("请输入体重",), daemon=True).start()
            return
        try:
            wt = float(wt_text)
        except ValueError:
            messagebox.showwarning("提示", "体重必须是数字（kg）"); return
        if not (30.0 <= wt <= 150.0):
            messagebox.showwarning("提示", "体重必须在 30~150 kg 之间"); return
        try:
            sec = int(self.var_sec.get())
        except ValueError:
            messagebox.showwarning("提示", "时长格式"); return
        if sec < 1: sec = 1
        if self.raw_file:
            self._finalize_capture()
        raw_dir = os.path.join(HERE, "raw_data")
        os.makedirs(raw_dir, exist_ok=True)
        fn = os.path.join(raw_dir, "esp_raw_%s.txt" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        self.raw_file = open(fn, "w", encoding="utf-8", newline="")
        self.raw_path = fn
        self.raw_vals = []  # 实际写入的行（10 列，含平台参考列）
        self.solved = []; self.session = None; self.pd_curve = []; self.mae = None
        self.esp_curve = []; self.esp_recoil = []; self._solve_lines = []
        self._raw_done = False; self._report_done = False; self._report_guard = None
        self._raw_last_t = time.monotonic(); self._last_line_t = time.monotonic()
        self._cap_plat = bool(self.plat_connected)
        self._cap_pd_t = []; self._cap_pd_v = []; self._cap_blow_t = []; self._cap_blow_v = []
        self._pd_take_t = 0.0; self._blow_take_t = 0.0
        self._cap_link = ("ESP-BLE" if self.var_mode.get() == "ble"
                          else "ESP-Serial:%s" % self.cmb_port.get())
        hdr = [
            "# CPR raw capture (ESP32-S3 onboard solve)",
            "# start=%s  link=%s  wt_kg=%g  duration_s=%d  prep_s=%d  platform=%s" % (
                datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"), self._cap_link,
                wt, sec, PREP_SECONDS, "connected" if self._cap_plat else "not_connected"),
            "# ODR~117Hz (STM32 USART2 8.33ms)  FS_XL=+-4g(0.122mg/LSB)  FS_G=+-500dps(17.5mdps/LSB)",
            "# format: t_ms,ax,ay,az,gx,gy,gz,temp,bt_pd_mm,bt_blow_ml",
            "# bt_pd_mm/bt_blow_ml: 参考平台 BLE 按主机时间插值到每行 IMU 时间；-1 = 无有效平台数据",
        ]
        self.raw_file.write("\n".join(hdr) + "\n")
        self.raw_file.flush()
        self._prepping = True; self._end_spoken = False
        self.lbl_cur.config(text="当前解算深度: -- mm", fg="#888888")
        self.lbl_status.config(text="语音提示: %s" % PREPARE_TEXT)
        threading.Thread(target=self._prep_and_start, args=(wt, sec), daemon=True).start()

    def _prep_and_start(self, wt, sec):
        self.speaker.speak(PREPARE_TEXT)
        for n in range(PREP_SECONDS, 0, -1):
            self.q.put(("status_text", "请准备，将手轻放在假人上… %d 秒后开始按压" % n))
            time.sleep(1.0)
        self.q.put(("status_text", "开始按压"))
        self.speaker.speak(START_TEXT)
        self.q.put(("do_start", (wt, sec)))

    def _do_start(self, wt, sec):
        self._prepping = False
        self.esp.send("wt %.0f" % wt)
        time.sleep(0.05)
        self.esp.send("start %d" % sec)
        self.t0 = time.monotonic(); self.deadline = self.t0 + sec; self.t_end = self.t0 + sec
        self._pd_take_t = self.t0 - 1e-3; self._blow_take_t = self.t0 - 1e-3
        self._stop_sent = False; self._end_guard = None
        self.capturing = True
        self._dirty = True
        if self.plat_connected:
            try: self.ble_mgr.test_start()
            except Exception: pass
        self.lbl_status.config(text="采集中 0.0 / %d s …" % sec)

    def _speak_end_once(self):
        if not self._end_spoken:
            self._end_spoken = True
            threading.Thread(target=self.speaker.speak, args=(END_TEXT,), daemon=True).start()

    def stop_cap(self):
        if self.esp:
            self.esp.send("stop")
        self.capturing = False
        self.deadline = None

    def _maybe_finish_raw(self):
        """原始数据与板载解算结果都到齐后：把解算结果段追加到原始文件末尾并关闭。"""
        if not (self._raw_done and self._report_done):
            return
        if self.raw_file:
            try:
                if self._solve_lines:
                    self.raw_file.write("\n# ===== ESP 板载解算结果（solve_run 输出，采集结束后追加）=====\n")
                    for ln in self._solve_lines:
                        self.raw_file.write(ln + "\n")
                self.raw_file.flush(); self.raw_file.close()
            except Exception:
                pass
            self.raw_file = None
            self.lbl_status.config(text="原始数据 %d 帧 + 板载解算结果已保存 %s" %
                                   (len(self.raw_vals), self.raw_path))
            self._dirty = True
        self._raw_done = True; self._report_done = True

    def _finalize_capture(self):
        self.capturing = False
        self.deadline = None
        self._raw_done = True; self._report_done = True
        self._maybe_finish_raw()
        if self.session is None:
            self.lbl_status.config(text="采集结束（未收到 #SESSION）")
        self._dirty = True

    # ---------------- 原始数据落盘（含采集窗口平台参考列） ----------------
    def _collect_platform_capture(self):
        """把采集窗口 [t0, t_end+0.3s] 内新到的平台 PD/Blow 样本拷入快照（防止 ble_store 环形覆盖）。"""
        if not self._cap_plat or self.t0 is None:
            return
        t_hi = (self.t_end + 0.3) if self.t_end else time.monotonic()
        store = self.ble_store
        with store.lock:
            pt = list(store.pd_t); pv = list(store.pd_v)
            bt = list(store.blow_t); bv = list(store.blow_v)
        i = bisect.bisect_right(pt, self._pd_take_t); j = bisect.bisect_right(pt, t_hi)
        if j > i:
            self._cap_pd_t.extend(pt[i:j]); self._cap_pd_v.extend(pv[i:j])
            self._pd_take_t = pt[j - 1]
        i = bisect.bisect_right(bt, self._blow_take_t); j = bisect.bisect_right(bt, t_hi)
        if j > i:
            self._cap_blow_t.extend(bt[i:j]); self._cap_blow_v.extend(bv[i:j])
            self._blow_take_t = bt[j - 1]

    def _plat_sample_at(self, ht):
        """采集快照内按主机时间插值平台 (pd_mm, blow_ml)；无效返回 (-1.0, -1)。"""
        pd = -1.0
        pt = self._cap_pd_t; pv = self._cap_pd_v
        if pt:
            i = bisect.bisect_left(pt, ht)
            if i <= 0:
                if ht >= pt[0] and (ht - pt[0]) <= 0.5:
                    pd = pv[0]
            elif i >= len(pt):
                if (ht - pt[-1]) <= 0.5:
                    pd = pv[-1]
            else:
                t0, t1 = pt[i - 1], pt[i]
                if (t1 - t0) <= 0.30 and (t1 - t0) > 1e-6:
                    a = (ht - t0) / (t1 - t0)
                    pd = pv[i - 1] * (1.0 - a) + pv[i] * a
                elif (ht - t0) <= 0.5:
                    pd = pv[i - 1]
        blow = -1
        bt = self._cap_blow_t
        if bt:
            j = bisect.bisect_right(bt, ht) - 1
            if j >= 0 and (ht - bt[j]) <= 5.0:
                blow = self._cap_blow_v[j]
        return pd, blow

    def _write_raw_row(self, body):
        """写入一行原始 IMU（8 列 + 平台参考 2 列），供后续训练/离线分析。"""
        self._raw_last_t = time.monotonic()
        pd, blow = -1.0, -1
        if self._cap_plat and self.t0 is not None:
            try:
                t_ms = float(body.split(",", 1)[0])
                pd, blow = self._plat_sample_at(self.t0 + t_ms / 1000.0)
            except Exception:
                pass
        row = "%s,%.1f,%d" % (body, pd, blow)
        self.raw_vals.append(row)
        if self.raw_file:
            try: self.raw_file.write(row + "\n")
            except Exception: pass

    # ---------------- 数据路由（UI 主线程） ----------------
    def _handle_line(self, line):
        if not line:
            return
        self._last_line_t = time.monotonic()
        if line.startswith("#RAW_START"):
            self._raw_last_t = time.monotonic()
            self._collect_platform_capture()
            return
        if line.startswith("#RAW "):
            body = line[5:].strip()
            if not body or body.startswith("#"):
                return
            self._write_raw_row(body)
        elif line.startswith("#RAWB "):
            # EOF 后打包原始帧：每帧 <H t_ms + 7h raw（每行 8/10 帧均可，按 16B 循环解码）
            self._raw_last_t = time.monotonic()
            try:
                data = base64.b64decode(line[6:].strip())
            except Exception:
                return
            for off in range(0, len(data) - 15, 16):
                t_ms = struct.unpack_from("<H", data, off)[0]
                vals = struct.unpack_from("<7h", data, off + 2)
                body = ",".join([str(t_ms)] + [str(v) for v in vals])
                self._write_raw_row(body)
            self._dirty = True
        elif line.startswith("#RAW_END"):
            self._raw_done = True
            if self._report_done:
                self._maybe_finish_raw()
            else:
                self.lbl_status.config(text="原始数据 %d 帧已接收，等待 ESP 解算结果…" % len(self.raw_vals))
        elif line.startswith("#SOLVED "):
            self._solve_lines.append(line)
            p = line.split()
            if len(p) >= 7:
                try:
                    self.solved.append((int(p[1]), float(p[2]), float(p[3]), float(p[4]), float(p[5]), float(p[6])))
                    self._dirty = True
                except ValueError:
                    pass
        elif line.startswith("#RECOIL "):
            self._solve_lines.append(line)
            p = line.split()
            if len(p) >= 4:
                try:
                    self.esp_recoil.append((float(p[2]), float(p[3])))
                    self._dirty = True
                except ValueError:
                    pass
        elif line.startswith("#CURVE_START") or line.startswith("#CURVE_END"):
            self._solve_lines.append(line)
            self._dirty = True
        elif line.startswith("#CURVEB "):
            self._solve_lines.append(line)
            # 每点 6B：<I t_ms + <H depth(0.01mm)（每行 10/20 点均可，按 6B 循环解码）
            try:
                data = base64.b64decode(line[8:].strip())
            except Exception:
                return
            for off in range(0, len(data) - 5, 6):
                t_ms = struct.unpack_from("<I", data, off)[0]
                dv = struct.unpack_from("<H", data, off + 4)[0]
                self.esp_curve.append((t_ms / 1000.0, dv / 100.0))
            self._dirty = True
        elif line.startswith("#BEAT "):
            kv = dict(tok.split("=", 1) for tok in line.split() if "=" in tok)
            try:
                d = float(kv.get("depth", "nan"))
                ok = 50.5 <= d <= 59.5
                self.lbl_cur.config(text="当前解算深度: %.1f mm  %s" % (d, "合格" if ok else "不合格"),
                                    fg="#2ca02c" if ok else "#d62728")
            except ValueError:
                pass
        elif line.startswith("#D "):
            p = line.split()
            if len(p) >= 3:
                try:
                    d = float(p[2])
                    ok = 50.5 <= d <= 59.5
                    self.lbl_cur.config(text="当前解算深度: %.1f mm  %s" % (d, "合格" if ok else "不合格"),
                                        fg="#2ca02c" if ok else "#d62728")
                except ValueError:
                    pass
        elif line.startswith("#SESSION "):
            self._solve_lines.append(line)
            self._report_done = True
            self._report_guard = time.monotonic()
            try:
                self.session = json.loads(line[9:].strip())
            except Exception:
                self.session = {}
            if isinstance(self.session, dict) and "depth" in self.session:
                try:
                    d = float(self.session["depth"])
                    self.lbl_cur.config(text="本次平均深度: %.1f mm  (拍数 %s)" %
                                        (d, self.session.get("beats", "?")),
                                        fg="#d62728")
                except Exception:
                    pass
            self._dirty = True
            self._speak_end_once()
            self.capturing = False
            self.deadline = None
            self._stop_sent = False
            # 逐拍 MAE：仅本次采集连接了平台才计算；算完下发给 ESP 结果页
            self.mae = None
            try:
                if self._cap_plat:
                    self._collect_platform_capture()
                self.mae = self._beat_mae()
            except Exception:
                self.mae = None
            if self.esp:
                if self.mae is not None:
                    self.esp.send("mae %.1f" % self.mae)
                else:
                    self.esp.send("mae off")
            if self._raw_done:
                self._maybe_finish_raw()
            else:
                self.lbl_status.config(text="解算完成，等待 ESP 传输原始数据…")
        elif line.startswith("# sent T") or line.startswith("# solver reset") or line.startswith("# EOF") \
                or line.startswith("# wt") or line.startswith("# raw echo"):
            self.log(line)

    def _poll(self):
        # 1) 处理队列（链路线程只塞队列，这里在主线程安全地更新 UI）
        try:
            while True:
                kind, payload = self.q.get_nowait()
                if kind == "line":
                    self._handle_line(payload)
                elif kind == "esp_status":
                    self.lbl_esp.config(text=payload)
                elif kind == "esp_devs":
                    self._esp_choices = {}
                    labels = []
                    for n, a in (payload or []):
                        lbl = "%s  [%s]" % (n, a)
                        self._esp_choices[lbl] = a
                        labels.append(lbl)
                    self.cmb_ble_dev["values"] = labels
                    if labels:
                        self.cmb_ble_dev.set(labels[0])   # 自动选第一个
                        self.lbl_esp.config(text="找到 %d 个 ESP 蓝牙" % len(labels))
                    else:
                        self.cmb_ble_dev.set("")
                        self.lbl_esp.config(text="未扫到 IMU-CPR 设备")
                elif kind == "ble_status":
                    self.lbl_plat.config(text=payload)
                elif kind == "ble_connected":
                    self.plat_connected = bool(payload)
                    if self.plat_connected:
                        self.lbl_plat.config(text="平台已连接")
                    else:
                        self.lbl_plat.config(text="平台未连接")
                elif kind == "status_text":
                    self.lbl_status.config(text=payload)
                elif kind == "do_start":
                    self._do_start(*payload)
        except queue.Empty:
            pass
        except Exception:
            pass

        # 1.2) 采集期持续快照平台参考数据（供 raw 文件 bt_pd 列）
        if self._cap_plat and self.t0 is not None and (self.capturing or self.raw_file is not None):
            try: self._collect_platform_capture()
            except Exception: pass

        # 1.5) 解算结果已到但原始数据 8s 无新帧（旧固件无 #RAW_END 或链路中断）：收尾
        if self._report_done and not self._raw_done and self._report_guard and \
                (time.monotonic() - max(self._report_guard, self._raw_last_t)) > 8.0:
            self._raw_done = True
            self._maybe_finish_raw()

        # 2) 平台 pd 采样 + 采集计时（主机端限时）
        if self.capturing and self.t0 is not None:
            now = time.monotonic()
            elapsed = now - self.t0
            if self.plat_connected:
                self._dirty = True     # 采集期让平台曲线持续重绘（内部节流）
            if self.deadline is not None and now >= self.deadline:
                self.esp.send("stop")
                self.deadline = None
                self._stop_sent = True
                self._end_guard = now
                self._speak_end_once()
                self.lbl_status.config(text="到达设定时长，已发送停止，等待解算…")
            # 停止后若链路仍在持续来数据（解算/曲线/原始帧传输中）不提前关文件；
            # 仅当 12s 内没有任何新行（链路真断了）才兜底收尾。
            if self._stop_sent and self.session is None and \
                    (now - max(self._end_guard or now, self._last_line_t)) > 12.0:
                self._stop_sent = False
                self._finalize_capture()
            if self.deadline is not None:
                self.lbl_status.config(text="采集中 %.1f s  raw=%d  beats=%d" %
                                       (elapsed, len(self.raw_vals), len(self.solved)))

        # 3) 节流重绘（最多 2 次/秒）
        if self._dirty and (time.monotonic() - self._last_draw) > 0.5:
            self._last_draw = time.monotonic()
            self._dirty = False
            self._draw()

        self.root.after(100, self._poll)

    # ---------------- 画图 ----------------
    def _platform_dense(self):
        """从平台时间序列（优先采集快照）按 100Hz 插值重采样本次采集段（避免 10Hz 漏峰/锯齿）"""
        if not (self.plat_connected or self._cap_plat) or self.t0 is None:
            return []
        if self._cap_pd_t:
            pt = np.array(self._cap_pd_t, float)
            pv = np.array(self._cap_pd_v, float)
        else:
            store = self.ble_store
            with store.lock:
                pt = np.array(store.pd_t, float)
                pv = np.array(store.pd_v, float)
        if len(pt) < 5:
            return []
        t1 = min(time.monotonic(), self.t_end) if self.t_end else time.monotonic()
        m = (pt >= self.t0) & (pt <= t1)
        if m.sum() < 5:
            return []
        xs = np.arange(pt[m][0], pt[m][-1], 0.01)
        ys = np.interp(xs, pt[m], pv[m], left=pv[m][0], right=pv[m][-1])
        return list(zip((xs - self.t0).tolist(), ys.tolist()))

    def _platform_beats_metrics(self):
        """平台分拍与指标：连接且有 pd 时计算；否则 (None, 全 0 指标)"""
        zero = {"count": 0, "rate": 0.0, "depth": 0.0, "pass": 0.0, "recoil": 0.0, "res_mean": 0.0}
        if not (self.plat_connected or self._cap_plat) or self.t0 is None:
            return None, zero
        dense = self._platform_dense()
        if len(dense) < 30:
            return None, zero
        t = np.array([p[0] for p in dense], float)
        pd = np.array([p[1] for p in dense], float)
        beats = ca.platform_beats(t, pd)
        if not beats:
            return None, zero
        m = ca._metrics(beats, ca.PLAT_LO, ca.PLAT_HI, ca.PLAT_REC)
        m["res_mean"] = float(np.mean([b["residual"] for b in beats]))
        return beats, m

    def _platform_metrics(self):
        """平台指标：连接且有 pd 时按平台分拍算；否则全 0"""
        return self._platform_beats_metrics()[1]

    def _beat_mae(self, plat_beats=None):
        """逐拍深度 MAE：ESP 逐拍深度 vs 平台分拍深度，按 t_bot 最近邻匹配（±0.15s）。
        本次采集未连接平台时返回 None（不算 MAE）。"""
        if not self._cap_plat or not self.solved:
            return None
        try:
            if plat_beats is None:
                plat_beats, _ = self._platform_beats_metrics()
            if not plat_beats:
                return None
            pt = np.array([b["t_bot"] for b in plat_beats], float)
            pdv = np.array([b["depth"] for b in plat_beats], float)
            errs = []
            for s in self.solved:
                tb = float(s[1]); dep = float(s[2])
                j = int(np.argmin(np.abs(pt - tb)))
                if abs(pt[j] - tb) <= 0.15:
                    errs.append(abs(dep - pdv[j]))
            need = max(5, int(0.5 * min(len(self.solved), len(plat_beats))))
            if len(errs) < need:
                return None
            return float(np.mean(errs))
        except Exception:
            return None

    def _draw(self):
        self.fig.clf()
        gs = GridSpec(2, 1, height_ratios=[1.5, 1], hspace=0.32, top=0.93, bottom=0.05)
        ax = self.fig.add_subplot(gs[0])
        ax2 = self.fig.add_subplot(gs[1]); ax2.axis("off")

        if (self.plat_connected or self._cap_plat) and self.t0 is not None:
            dense = self._platform_dense()
            if dense:
                ax.plot([p[0] for p in dense], [p[1] for p in dense],
                        color="#1f77b4", lw=1.2, label="参考平台 bt_pd")
            else:
                ax.plot([0], [0], color="#1f77b4", lw=1.0, label="参考平台 bt_pd (等待数据)")
        else:
            ax.plot([0], [0], color="#1f77b4", lw=1.0, label="平台未连接 (=0)")
        if self.esp_curve:
            ax.plot([p[0] for p in self.esp_curve], [p[1] for p in self.esp_curve],
                    "-", color="#d62728", lw=1.0, alpha=0.9, label="ESP 解算深度曲线（板载）")
        elif self.solved:
            ts = [b[1] for b in self.solved]; ds = [b[2] for b in self.solved]
            ax.plot(ts, ds, "-o", color="#d62728", ms=3, lw=1.0, label="ESP 解算逐拍深度")
        if self.esp_recoil:
            ax.plot([p[0] for p in self.esp_recoil], [p[1] for p in self.esp_recoil],
                    "o", color="#2ca02c", ms=3.5, mec="none",
                    label="ESP 回弹顶点=回弹残余 (判 <%g mm)" % ca.IMU_REC)
            ax.axhline(ca.IMU_REC, color="#2ca02c", lw=0.6, ls=":")
        ax.axhspan(ca.PLAT_LO, ca.PLAT_HI, color="#2ca02c", alpha=0.08)
        ax.axhline(ca.PLAT_LO, color="#2ca02c", lw=0.7, ls="--"); ax.axhline(ca.PLAT_HI, color="#2ca02c", lw=0.7, ls="--")
        ax.axhline(ca.IMU_LO, color="#d62728", lw=0.7, ls=":"); ax.axhline(ca.IMU_HI, color="#d62728", lw=0.7, ls=":")
        ax.set_ylabel("depth mm"); ax.set_xlabel("t s"); ax.grid(alpha=0.25)
        ax.set_title("全程深度曲线：参考平台 vs ESP 板载解算（绿点=回弹残余，绿带=平台合格区 %.0f~%.0f，红点线=ESP 合格区 %.1f~%.1f）"
                     % (ca.PLAT_LO, ca.PLAT_HI, ca.IMU_LO, ca.IMU_HI), fontsize=10)
        ax.legend(loc="upper right", fontsize=8)

        em = self.session or {"beats": 0, "freq": 0.0, "depth": 0.0, "pass": 0.0, "recoil": 0.0}
        plat_beats, pm = self._platform_beats_metrics()
        mae = self._beat_mae(plat_beats)
        self.mae = mae
        esp_res = (sum(b[3] for b in self.solved) / len(self.solved)) if self.solved else 0.0
        def fmt(v, nd=1):
            return ("%." + str(nd) + "f") % v if isinstance(v, (int, float)) else "-"
        rows = [
            ["按压次数", fmt(pm["count"] if pm["count"] else 0, 0), str(em.get("beats", 0))],
            ["频率 cpm", fmt(pm["rate"]), fmt(em.get("freq", 0.0))],
            ["平均深度 mm", fmt(pm["depth"]), fmt(em.get("depth", 0.0))],
            ["深度合格率 %", fmt(pm["pass"]), fmt(em.get("pass", 0.0))],
            ["回弹合格率 %", fmt(pm["recoil"]), fmt(em.get("recoil", 0.0))],
            ["回弹残余均值 mm", fmt(pm.get("res_mean", 0.0)), fmt(esp_res)],
            ["逐拍深度 MAE mm", "—", fmt(mae) if mae is not None else "—"],
        ]
        tab = ax2.table(cellText=rows, colLabels=["指标", "参考平台", "ESP 解算"],
                        loc="upper center", cellLoc="center")
        tab.auto_set_font_size(False); tab.set_fontsize(9.5); tab.scale(1, 1.12)
        wt_s = self.var_wt.get().strip() or "--"
        if not self._cap_plat:
            mae_note = "本次未连接平台，不计算 MAE。"
        elif mae is None:
            mae_note = "MAE 匹配拍数不足，不计算。"
        else:
            mae_note = "逐拍 MAE = ESP 与平台按 t_bot 匹配(±0.15s)的 |深度差| 均值。"
        note = ("平台未连接时平台列置 0。" if not self.plat_connected else "") + \
               "判据：深度 平台%.0f-%.0f / ESP %.1f-%.1f，回弹两侧<%.0f mm；体重 %s kg。" % (
                   50, 60, 50.5, 59.5, 15, wt_s) + mae_note
        ax2.text(0.02, 0.01, note, transform=ax2.transAxes, fontsize=8, color="#555", va="bottom")
        self.canvas.draw_idle()

    def save_png(self):
        # 默认与原始数据同目录、同文件名规则（esp_raw_时间.png），无需弹窗
        if self.raw_path:
            base = os.path.splitext(self.raw_path)[0]
        else:
            base = os.path.join(HERE, "raw_data", "esp_raw_%s" %
                                datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        fn = base + ".png"
        if os.path.exists(fn):
            i = 2
            while os.path.exists("%s_%d.png" % (base, i)):
                i += 1
            fn = "%s_%d.png" % (base, i)
        self.fig.savefig(fn, dpi=150)
        self.lbl_status.config(text="图片已保存 %s" % fn)


def main():
    root = tk.Tk()
    try:
        root.tk.call("tk", "scaling", 1.2)
    except Exception:
        pass
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
