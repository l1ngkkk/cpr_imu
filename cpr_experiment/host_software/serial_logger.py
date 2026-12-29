# -*- coding: utf-8 -*-
"""
LSM6DSV 原始数据采集工具（串口 → txt）+ 采集后质量对比

流程：
    0. 体重(kg)为必填输入：未输入时点开始会取消本次测量并语音"请输入体重"；
    1. 选择串口和保存位置，点“开始采集”；
    2. 程序先等下位机发来 "# READY"；
    3. 语音播报“请准备，将手轻放在假人上”，等 5 秒；
    4. 语音播报“开始按压”，说完后发开始命令 'S' 并开始计时读 IMU；
    5. 下位机回 "# ACK" 后立即开始连续发数据（"# BEGIN" ... "# EOF"），
       时长为界面设定值；到时间后语音播报“时间到”；
    6. 收到 "# EOF" 自动停止、保存文件，并自动分析：
       弹出对比图（参考平台 bt_pd vs IMU 拟合的深度曲线 +
       次数/频率/平均深度/合格率/回弹合格率，全部写在图里），
       点“保存图片”可存到与原始数据相同的位置。

串口使用 STM32 的 USART2 实体串口（PA2=TX, PA3=RX, 115200），经 USB-TTL 接电脑 COM 口；
USB CDC 虚拟串口不再用于采集。
固件只读一颗 IMU，输出 8 列；蓝牙是可选的第二路数据源（BLE UART，约 20 Hz）。

读取方式有两种：
    A. 有线串口：STM32 LSM6DSV，走 READY/ACK/BEGIN 协议（本文默认流程）；
    B. 蓝牙串口：WT9011DCL，直接读 0x55 0x51/0x52 原始六轴包，不发命令。

WT9011DCL 保存格式：
    t_ms,ax,ay,az,gx,gy,gz,temp
    全部是 int16 原始 LSB；默认 ±16 g / ±2000 dps，换算写在文件头。

下位机协议（单字节，避免多字节命令在接收寄存器里被拆开）：
    'S' / '1'   开始（下位机回 ACK 后立即 BEGIN；准备倒计时在上位机侧）
    'X' / '0'   中止（采集过程中有效）
    'T<秒>\n'   设置本次采集时长（1~600 s，默认 40 s）
    '# READY'   下位机空闲，可以接收开始命令（空闲时每 0.5 s 打一次）
    '# ACK'     已收到开始命令
    '# BEGIN'   数据开始
    '# EOF ...' 数据结束（正常结束或中止）

数据格式（每行一条，单 IMU 8 列 + 蓝牙 2 列）：
    t_ms,ax,ay,az,gx,gy,gz,temp,bt_pd_mm,bt_blow_ml
    ax..az : 加速度原始 LSB（±4 g 时 0.122 mg/LSB）
    gx..gz : 陀螺原始 LSB（±500 dps 时 17.5 mdps/LSB）
    temp   : 温度原始值（25 + raw/256 摄氏度）
    bt_pd_mm  : 蓝牙按压深度，mm；-1 表示无有效数据
    bt_blow_ml: 蓝牙吹气强度，ml；-1 表示无有效数据

蓝牙（BLE UART）可选，需要安装 bleak：
    pip install bleak

语音播报使用 Windows 自带 System.Speech（voice_tts.py），无需额外依赖。
以 "#" 开头的是注释/进度行，可在界面里选择是否保留。
"""

import os
import io
import time
import base64
import queue
import threading
import datetime
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

from wt9011_reader import WT9011Parser
from voice_tts import Speaker

try:
    import wt_ble_reader
except Exception as _wt_ble_err:
    wt_ble_reader = None
    _WT_BLE_IMPORT_ERROR = str(_wt_ble_err)

# 蓝牙（BLE UART）读取模块；没装 bleak 时也能正常使用 USB 采集
try:
    import ble_reader
except Exception as _ble_err:
    ble_reader = None
    _BLE_IMPORT_ERROR = str(_ble_err)

# ---------------------------------------------------------------------------
# 依赖检查：pyserial
# ---------------------------------------------------------------------------
try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


BAUD_LIST = ["9600", "19200", "38400", "57600",
             "115200", "230400", "460800", "921600"]

DEFAULT_BAUD = "115200"
WT_DEFAULT_BAUD = "9600"

# 预览窗口最多显示多少行（防止界面卡顿）
MAX_PREVIEW_LINES = 200

# ---------------------------------------------------------------------------
# 采集流程参数（准备倒计时在上位机侧：语音提示 + 5 s；板端收到 S 立即发数据）
# ---------------------------------------------------------------------------
COUNTDOWN_S = 5          # 语音“请准备”之后的准备秒数
PREPARE_TEXT = "请准备，将手轻放在假人上"
START_TEXT = "开始按压"
END_TEXT = "时间到"
CAPTURE_S = 40           # 默认采集时长，界面里可以改
MIN_CAPTURE_S = 1
MAX_CAPTURE_S = 600
READY_TIMEOUT = 5.0      # 打开串口后等 # READY 的上限
ACK_TIMEOUT = 2.0        # 发 S 后等 # ACK 的上限
START_GUARD_S = 8.0      # ACK 后等 # BEGIN 的上限
STREAM_MARGIN_S = 5.0    # BEGIN 后等 # EOF 的余量（采集时长 + 这个值）
BLE_MERGE_DELAY_S = 0.30 # 数据行延迟写入，等后面的 BLE 包到达后做插值

CMD_START = b"S"
CMD_STOP = b"X"


def _is_data_line(text):
    """判断是否是 8/9/10 列（下位机）或 11/12 列（带蓝牙）的数据行"""
    parts = text.split(",")
    if len(parts) not in (8, 9, 10, 11, 12, 15, 17):
        return False
    try:
        if len(parts) <= 9:
            for p in parts:
                int(p)
        elif len(parts) == 10:
            # 10 列有两种：旧固件 8+adc_cv+adc_raw，或新固件 8+蓝牙
            try:
                for p in parts:
                    int(p)
                return True
            except ValueError:
                for p in parts[:8]:
                    int(p)
                float(parts[8])
                int(parts[9])
        elif len(parts) == 11:
            # 旧格式：9 列下位机 + 2 列蓝牙
            for p in parts[:9]:
                int(p)
            float(parts[9])
            int(parts[10])
        elif len(parts) == 12:
            # 旧格式：10 列下位机（含 adc_raw）+ 2 列蓝牙
            for p in parts[:10]:
                int(p)
            float(parts[10])
            int(parts[11])
        elif len(parts) == 15:
            # 双 IMU 原始行：t + 7 + 7
            for p in parts:
                int(p)
        else:
            # 双 IMU + 2 列蓝牙
            for p in parts[:15]:
                int(p)
            float(parts[15])
            int(parts[16])
    except ValueError:
        return False
    return True


def _decode_line(raw):
    """串口字节 -> 去掉行尾的文本"""
    try:
        return raw.decode("utf-8").rstrip("\r\n")
    except UnicodeDecodeError:
        return raw.decode("latin-1").rstrip("\r\n")


def _unique_path(path):
    """文件已存在时自动加 _2、_3……，避免连续采集互相覆盖"""
    if not os.path.exists(path):
        return path

    root, ext = os.path.splitext(path)
    for i in range(2, 1000):
        cand = "%s_%d%s" % (root, i, ext)
        if not os.path.exists(cand):
            return cand
    return path


class LoggerApp(object):
    """串口采集 + 写文件的图形界面"""

    def __init__(self, root):
        self.root = root
        self.root.title("IMU 原始数据采集（有线 / 蓝牙串口）")
        self.root.geometry("820x780")
        self.root.minsize(760, 680)
        self.var_mode = tk.StringVar(value="wired")
        self.var_wt_ble = tk.BooleanVar(value=False)
        self.var_wt_com = tk.BooleanVar(value=False)

        self.thread = None
        self.running = False
        self.file = None

        # 统计量（工作线程写、界面线程读）
        self.stat_lines = 0
        self.stat_bytes = 0
        self.stat_start = 0.0
        self.stat_error = ""
        self.stat_adc_cv = -1
        self.stat_adc_raw = -1
        self.ui_queue = queue.Queue()
        self.ble_queue = queue.Queue()
        self.wt_data_queue = queue.Queue()
        self.wt_ble_manager = None

        # 蓝牙数据缓存（即使没装 bleak 也可以存在，只是不会更新）
        if ble_reader is not None:
            self.ble_store = ble_reader.BleDataStore()
        else:
            self.ble_store = None
        self.ble_manager = None
        self._ble_connected = False
        self._ble_started = False
        self._ble_choices = {}
        self._wt_choices = {}
        self.stat_bt_pd = -1.0
        self.stat_bt_blow = -1

        # 倒计时 / 本次采集状态
        self._count_job = None
        self._count_left = COUNTDOWN_S
        self._capture_s = CAPTURE_S
        self._t_begin = None
        self._eof_received = False
        self._board_aborted = False
        self._stopped_by_user = False
        self._saved_path = ""

        # 语音播报（Windows System.Speech）与采集后对比结果
        self.speaker = Speaker()
        threading.Thread(target=self.speaker.warmup, daemon=True).start()
        self._last_analysis = None
        self._final_status = ""
        self.result_queue = queue.Queue()
        self._result_win = None
        self._result_photo = None
        self._result_png = None
        self._result_raw_path = ""
        self.root.after(300, self._poll_results)

        self._build_ui()
        self._refresh_ports()

        # 蓝牙后台线程（没装 bleak 时 BleManager 不会启动线程）
        if ble_reader is not None:
            self.ble_manager = ble_reader.BleManager(self.ble_store, self.ble_queue)

        # WT9011DCL 软件内 BLE 直连
        if wt_ble_reader is not None:
            self.wt_ble_manager = wt_ble_reader.WTBleManager(
                self.ble_queue, self.wt_data_queue)

        if (self.ble_manager is not None) or (self.wt_ble_manager is not None):
            self.root.after(200, self._poll_ble)

        self._on_mode_change()

        # 没装 pyserial 时直接提示
        if serial is None:
            messagebox.showerror(
                "缺少依赖",
                "没有找到 pyserial。\n\n"
                "请在命令行执行：\n\n"
                "    pip install pyserial\n\n"
                "安装完成后重新运行本程序。")
            self.btn_start.config(state="disabled")

    # ------------------------------------------------------------------
    #  界面
    # ------------------------------------------------------------------
    def _build_ui(self):
        pad = {"padx": 8, "pady": 6}

        # ---- 读取方式 ----
        box_mode = ttk.LabelFrame(self.root, text="读取方式")
        box_mode.pack(fill="x", **pad)

        ttk.Radiobutton(box_mode, text="有线串口（STM32 LSM6DSV）",
                        variable=self.var_mode, value="wired",
                        command=self._on_mode_change).pack(
            side="left", padx=8, pady=6)
        ttk.Radiobutton(box_mode, text="WT9011DCL（软件内 BLE）",
                        variable=self.var_mode, value="wt",
                        command=self._on_mode_change).pack(
            side="left", padx=8, pady=6)

        self.chk_wt_ble = ttk.Checkbutton(
            box_mode, text="WT 模式同时接收测试平台 BLE（PD/Blow）",
            variable=self.var_wt_ble, command=self._on_mode_change,
            state="disabled")
        self.chk_wt_ble.pack(side="left", padx=8)

        self.lbl_mode_hint = ttk.Label(
            box_mode,
            text="有线：等待 READY → 语音提示 + 5 s 准备 → 采集")
        self.lbl_mode_hint.pack(side="left", padx=12)

        # ---- 串口设置 ----
        box_com = ttk.LabelFrame(self.root, text="串口设置")
        box_com.pack(fill="x", **pad)

        ttk.Label(box_com, text="串口：").grid(row=0, column=0, sticky="w", padx=6, pady=6)
        self.cmb_port = ttk.Combobox(box_com, width=18, state="readonly")
        self.cmb_port.grid(row=0, column=1, sticky="w", padx=6, pady=6)

        self.btn_refresh = ttk.Button(box_com, text="刷新", width=8, command=self._refresh_ports)
        self.btn_refresh.grid(row=0, column=2, padx=6, pady=6)

        ttk.Label(box_com, text="波特率：").grid(row=0, column=3, sticky="w", padx=6, pady=6)
        self.cmb_baud = ttk.Combobox(box_com, width=12, values=BAUD_LIST)
        self.cmb_baud.set(DEFAULT_BAUD)
        self.cmb_baud.grid(row=0, column=4, sticky="w", padx=6, pady=6)

        # ---- WT9011DCL BLE 直连 ----
        box_wt = ttk.LabelFrame(self.root, text="WT9011DCL 蓝牙（软件内直连，默认）")
        box_wt.pack(fill="x", **pad)

        self.btn_wt_scan = ttk.Button(box_wt, text="扫描 WT", width=10,
                                      command=self._wt_ble_scan)
        self.btn_wt_scan.pack(side="left", padx=6, pady=6)

        self.cmb_wt_ble = ttk.Combobox(box_wt, width=34, state="readonly")
        self.cmb_wt_ble.pack(side="left", padx=6, pady=6)

        self.btn_wt_connect = ttk.Button(box_wt, text="连接", width=8,
                                         command=self._wt_ble_connect)
        self.btn_wt_connect.pack(side="left", padx=6, pady=6)

        self.btn_wt_disconnect = ttk.Button(box_wt, text="断开", width=8,
                                            command=self._wt_ble_disconnect)
        self.btn_wt_disconnect.pack(side="left", padx=6, pady=6)

        self.lbl_wt = ttk.Label(box_wt, text="未连接")
        self.lbl_wt.pack(side="left", padx=10)

        self.chk_wt_com = ttk.Checkbutton(
            box_wt, text="改用蓝牙串口 COM（不走软件内 BLE）",
            variable=self.var_wt_com, command=self._on_mode_change)
        self.chk_wt_com.pack(side="left", padx=8)

        row_wt2 = ttk.Frame(box_wt)
        row_wt2.pack(fill="x", padx=6, pady=(0, 6))
        ttk.Label(row_wt2, text="或直接输入 MAC：").pack(side="left")
        self.var_wt_addr = tk.StringVar(value="cc:07:0a:89:06:4b")
        self.ent_wt_addr = ttk.Entry(row_wt2, textvariable=self.var_wt_addr, width=24)
        self.ent_wt_addr.pack(side="left", padx=6)
        self.btn_wt_addr = ttk.Button(row_wt2, text="按 MAC 连接", width=12,
                                      command=self._wt_ble_connect_addr)
        self.btn_wt_addr.pack(side="left", padx=6)

        if wt_ble_reader is None:
            self.lbl_wt.config(text="WT BLE 模块加载失败")
            self.btn_wt_scan.config(state="disabled")
            self.btn_wt_connect.config(state="disabled")
            self.btn_wt_disconnect.config(state="disabled")
        elif not wt_ble_reader.WT_BLE_AVAILABLE:
            self.lbl_wt.config(text="未安装 bleak，WT 只能用 COM")
            self.btn_wt_scan.config(state="disabled")
            self.btn_wt_connect.config(state="disabled")
            self.btn_wt_disconnect.config(state="disabled")

        # ---- 蓝牙 ----
        box_ble = ttk.LabelFrame(self.root, text="蓝牙（BLE UART，约 20 Hz，可选）")
        box_ble.pack(fill="x", **pad)

        self.btn_ble_scan = ttk.Button(box_ble, text="扫描", width=8,
                                       command=self._ble_scan)
        self.btn_ble_scan.pack(side="left", padx=6, pady=6)

        self.cmb_ble = ttk.Combobox(box_ble, width=38, state="readonly")
        self.cmb_ble.pack(side="left", padx=6, pady=6)

        self.btn_ble_connect = ttk.Button(box_ble, text="连接", width=8,
                                          command=self._ble_connect)
        self.btn_ble_connect.pack(side="left", padx=6, pady=6)

        self.btn_ble_disconnect = ttk.Button(box_ble, text="断开", width=8,
                                             command=self._ble_disconnect)
        self.btn_ble_disconnect.pack(side="left", padx=6, pady=6)

        self.lbl_ble = ttk.Label(box_ble, text="未连接")
        self.lbl_ble.pack(side="left", padx=12)

        # 扫描不到时可以直接按 MAC 地址连接
        row2 = ttk.Frame(box_ble)
        row2.pack(fill="x", padx=6, pady=(0, 6))
        ttk.Label(row2, text="或直接输入地址：").pack(side="left")
        self.var_ble_addr = tk.StringVar(value="24:D5:FA:B8:78:AF")
        self.ent_ble_addr = ttk.Entry(row2, textvariable=self.var_ble_addr, width=24)
        self.ent_ble_addr.pack(side="left", padx=6)
        self.btn_ble_addr = ttk.Button(row2, text="按地址连接", width=12,
                                       command=self._ble_connect_addr)
        self.btn_ble_addr.pack(side="left", padx=6)

        if ble_reader is None:
            self.lbl_ble.config(text="蓝牙模块加载失败")
            self.btn_ble_scan.config(state="disabled")
            self.btn_ble_connect.config(state="disabled")
            self.btn_ble_disconnect.config(state="disabled")
            self.btn_ble_addr.config(state="disabled")
            self.ent_ble_addr.config(state="disabled")
        elif not ble_reader.BLE_AVAILABLE:
            self.lbl_ble.config(text="未安装 bleak（pip install bleak）")
            self.btn_ble_scan.config(state="disabled")
            self.btn_ble_connect.config(state="disabled")
            self.btn_ble_disconnect.config(state="disabled")
            self.btn_ble_addr.config(state="disabled")
            self.ent_ble_addr.config(state="disabled")

        # ---- 保存设置 ----
        box_file = ttk.LabelFrame(self.root, text="保存位置")
        box_file.pack(fill="x", **pad)

        ttk.Label(box_file, text="文件：").grid(row=0, column=0, sticky="w", padx=6, pady=6)
        self.var_path = tk.StringVar(value=self._default_filename())
        self.ent_path = ttk.Entry(box_file, textvariable=self.var_path, width=62)
        self.ent_path.grid(row=0, column=1, sticky="we", padx=6, pady=6)

        self.btn_browse = ttk.Button(box_file, text="浏览…", width=8, command=self._browse)
        self.btn_browse.grid(row=0, column=2, padx=6, pady=6)

        box_file.columnconfigure(1, weight=1)

        self.var_keep_comment = tk.BooleanVar(value=True)
        ttk.Checkbutton(box_file,
                        text="保留 # 开头的注释/进度行（取消勾选则只保存数据行）",
                        variable=self.var_keep_comment).grid(
            row=1, column=0, columnspan=3, sticky="w", padx=6, pady=(0, 6))

        # ---- 采集设置 ----
        box_cap = ttk.LabelFrame(self.root, text="采集设置")
        box_cap.pack(fill="x", **pad)

        ttk.Label(box_cap, text="采集时长(秒)：").pack(side="left", padx=6, pady=6)
        self.var_capture = tk.StringVar(value=str(CAPTURE_S))
        self.spn_capture = tk.Spinbox(box_cap,
                                      from_=MIN_CAPTURE_S,
                                      to=MAX_CAPTURE_S,
                                      increment=5,
                                      width=8,
                                      textvariable=self.var_capture)
        self.spn_capture.pack(side="left", padx=6, pady=6)
        ttk.Label(box_cap, text="默认 40 s，范围 1~600 s").pack(side="left", padx=6)

        ttk.Label(box_cap, text="体重(kg,必填):").pack(side="left", padx=(16, 6), pady=6)
        self.var_weight = tk.StringVar(value="")
        self.ent_weight = ttk.Entry(box_cap, width=7, textvariable=self.var_weight)
        self.ent_weight.pack(side="left", padx=6, pady=6)
        ttk.Label(box_cap, text="开始前必须输入，否则取消并播报").pack(side="left", padx=6)

        # ---- 控制 ----
        box_ctrl = ttk.Frame(self.root)
        box_ctrl.pack(fill="x", **pad)

        self.btn_start = ttk.Button(box_ctrl, text="开始采集", width=12, command=self._start)
        self.btn_start.pack(side="left", padx=6)

        self.btn_stop = ttk.Button(box_ctrl, text="停止", width=10,
                                   command=self._stop, state="disabled")
        self.btn_stop.pack(side="left", padx=6)

        self.lbl_status = ttk.Label(
            box_ctrl, text="就绪（点击开始：语音提示 + 5 s 准备，采集时长可改）")
        self.lbl_status.pack(side="left", padx=16)

        # 准备倒计时的大数字
        self.lbl_count = tk.Label(box_ctrl, text="",
                                  font=("Segoe UI", 20, "bold"),
                                  fg="#d35400")
        self.lbl_count.pack(side="right", padx=(8, 16))

        # ---- 预览 ----
        box_view = ttk.LabelFrame(self.root, text="接收预览（只显示最后若干行）")
        box_view.pack(fill="both", expand=True, **pad)

        self.txt = tk.Text(box_view, height=18, wrap="none")
        self.txt.pack(side="left", fill="both", expand=True)

        sb = ttk.Scrollbar(box_view, orient="vertical", command=self.txt.yview)
        sb.pack(side="right", fill="y")
        self.txt.configure(yscrollcommand=sb.set)
        self.txt.configure(state="disabled")

    # ------------------------------------------------------------------
    #  小工具
    # ------------------------------------------------------------------
    def _default_filename(self):
        prefix = "wt9011_raw" if self.var_mode.get() == "wt" else "lsm6dsv_raw"
        name = "%s_%s.txt" % (prefix, datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), name)

    def _refresh_ports(self):
        ports = []
        if list_ports is not None:
            try:
                ports = [p.device for p in list_ports.comports()]
            except Exception:
                ports = []

        self.cmb_port["values"] = ports

        if ports:
            if self.cmb_port.get() not in ports:
                self.cmb_port.set(ports[0])
            self.lbl_status.config(
                text="找到 %d 个串口（点击开始：语音提示 + 5 s 准备）" % len(ports))
        else:
            self.cmb_port.set("")
            self.lbl_status.config(text="没有找到串口，请插好 USB 线后点“刷新”")

    def _on_mode_change(self):
        wt = (self.var_mode.get() == "wt")
        wt_ok = (wt_ble_reader is not None) and \
                getattr(wt_ble_reader, "WT_BLE_AVAILABLE", False)

        self.chk_wt_ble.config(state="normal" if wt else "disabled")
        self.chk_wt_com.config(state="normal" if wt else "disabled")

        use_com = wt and self.var_wt_com.get()
        use_wt_ble = wt and (not use_com)

        # 串口/波特率只在有线或 WT 的 COM 方式下可用
        self.cmb_port.config(state="readonly" if (not wt or use_com) else "disabled")
        self.cmb_baud.config(state="normal" if (not wt or use_com) else "disabled")
        self.btn_refresh.config(state="normal" if (not wt or use_com) else "disabled")

        # WT BLE 控件只在软件内 BLE 方式下可用
        state = "normal" if (use_wt_ble and wt_ok) else "disabled"
        self.btn_wt_scan.config(state=state)
        self.btn_wt_connect.config(state=state)
        self.btn_wt_disconnect.config(state=state)
        self.btn_wt_addr.config(state=state)
        self.ent_wt_addr.config(state="normal" if state == "normal" else "disabled")
        self.cmb_wt_ble.config(state="readonly" if state == "normal" else "disabled")

        if wt:
            self.cmb_baud.set(WT_DEFAULT_BAUD)
            if use_com:
                self.lbl_mode_hint.config(
                    text="WT 蓝牙串口：选 COM 口，默认 9600")
                self.lbl_status.config(text="蓝牙串口模式：请选择 WT9011DCL 的 COM 口")
            else:
                self.lbl_mode_hint.config(
                    text="WT 软件内 BLE：先扫描/连接 WT9011DCL（默认）")
                self.lbl_status.config(text="WT BLE 模式：请扫描并连接 WT9011DCL")
        else:
            self.cmb_baud.set(DEFAULT_BAUD)
            self.lbl_mode_hint.config(
                text="有线：等待 READY → 语音提示 + 5 s 准备 → 采集")
            self.lbl_status.config(text="有线模式：等待下位机 # READY")

    def _browse(self):
        path = filedialog.asksaveasfilename(
            title="选择保存位置",
            defaultextension=".txt",
            initialfile=os.path.basename(self.var_path.get()),
            filetypes=[("文本文件", "*.txt"), ("CSV 文件", "*.csv"), ("所有文件", "*.*")])
        if path:
            self.var_path.set(path)

    # ------------------------------------------------------------------
    #  蓝牙
    # ------------------------------------------------------------------
    def _ble_scan(self):
        if (ble_reader is None) or (self.ble_manager is None):
            messagebox.showwarning("蓝牙", "蓝牙模块未加载。")
            return
        if not ble_reader.BLE_AVAILABLE:
            messagebox.showwarning(
                "蓝牙",
                "没有找到 bleak。\n\n请在命令行执行：\n\n"
                "    pip install bleak\n\n安装后重新运行本程序。")
            return
        self.lbl_ble.config(text="扫描中…")
        self.ble_manager.scan()

    def _ble_connect(self):
        if (self.ble_manager is None) or (not ble_reader.BLE_AVAILABLE):
            return
        label = self.cmb_ble.get().strip()
        if not label:
            messagebox.showwarning("蓝牙", "请先扫描并选择一个蓝牙设备。")
            return
        address = self._ble_choices.get(label)
        if not address:
            messagebox.showwarning("蓝牙", "设备地址无效，请重新扫描。")
            return
        self.lbl_ble.config(text="连接中…")
        self.ble_manager.connect(address)

    def _ble_disconnect(self):
        if self.ble_manager is not None:
            self.ble_manager.disconnect()

    def _ble_connect_addr(self):
        if (self.ble_manager is None) or (not ble_reader.BLE_AVAILABLE):
            return
        address = self.var_ble_addr.get().strip()
        if not address:
            messagebox.showwarning("蓝牙", "请输入蓝牙 MAC 地址。")
            return
        self.lbl_ble.config(text="连接中…")
        self.ble_manager.connect(address)

    # ------------------------------------------------------------------
    #  WT9011DCL 软件内 BLE
    # ------------------------------------------------------------------
    def _wt_ble_scan(self):
        if (wt_ble_reader is None) or (self.wt_ble_manager is None):
            messagebox.showwarning("WT BLE", "WT BLE 模块未加载。")
            return
        if not wt_ble_reader.WT_BLE_AVAILABLE:
            messagebox.showwarning("WT BLE", "没有找到 bleak，WT 只能用 COM 口。")
            return
        if self.var_wt_com.get():
            messagebox.showinfo("WT BLE", "当前勾选了“使用蓝牙串口 COM”，\n"
                                          "软件内 BLE 不会参与采集。")
            return
        self.lbl_wt.config(text="扫描 WT…")
        self.wt_ble_manager.scan()

    def _wt_ble_connect(self):
        if (self.wt_ble_manager is None) or (not wt_ble_reader.WT_BLE_AVAILABLE):
            return
        label = self.cmb_wt_ble.get().strip()
        if not label:
            messagebox.showwarning("WT BLE", "请先扫描并选择 WT 设备。")
            return
        address = self._wt_choices.get(label)
        if not address:
            messagebox.showwarning("WT BLE", "设备地址无效，请重新扫描。")
            return
        self.lbl_wt.config(text="连接 WT…")
        self.wt_ble_manager.connect(address)

    def _wt_ble_disconnect(self):
        if self.wt_ble_manager is not None:
            self.wt_ble_manager.disconnect()

    def _wt_ble_connect_addr(self):
        if (self.wt_ble_manager is None) or (not wt_ble_reader.WT_BLE_AVAILABLE):
            return
        address = self.var_wt_addr.get().strip()
        if not address:
            messagebox.showwarning("WT BLE", "请输入 WT 的 MAC 地址。")
            return
        self.lbl_wt.config(text="连接 WT…")
        self.wt_ble_manager.connect(address)

    def _on_wt_devices(self, items):
        self._wt_choices = {}
        labels = []
        for label, address in (items or []):
            self._wt_choices[label] = address
            labels.append(label)
        self.cmb_wt_ble["values"] = labels
        if labels:
            self.cmb_wt_ble.set(labels[0])
        else:
            self.cmb_wt_ble.set("")

    def _on_wt_connected(self, address):
        if address:
            self.lbl_wt.config(text="WT 已连接")
            self.btn_wt_disconnect.config(state="normal")
            self.btn_wt_connect.config(state="disabled")
        else:
            self.lbl_wt.config(text="未连接")
            self.btn_wt_disconnect.config(state="normal")
            self.btn_wt_connect.config(state="normal")

    def _on_ble_devices(self, items):
        self._ble_choices = {}
        labels = []
        for label, address in (items or []):
            self._ble_choices[label] = address
            labels.append(label)
        self.cmb_ble["values"] = labels
        if labels:
            self.cmb_ble.set(labels[0])
        else:
            self.cmb_ble.set("")

    def _on_ble_connected(self, address):
        self._ble_connected = address is not None
        if address:
            self.lbl_ble.config(text="已连接")
            self.btn_ble_disconnect.config(state="normal")
            self.btn_ble_connect.config(state="disabled")
            # 采集途中才连上蓝牙：补发一次 TestStart
            if self.running and (self._t_begin is not None) and (not self._ble_started):
                self.ble_manager.test_start()
                self._ble_started = True
        else:
            self.lbl_ble.config(text="未连接")
            self.btn_ble_disconnect.config(state="normal")
            self.btn_ble_connect.config(state="normal")
            self._ble_started = False

    def _append_preview(self, text):
        self.txt.configure(state="normal")
        self.txt.insert("end", text + "\n")
        lines = int(self.txt.index("end-1c").split(".")[0])
        if lines > MAX_PREVIEW_LINES:
            self.txt.delete("1.0", "%d.0" % (lines - MAX_PREVIEW_LINES))
        self.txt.see("end")
        self.txt.configure(state="disabled")

    def _cancel_countdown(self):
        if self._count_job is not None:
            try:
                self.root.after_cancel(self._count_job)
            except Exception:
                pass
            self._count_job = None

    def _voice_prepare(self, emit):
        """语音提示 + 5 s 准备（采集线程内调用）。返回 False = 期间被中止。

        时序：说“请准备，将手轻放在假人上” → 等 5 s → 说“开始按压”，
        说完才返回，调用方随即发开始命令 / 开始计时。
        """
        emit("prep", PREPARE_TEXT)
        self.speaker.speak(PREPARE_TEXT)

        for n in range(COUNTDOWN_S, 0, -1):
            if not self.running:
                return False
            emit("countdown", n)
            t0 = time.monotonic()
            while self.running and (time.monotonic() - t0) < 1.0:
                time.sleep(0.05)
        if not self.running:
            return False

        emit("countdown", 0)
        emit("status", "开始按压")
        self.speaker.speak(START_TEXT)
        return self.running

    def _announce_end_and_analyze(self, emit, path):
        """正常采集结束：播报“时间到”，然后分析并推送对比图（采集线程内）"""
        self.speaker.speak(END_TEXT)
        try:
            import capture_analysis
            result = capture_analysis.analyze_file(
                path, wt=getattr(self, "_capture_wt", 80.0))
            self.result_queue.put(("analysis", result))
        except Exception as e:
            self.result_queue.put(("analysis_error", "结果分析失败：%s" % e))

    def _poll_results(self):
        """常驻轮询：分析结果独立于采集轮询，采集结束后也能送达界面"""
        try:
            while True:
                kind, payload = self.result_queue.get_nowait()
                if kind == "analysis":
                    self._show_analysis(payload)
                elif kind == "analysis_error":
                    self.lbl_status.config(text=payload)
        except queue.Empty:
            pass
        except Exception:
            pass
        try:
            self.root.after(300, self._poll_results)
        except tk.TclError:
            pass

    def _on_begin(self, begin_t):
        """收到 # BEGIN：停掉倒计时，开始按本次设定的时长计时显示"""
        self._cancel_countdown()
        self.lbl_count.config(text="")
        self._t_begin = begin_t if begin_t is not None else time.time()
        self.lbl_status.config(text="采集中 0.0 / %d.0 s" % self._capture_s)

        # 有线模式默认接测试平台 BLE；WT 模式只有勾选“同时接收”才接
        if ((self.var_mode.get() == "wired") or
            (self.var_mode.get() == "wt" and getattr(self, "_wt_ble_merge", False))) \
           and (self.ble_manager is not None):
            self.ble_manager.test_start()
            self._ble_started = self.ble_manager.connected

    def _on_eof(self, text):
        self._eof_received = True
        self._board_aborted = ("aborted" in text)
        self._cancel_countdown()
        self.lbl_count.config(text="")
        if self._board_aborted:
            self.lbl_status.config(text="下位机已中止，正在保存…")
        else:
            self.lbl_status.config(text="数据结束，正在保存…")

    # ------------------------------------------------------------------
    #  采集后对比结果
    # ------------------------------------------------------------------
    def _show_analysis(self, result):
        """弹窗展示对比图（曲线+全部指标都在图里），可保存到原始数据同目录"""
        self._last_analysis = result
        self._result_png = result["png"]
        self._result_raw_path = result["raw_path"]

        photo = None
        try:
            from PIL import Image, ImageTk
            img = Image.open(io.BytesIO(result["png"]))
            w, h = img.size
            max_w = 980
            if w > max_w:
                img = img.resize((max_w, max(1, int(h * max_w / w))),
                                 Image.LANCZOS)
            photo = ImageTk.PhotoImage(img)
        except Exception:
            try:
                photo = tk.PhotoImage(data=base64.b64encode(result["png"]))
            except Exception:
                photo = None

        win = self._result_win
        if win is None or not win.winfo_exists():
            win = tk.Toplevel(self.root)
            win.title("按压质量对比（参考平台 vs IMU）")
            self._result_win = win
            self._result_img = ttk.Label(win)
            self._result_img.pack(padx=8, pady=8)
            row = ttk.Frame(win)
            row.pack(fill="x", padx=8, pady=(0, 8))
            ttk.Button(row, text="保存图片", width=12,
                       command=self._save_analysis_png).pack(side="left")
            ttk.Button(row, text="关闭", width=8,
                       command=win.destroy).pack(side="left", padx=8)
            self._result_save_lbl = ttk.Label(row, text="")
            self._result_save_lbl.pack(side="left", padx=12)
        if photo is not None:
            self._result_photo = photo      # 保持引用，防止被 GC
            self._result_img.config(image=photo)
        self._result_save_lbl.config(
            text="未保存（点“保存图片”存到原始数据同目录）")
        if self._final_status:
            self.lbl_status.config(
                text=self._final_status + self._summary_text())
        win.deiconify()
        win.lift()

    def _save_analysis_png(self):
        if not self._result_png or not self._result_raw_path:
            return
        stem = os.path.splitext(self._result_raw_path)[0]
        out = _unique_path(stem + "_对比.png")
        try:
            with open(out, "wb") as f:
                f.write(self._result_png)
        except Exception as e:
            messagebox.showerror("保存失败", str(e))
            return
        self._result_save_lbl.config(text="已保存：%s" % out)

    def _summary_text(self):
        r = self._last_analysis
        if not r:
            return ""
        m = r["imu"]
        if not m["count"]:
            return "  IMU：未检出有效拍"
        s = "  IMU：%d拍 %.0fcpm %.1fmm 合格%.0f%%" % (
            m["count"], m["rate"], m["depth"], m["pass"])
        return s

    # ------------------------------------------------------------------
    #  采集线程
    # ------------------------------------------------------------------
    def _start(self):
        if self.running or (self.thread is not None and self.thread.is_alive()):
            messagebox.showwarning("提示", "采集正在进行中，请先停止或等待本次结束。")
            return

        # 体重必填门槛：没输入就取消本次测量并语音提示
        wt_text = self.var_weight.get().strip()
        if not wt_text:
            self.lbl_status.config(
                text="未输入体重：本次测量已取消，请输入体重后再开始")
            threading.Thread(target=self.speaker.speak,
                             args=("请输入体重",), daemon=True).start()
            return
        try:
            wt = float(wt_text)
        except ValueError:
            messagebox.showwarning("提示", "体重必须是数字（kg）。")
            return
        if not (30.0 <= wt <= 150.0):
            messagebox.showwarning("提示", "体重必须在 30~150 kg 之间。")
            return
        self._capture_wt = wt

        wt_mode = (self.var_mode.get() == "wt")
        wt_ble = wt_mode and (not self.var_wt_com.get())

        if (serial is None) and (not wt_ble):
            return

        if wt_ble:
            if (self.wt_ble_manager is None) or (not self.wt_ble_manager.connected):
                messagebox.showwarning(
                    "WT BLE", "请先在“WT9011DCL 蓝牙”里扫描并连接设备，\n"
                              "或者勾选“改用蓝牙串口 COM”。")
                return
            port = ""
            baud = 0
        else:
            port = self.cmb_port.get().strip()
            if not port:
                messagebox.showwarning("提示", "请先选择串口。")
                return

            try:
                baud = int(self.cmb_baud.get())
            except ValueError:
                messagebox.showwarning("提示", "波特率必须是数字。")
                return

        try:
            capture_s = int(self.var_capture.get())
        except ValueError:
            messagebox.showwarning("提示", "采集时长必须是整数秒。")
            return

        if (capture_s < MIN_CAPTURE_S) or (capture_s > MAX_CAPTURE_S):
            messagebox.showwarning(
                "提示",
                "采集时长必须在 %d~%d 秒之间。" % (MIN_CAPTURE_S, MAX_CAPTURE_S))
            return

        self._capture_s = capture_s

        path = self.var_path.get().strip()
        if not path:
            messagebox.showwarning("提示", "请选择保存位置。")
            return

        # 连续采集时不覆盖上一次的文件
        path = _unique_path(path)
        self.var_path.set(path)

        # 先试一下文件能否创建，然后立刻关闭（线程里收到 BEGIN 后会重新打开）
        try:
            with open(path, "w", encoding="utf-8"):
                pass
        except Exception as e:
            messagebox.showerror("无法创建文件", str(e))
            return

        self.stat_lines = 0
        self.stat_bytes = 0
        self.stat_start = time.time()
        self.stat_error = ""
        self.stat_adc_cv = -1
        self.stat_adc_raw = -1
        self.stat_bt_pd = -1.0
        self.stat_bt_blow = -1
        self.running = True
        self._ble_started = False
        self._wt_ble_merge = bool(wt_mode and self.var_wt_ble.get())

        self._count_left = COUNTDOWN_S
        self._t_begin = None
        self._eof_received = False
        self._board_aborted = False
        self._stopped_by_user = False
        self._saved_path = path
        self._last_analysis = None
        self._final_status = ""

        self.btn_start.config(state="disabled")
        self.btn_stop.config(state="normal")
        self.cmb_port.config(state="disabled")
        self.cmb_baud.config(state="disabled")
        self.btn_browse.config(state="disabled")
        self.spn_capture.config(state="disabled")
        self.ent_weight.config(state="disabled")
        self.lbl_count.config(text="")
        if wt_ble:
            self.lbl_status.config(text="正在通过 WT BLE 采集…")
        elif wt_mode:
            self.lbl_status.config(text="正在打开蓝牙串口…")
        else:
            self.lbl_status.config(text="正在等待下位机就绪…")

        self.txt.configure(state="normal")
        self.txt.delete("1.0", "end")
        self.txt.configure(state="disabled")

        keep_comment = self.var_keep_comment.get()

        if wt_ble:
            target = self._wt_ble_worker
            args = (path, capture_s)
        elif wt_mode:
            target = self._wt_worker
            args = (port, baud, path, keep_comment, capture_s)
        else:
            target = self._worker
            args = (port, baud, path, keep_comment, capture_s)

        self.thread = threading.Thread(target=target, args=args, daemon=True)
        self.thread.start()

        self.root.after(200, self._poll)

    def _wt_ble_worker(self, path, capture_s):
        """WT9011DCL 软件内 BLE：从 wt_data_queue 读原始通知字节"""
        f = None
        normal_end = False
        parser = WT9011Parser()
        acc = None
        gyr = None
        acc_t = 0.0
        gyr_t = 0.0
        preview_buf = []
        merge_ble = bool(getattr(self, "_wt_ble_merge", False))
        pending = []

        self.stat_lines = 0
        self.stat_bytes = 0
        self.stat_error = ""
        self.stat_adc_cv = -1
        self.stat_adc_raw = -1
        self.stat_bt_pd = -1.0
        self.stat_bt_blow = -1

        def emit(kind, payload=None):
            self.ui_queue.put((kind, payload))

        def write_line(line):
            f.write(line + "\n")
            self.stat_lines += 1
            if (self.stat_lines % 50) == 0:
                f.flush()
            preview_buf.append(line)
            if len(preview_buf) >= 20:
                emit("preview", "\n".join(preview_buf))
                del preview_buf[:]

        def flush_pending(force=False):
            if f is None:
                return
            now = time.monotonic()
            while pending:
                row_t, base = pending[0]
                if (not force) and ((now - row_t) < BLE_MERGE_DELAY_S):
                    break
                pending.pop(0)
                pd = -1.0
                blow = -1
                if self.ble_store is not None:
                    pd, blow = self.ble_store.sample_at(row_t)
                self.stat_bt_pd = pd
                self.stat_bt_blow = blow
                write_line("%s,%.1f,%d" % (base, pd, blow))

        t0 = time.monotonic()
        try:
            # 丢掉连接阶段缓存的旧数据
            while True:
                try:
                    self.wt_data_queue.get_nowait()
                except queue.Empty:
                    break

            f = open(path, "w", encoding="utf-8", newline="")
            f.write("# WT9011DCL raw capture（软件内 BLE）\n")
            f.write("# link=BLE GATT notify\n")
            f.write("# code=arrival-ts pid=%d tid=%d\n" % (
                os.getpid(), threading.get_ident()))
            f.write("# start=%s\n" %
                    datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
            f.write("# capture=%ds\n" % capture_s)
            f.write("# protocol: 0x55 0x51/0x52 or 0x55 0x61\n")
            f.write("# t_ms: host arrival time of each packet\n")
            f.write("# acc raw: int16 LSB; default +-16g -> g = raw/32768*16\n")
            f.write("# gyro raw: int16 LSB; default +-2000dps -> dps = raw/32768*2000\n")
            f.write("# temp raw: int16; 0x61 packet reports -1\n")
            if merge_ble:
                f.write("# format: t_ms,ax,ay,az,gx,gy,gz,temp,bt_pd_mm,bt_blow_ml\n")
            else:
                f.write("# format: t_ms,ax,ay,az,gx,gy,gz,temp\n")

            # 语音准备：请准备 → 5 s → 开始按压（说完才开始计时）
            if not self._voice_prepare(emit):
                return
            # 丢掉准备阶段缓存的旧数据
            while True:
                try:
                    self.wt_data_queue.get_nowait()
                except queue.Empty:
                    break
            t0 = time.monotonic()

            emit("begin", time.time())

            while self.running and ((time.monotonic() - t0) < capture_s):
                try:
                    raw = self.wt_data_queue.get(timeout=0.1)
                except queue.Empty:
                    raw = b""

                if raw:
                    self.stat_bytes += len(raw)

                # 收到一个包就用当前主机时间写，不再按 10 ms 反推批次时间。
                # 同一通知里多个包的时间戳可能相同，但绝不会倒退。
                for pkt in parser.feed(raw):
                    now = time.monotonic()

                    if pkt["type"] == 0x61:
                        base = "%d,%d,%d,%d,%d,%d,%d,%d" % (
                            max(0, int((now - t0) * 1000.0)),
                            pkt["ax"], pkt["ay"], pkt["az"],
                            pkt["gx"], pkt["gy"], pkt["gz"], -1)
                        if merge_ble:
                            pending.append((now, base))
                        else:
                            write_line(base)
                        continue

                    if pkt["type"] == 0x51:
                        acc = pkt
                        acc_t = now
                    elif pkt["type"] == 0x52:
                        gyr = pkt
                        gyr_t = now

                    if (acc is not None) and (gyr is not None) and \
                       (abs(acc_t - gyr_t) <= 0.25):
                        base = "%d,%d,%d,%d,%d,%d,%d,%d" % (
                            max(0, int((now - t0) * 1000.0)),
                            acc["ax"], acc["ay"], acc["az"],
                            gyr["gx"], gyr["gy"], gyr["gz"], gyr["temp"])
                        if merge_ble:
                            pending.append((now, base))
                        else:
                            write_line(base)
                        acc = None
                        gyr = None

                if merge_ble:
                    flush_pending()

                if (self.wt_ble_manager is not None) and \
                   (not self.wt_ble_manager.connected):
                    self.stat_error = "WT BLE 连接已断开"
                    break

            normal_end = self.running and (not self.stat_error)

        except Exception as e:
            self.stat_error = "WT BLE 采集异常：%s" % e

        finally:
            if merge_ble:
                try:
                    flush_pending(force=True)
                except Exception:
                    pass
            if preview_buf:
                emit("preview", "\n".join(preview_buf))

            elapsed = int(time.monotonic() - t0)
            if f is not None:
                eof = "# EOF elapsed=%d samples=%d%s" % (
                    elapsed, self.stat_lines, "" if normal_end else " aborted")
                try:
                    f.write(eof + "\n")
                    f.flush()
                    f.close()
                except Exception:
                    pass
                emit("eof", eof)
            if normal_end and f is not None:
                self._announce_end_and_analyze(emit, path)
            self.running = False

    def _wt_worker(self, port, baud, path, keep_comment, capture_s):
        """WT9011DCL 蓝牙串口：连续读 0x51/0x52，配对后写 8 列原始数据"""
        ser = None
        f = None
        normal_end = False
        parser = WT9011Parser()
        acc = None
        gyr = None
        acc_t = 0.0
        gyr_t = 0.0
        preview_buf = []
        merge_ble = bool(getattr(self, "_wt_ble_merge", False))
        pending = []

        self.stat_lines = 0
        self.stat_bytes = 0
        self.stat_error = ""
        self.stat_adc_cv = -1
        self.stat_adc_raw = -1
        self.stat_bt_pd = -1.0
        self.stat_bt_blow = -1

        def emit(kind, payload=None):
            self.ui_queue.put((kind, payload))

        def write_line(line):
            f.write(line + "\n")
            self.stat_lines += 1
            if (self.stat_lines % 50) == 0:
                f.flush()
            preview_buf.append(line)
            if len(preview_buf) >= 20:
                emit("preview", "\n".join(preview_buf))
                del preview_buf[:]

        def flush_pending(force=False):
            if f is None:
                return
            now = time.monotonic()
            while pending:
                row_t, base = pending[0]
                if (not force) and ((now - row_t) < BLE_MERGE_DELAY_S):
                    break
                pending.pop(0)
                pd = -1.0
                blow = -1
                if self.ble_store is not None:
                    pd, blow = self.ble_store.sample_at(row_t)
                self.stat_bt_pd = pd
                self.stat_bt_blow = blow
                write_line("%s,%.1f,%d" % (base, pd, blow))

        t0 = time.monotonic()
        try:
            ser = serial.Serial(port, baud, timeout=0.1)
            try:
                ser.reset_input_buffer()
            except AttributeError:
                ser.flushInput()

            f = open(path, "w", encoding="utf-8", newline="")
            f.write("# WT9011DCL raw capture（蓝牙串口）\n")
            f.write("# code=arrival-ts pid=%d tid=%d\n" % (
                os.getpid(), threading.get_ident()))
            f.write("# port=%s baud=%d\n" % (port, baud))
            f.write("# start=%s\n" %
                    datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
            f.write("# capture=%ds\n" % capture_s)
            f.write("# protocol: 0x55 0x51 acc / 0x55 0x52 gyro, sum & 0xFF\n")
            f.write("# t_ms: host arrival time of each packet\n")
            f.write("# acc raw: int16 LSB; default +-16g -> g = raw/32768*16\n")
            f.write("# gyro raw: int16 LSB; default +-2000dps -> dps = raw/32768*2000\n")
            f.write("# temp raw: int16 (see WT9011DCL datasheet)\n")
            if merge_ble:
                f.write("# format: t_ms,ax,ay,az,gx,gy,gz,temp,bt_pd_mm,bt_blow_ml\n")
                f.write("# bt_pd_mm/bt_blow_ml from test-platform BLE, interpolated to WT row time\n")
            else:
                f.write("# format: t_ms,ax,ay,az,gx,gy,gz,temp\n")

            # 语音准备：请准备 → 5 s → 开始按压（说完才开始计时）
            if not self._voice_prepare(emit):
                return
            try:
                ser.reset_input_buffer()
            except AttributeError:
                ser.flushInput()
            t0 = time.monotonic()

            emit("begin", time.time())

            while self.running and ((time.monotonic() - t0) < capture_s):
                raw = ser.read(128)
                if raw:
                    self.stat_bytes += len(raw)

                # 每个包收到时用当前主机时间，不做 10 ms 反推
                for pkt in parser.feed(raw):
                    now = time.monotonic()
                    if pkt["type"] == 0x51:
                        acc = pkt
                        acc_t = now
                    elif pkt["type"] == 0x52:
                        gyr = pkt
                        gyr_t = now

                    if (acc is not None) and (gyr is not None) and \
                       (abs(acc_t - gyr_t) <= 0.25):
                        t_ms = max(0, int((now - t0) * 1000.0))
                        base = "%d,%d,%d,%d,%d,%d,%d,%d" % (
                            t_ms,
                            acc["ax"], acc["ay"], acc["az"],
                            gyr["gx"], gyr["gy"], gyr["gz"],
                            gyr["temp"])

                        if merge_ble:
                            pending.append((now, base))
                        else:
                            write_line(base)

                        acc = None
                        gyr = None

                if merge_ble:
                    flush_pending()

            normal_end = self.running

        except Exception as e:
            self.stat_error = "WT9011 采集异常：%s" % e

        finally:
            if merge_ble:
                try:
                    flush_pending(force=True)
                except Exception:
                    pass
            if preview_buf:
                emit("preview", "\n".join(preview_buf))

            elapsed = int(time.monotonic() - t0)
            if f is not None:
                eof = "# EOF elapsed=%d samples=%d%s" % (
                    elapsed, self.stat_lines, "" if normal_end else " aborted")
                try:
                    f.write(eof + "\n")
                    f.flush()
                    f.close()
                except Exception:
                    pass
                emit("eof", eof)
            elif not self.stat_error:
                self.stat_error = "无法打开蓝牙串口：%s" % port

            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass

            if normal_end and f is not None:
                self._announce_end_and_analyze(emit, path)

            self.running = False

    def _worker(self, port, baud, path, keep_comment, capture_s):
        ser = None
        f = None
        acked = False
        started = False
        normal_end = False
        begin_t = None
        opened = False
        preview_buf = []
        boot_logs = []
        pending = []

        self.stat_lines = 0
        self.stat_bytes = 0
        self.stat_error = ""
        self.stat_adc_cv = -1
        self.stat_adc_raw = -1
        self.stat_bt_pd = -1.0
        self.stat_bt_blow = -1

        def emit(kind, payload=None):
            self.ui_queue.put((kind, payload))

        def flush_pending(force=False):
            """把延迟队列里的行写盘；延迟是为了等后面的 BLE 包到达后插值"""
            if f is None:
                return
            now = time.monotonic()
            while pending:
                row_t, row_text = pending[0]
                if (not force) and ((now - row_t) < BLE_MERGE_DELAY_S):
                    break
                pending.pop(0)

                bt_pd = -1.0
                bt_blow = -1
                if self.ble_store is not None:
                    bt_pd, bt_blow = self.ble_store.sample_at(row_t)
                self.stat_bt_pd = bt_pd
                self.stat_bt_blow = bt_blow

                out_line = "%s,%.1f,%d" % (row_text, bt_pd, bt_blow)
                f.write(out_line + "\n")
                self.stat_lines += 1
                if (self.stat_lines % 50) == 0:
                    f.flush()

                preview_buf.append(out_line)
                if len(preview_buf) >= 20:
                    emit("preview", "\n".join(preview_buf))
                    del preview_buf[:]

        try:
            if not self.running:
                return

            ser = serial.Serial(port, baud, timeout=0.1)
            try:
                ser.reset_input_buffer()
            except AttributeError:
                # 兼容 pyserial 2.x
                ser.flushInput()

            # ---- 1. 等下位机进入空闲（空闲时每 0.5 s 发一行 # READY）----
            emit("status", "等待下位机 # READY…")
            t_ready = time.time()
            ready = False
            while self.running and (time.time() - t_ready < READY_TIMEOUT):
                raw = ser.readline()
                if not raw:
                    continue
                text = _decode_line(raw)
                if text.startswith("# READY"):
                    ready = True
                    if boot_logs:
                        emit("preview", "\n".join(boot_logs))
                    break
                if text.startswith("#"):
                    boot_logs.append(text)
                    if len(boot_logs) > 40:
                        del boot_logs[0]
                    continue
                if _is_data_line(text):
                    self.stat_error = ("下位机正在发数据：可能是旧固件上电自动采集，\n"
                                       "或上一次采集还没结束。\n"
                                       "请烧录新的“命令触发采集”固件，或等本次结束/按复位键。")
                    return

            if not ready:
                if self.running:
                    self.stat_error = ("下位机无响应：%.0f s 内没有收到 # READY。\n"
                                       "请检查串口、波特率，或按一下板子复位键；\n"
                                       "若刚发过开始命令，请等本次采集结束后再试。"
                                       % READY_TIMEOUT)
                return

            # ---- 2. 语音准备：请准备 → 5 s → 开始按压（说完才发命令）----
            if not self._voice_prepare(emit):
                return

            # ---- 3. 先设采集时长，再发开始命令 ----
            emit("status", "下位机已就绪，发送采集时长 %d s 和开始命令…" % capture_s)
            ser.write(("T%d\n" % capture_s).encode())
            ser.write(CMD_START)
            ser.flush()
            started = True

            # ---- 4. 等 # ACK ----
            t_ack = time.time()
            while self.running and (time.time() - t_ack < ACK_TIMEOUT):
                raw = ser.readline()
                if not raw:
                    continue
                if _decode_line(raw).startswith("# ACK"):
                    acked = True
                    break

            if not acked:
                if self.running:
                    self.stat_error = ("下位机没有应答（未收到 # ACK）。\n"
                                       "请确认烧录的是“命令触发采集”固件，并复位后重试。")
                return

            emit("ack")

            # ---- 5. 等 # BEGIN，然后边收边存，直到 # EOF ----
            t_ack_done = time.time()
            while self.running:
                raw = ser.readline()
                if not raw:
                    flush_pending()
                    if begin_t is None:
                        if (time.time() - t_ack_done) > START_GUARD_S:
                            self.stat_error = ("下位机已应答，但 %.0f s 内没有开始发数据"
                                               "（没有收到 # BEGIN）。" % START_GUARD_S)
                            break
                    else:
                        stream_timeout = float(capture_s) + STREAM_MARGIN_S
                        if (time.time() - begin_t) > stream_timeout:
                            self.stat_error = ("超过 %.0f s 没有收到 # EOF，已强制停止。"
                                               % stream_timeout)
                            break
                    continue

                text = _decode_line(raw)

                if text.startswith("# BEGIN"):
                    begin_t = time.time()
                    try:
                        f = open(path, "w", encoding="utf-8", newline="")
                    except Exception as e:
                        self.stat_error = "无法创建文件：%s" % e
                        break
                    opened = True
                    f.write("# LSM6DSV raw capture（命令触发）\n")
                    f.write("# port=%s baud=%d\n" % (port, baud))
                    f.write("# start=%s\n" %
                            datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
                    f.write("# prep=%ds capture=%ds\n" % (COUNTDOWN_S, capture_s))
                    f.write("# ODR=120Hz  FS_XL=+-4g  FS_G=+-500dps\n")
                    f.write("# ax,ay,az: 0.122 mg/LSB    gx,gy,gz: 17.5 mdps/LSB\n")
                    f.write("# format: t_ms,ax,ay,az,gx,gy,gz,temp,"
                            "bt_pd_mm,bt_blow_ml\n")
                    f.write("# single IMU; bt_pd_mm: Bluetooth PD, mm; "
                            "bt_blow_ml: Bluetooth blow, ml; -1 = no data\n")
                    if boot_logs:
                        f.write("# --- MCU boot log ---\n")
                        for line in boot_logs:
                            f.write(line + "\n")
                    emit("begin", begin_t)
                    continue

                if text.startswith("# EOF"):
                    flush_pending(force=True)
                    if f is not None:
                        f.write(text + "\n")
                        f.flush()
                    normal_end = True
                    emit("eof", text)
                    break

                # 保险：采集中收到 # READY 说明板子已回空闲（采集实际已结束），
                # 只是 # EOF 在 USB 上丢了 —— 按正常结束收尾，不再等超时
                if text.startswith("# READY") and (begin_t is not None):
                    flush_pending(force=True)
                    if not self._stopped_by_user:
                        normal_end = True
                        eof_text = ("# EOF (lost, inferred from READY) samples=%d"
                                    % self.stat_lines)
                        if f is not None:
                            f.write(eof_text + "\n")
                            f.flush()
                        emit("eof", eof_text)
                    break

                # BEGIN 之前的启动信息、READY 心跳不写文件
                if f is None:
                    continue

                self.stat_bytes += len(raw)

                if text.startswith("#"):
                    if keep_comment:
                        flush_pending(force=True)
                        f.write(text + "\n")
                    continue

                if not _is_data_line(text):
                    continue

                # 先入延迟队列，等 BLE 包到达后再按行时间插值
                pending.append((time.monotonic(), text))
                flush_pending()

        except Exception as e:
            self.stat_error = "采集线程异常：%s" % e

        finally:
            if f is not None:
                try:
                    flush_pending(force=True)
                except Exception:
                    pass
            if preview_buf:
                emit("preview", "\n".join(preview_buf))

            abort_eof = False

            # 用户点了“停止”或线程异常：通知下位机中止，别让它继续发 40 s
            # （只要发过 S 就发 X：即使 ACK 没读到，也可能正好在倒计时里）
            if (not normal_end) and started and (ser is not None):
                try:
                    ser.write(CMD_STOP)
                    ser.flush()

                    # 等它回 # EOF（采集途中）或 # READY（倒计时途中），
                    # 这样下次点“开始”时板子一定已经空闲了
                    t_wait = time.time()
                    while (time.time() - t_wait) < 1.0:
                        raw = ser.readline()
                        if not raw:
                            continue
                        text = _decode_line(raw)
                        if text.startswith("# EOF"):
                            abort_eof = True
                            if f is not None:
                                f.write(text + "\n")
                            break
                        if text.startswith("# READY"):
                            break
                except Exception:
                    pass

            if f is not None:
                try:
                    if (not normal_end) and (not abort_eof):
                        f.write("# STOP at %.1f s\n" %
                                ((time.time() - begin_t) if begin_t else 0.0))
                    f.flush()
                    f.close()
                except Exception:
                    pass

            # 倒计时阶段就被中止：不留一个空文件
            if not opened:
                try:
                    if os.path.exists(path) and (os.path.getsize(path) == 0):
                        os.remove(path)
                except Exception:
                    pass

            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass

            # 正常结束：播报“时间到” + 自动分析出对比图
            if normal_end and opened:
                self._announce_end_and_analyze(emit, path)

            self.running = False

    def _stop(self):
        was_running = self.running
        self.running = False

        if was_running:
            self._stopped_by_user = True

        self._cancel_countdown()
        self.lbl_count.config(text="")

        if self.thread is not None:
            self.thread.join(timeout=3.0)
            self.thread = None

        if was_running:
            self.lbl_status.config(text="正在停止…")

    # ------------------------------------------------------------------
    #  界面刷新
    # ------------------------------------------------------------------
    def _poll_ble(self):
        """独立轮询蓝牙状态；不依赖采集线程，所以空闲时也能更新"""
        try:
            while True:
                msg = self.ble_queue.get_nowait()
                if not isinstance(msg, tuple):
                    continue
                kind = msg[0]
                payload = msg[1] if len(msg) > 1 else None

                if kind == "ble_status":
                    self.lbl_ble.config(text=payload)
                elif kind == "ble_devices":
                    self._on_ble_devices(payload)
                elif kind == "ble_connected":
                    self._on_ble_connected(payload)
                elif kind == "wt_status":
                    self.lbl_wt.config(text=payload)
                elif kind == "wt_devices":
                    self._on_wt_devices(payload)
                elif kind == "wt_connected":
                    self._on_wt_connected(payload)
        except queue.Empty:
            pass
        except Exception:
            pass

        try:
            self.root.after(200, self._poll_ble)
        except tk.TclError:
            pass

    def _drain_queue(self):
        while True:
            try:
                msg = self.ui_queue.get_nowait()
            except queue.Empty:
                break

            if isinstance(msg, tuple):
                kind = msg[0]
                payload = msg[1] if len(msg) > 1 else None

                if kind == "preview":
                    self._append_preview(payload)
                elif kind == "status":
                    self.lbl_status.config(text=payload)
                elif kind == "prep":
                    self.lbl_count.config(text="")
                    self.lbl_status.config(text=payload)
                elif kind == "countdown":
                    if payload and payload > 0:
                        self.lbl_count.config(text="%d" % payload)
                        self.lbl_status.config(
                            text="将手轻放在假人上，%d 秒后开始按压…" % payload)
                    else:
                        self.lbl_count.config(text="")
                elif kind == "ack":
                    self.lbl_status.config(text="下位机已应答，开始采集…")
                elif kind == "begin":
                    self._on_begin(payload)
                elif kind == "eof":
                    self._on_eof(payload)
                elif kind == "ble_status":
                    self.lbl_ble.config(text=payload)
                elif kind == "ble_devices":
                    self._on_ble_devices(payload)
                elif kind == "ble_connected":
                    self._on_ble_connected(payload)
                elif kind == "wt_status":
                    self.lbl_wt.config(text=payload)
                elif kind == "wt_devices":
                    self._on_wt_devices(payload)
                elif kind == "wt_connected":
                    self._on_wt_connected(payload)
            else:
                # 兼容旧格式
                self._append_preview(msg)

    def _finish_ui(self):
        """线程结束后恢复按钮、给出最终状态（只调用一次）"""
        self._cancel_countdown()
        self.lbl_count.config(text="")
        self._t_begin = None

        self.btn_start.config(state="normal")
        self.btn_stop.config(state="disabled")
        self.cmb_port.config(state="readonly")
        self.cmb_baud.config(state="normal")
        self.btn_browse.config(state="normal")
        self.spn_capture.config(state="normal")
        self.ent_weight.config(state="normal")

        if self.stat_error:
            self.lbl_status.config(text=self.stat_error.split("\n")[0])
            msg = self.stat_error
            if self.stat_lines and self._saved_path:
                msg += ("\n\n已保存 %d 条数据到：\n%s" %
                        (self.stat_lines, self._saved_path))
            messagebox.showerror("采集失败", msg)
            return

        if self._eof_received:
            if self._board_aborted:
                self.lbl_status.config(
                    text="采集中止：%d 条数据，已保存到 %s" %
                         (self.stat_lines, self._saved_path))
            else:
                self.lbl_status.config(
                    text="采集完成：%d 条数据，已保存到 %s" %
                         (self.stat_lines, self._saved_path))
        elif self._stopped_by_user:
            if self.stat_lines:
                self.lbl_status.config(
                    text="已停止：%d 条数据，已保存到 %s" %
                         (self.stat_lines, self._saved_path))
            else:
                self.lbl_status.config(text="已停止，未采集到数据")
        else:
            self.lbl_status.config(text="采集结束：%d 条数据" % self.stat_lines)

        self._final_status = self.lbl_status.cget("text")

    def _poll(self):
        self._drain_queue()

        if self.running:
            if self._t_begin is not None:
                elapsed = time.time() - self._t_begin
                if elapsed < 0.0:
                    elapsed = 0.0
                if self.stat_adc_raw >= 0:
                    volts = self.stat_adc_raw * 3.3 / 4095.0
                    vtext = "   V=%.3fV raw=%d" % (volts, self.stat_adc_raw)
                elif self.stat_adc_cv >= 0:
                    vtext = "   V=%.2fV" % (self.stat_adc_cv / 100.0)
                else:
                    vtext = ""
                if self.stat_bt_pd >= 0.0:
                    vtext += "   PD=%.1f mm" % self.stat_bt_pd
                if self.stat_bt_blow >= 0:
                    vtext += "   Blow=%d ml" % self.stat_bt_blow
                self.lbl_status.config(
                    text="采集中 %.1f / %d.0 s   %d 行%s" %
                         (min(elapsed, float(self._capture_s)), self._capture_s,
                          self.stat_lines, vtext))
            self.root.after(200, self._poll)
        else:
            self._drain_queue()
            self._finish_ui()


def main():
    # 单实例锁：防止两个窗口/进程同时采集同一个 WT 设备
    _lock_fp = None
    try:
        import msvcrt
        lock_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 ".serial_logger.lock")
        _lock_fp = open(lock_path, "a+")
        _lock_fp.seek(0)
        msvcrt.locking(_lock_fp.fileno(), msvcrt.LK_NBLCK, 1)
    except OSError:
        messagebox.showerror(
            "采集程序已在运行",
            "已经有一个采集窗口在运行。\n\n"
            "请先关闭原来的窗口（或结束多余的 python.exe），再重新打开。\n"
            "两个窗口同时采集会让时间戳交错。")
        return
    except Exception:
        # 非 Windows 或锁文件不可写时不影响主流程
        pass

    root = tk.Tk()
    try:
        # 高 DPI 下字体更清晰（失败也不影响）
        root.tk.call("tk", "scaling", 1.3)
    except Exception:
        pass
    app = LoggerApp(root)

    def on_close():
        app._stop()
        app.speaker.close()
        if app.ble_manager is not None:
            app.ble_manager.close()
        if getattr(app, "wt_ble_manager", None) is not None:
            app.wt_ble_manager.close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.mainloop()


if __name__ == "__main__":
    main()
