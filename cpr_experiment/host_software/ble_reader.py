# -*- coding: utf-8 -*-
"""
蓝牙（BLE UART）读取与数据缓存

协议（蓝牙接口协议 v2.4.0）：
    Service UUID : 6e400001-b5a3-f393-e0a9-e50e24dcca9e
    RX  (写)     : 6e400002-b5a3-f393-e0a9-e50e24dcca9e
    TX  (通知)   : 6e400003-b5a3-f393-e0a9-e50e24dcca9e

    设备 -> 上位机：
        <PD=pd1,pd2,...pdn|XY>   两次上报之间的 n 个按压深度，单位 mm
        <Blow=value|XY>          一次吹气强度，单位 ml
    上位机 -> 设备：
        <TestStart> / <TestStop>

蓝牙上报约 20 Hz，主采集约 120 Hz。这里把每个 PD 包内的 n 个值按
“上次上报到本次上报”的时间均匀展开，形成一条时间序列；主采集每来一行
数据时，按主机时间做线性插值/保持，得到该时刻的 PD 值。这样不是简单
“取最新值”，频率不同也不会错位太多。
"""

import time
import bisect
import threading

# ---------------------------------------------------------------------------
# 协议常量
# ---------------------------------------------------------------------------
BLE_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
BLE_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
BLE_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

BLE_NOMINAL_INTERVAL = 0.05   # 20 Hz 上报的标称间隔
BLE_PD_STALE_S = 0.50         # 超过这个时间没有新 PD，就认为蓝牙数据无效
BLE_BLOW_STALE_S = 5.0        # 吹气值保持时间
BLE_MAX_SAMPLES = 6000        # 缓存上限（约 100 Hz × 60 s）

# ---------------------------------------------------------------------------
# 依赖检查：bleak
# ---------------------------------------------------------------------------
try:
    import asyncio
    from bleak import BleakScanner, BleakClient
    BLE_AVAILABLE = True
    BLE_IMPORT_ERROR = ""
except Exception as e:       # ImportError 或 Windows 上的 WinRT 相关错误
    asyncio = None
    BleakScanner = None
    BleakClient = None
    BLE_AVAILABLE = False
    BLE_IMPORT_ERROR = str(e)


class BleDataStore(object):
    """线程安全的蓝牙数据缓存 + 时间对齐"""

    def __init__(self):
        self.lock = threading.Lock()
        self.pd_t = []
        self.pd_v = []
        self.blow_t = []
        self.blow_v = []
        self.last_pd_time = None
        self.packets = 0
        self.bad_checksum = 0
        self.last_status = ""

    def clear(self):
        with self.lock:
            self.pd_t = []
            self.pd_v = []
            self.blow_t = []
            self.blow_v = []
            self.last_pd_time = None
            self.packets = 0
            self.bad_checksum = 0
            self.last_status = ""

    def add_pd(self, values, now):
        """把一次 <PD=...> 里的 n 个值按时间展开"""
        values = [float(v) for v in values if v is not None]
        if not values:
            return

        with self.lock:
            n = len(values)

            if self.last_pd_time is None or (now - self.last_pd_time) > 0.30:
                # 第一包或间隔太大：按标称 20 Hz 把这一包铺在最近 50 ms 内
                start = now - BLE_NOMINAL_INTERVAL
            else:
                start = self.last_pd_time

            if now <= start:
                start = now - BLE_NOMINAL_INTERVAL

            dt = (now - start) / float(n)
            for i, v in enumerate(values):
                self.pd_t.append(start + dt * (i + 1))
                self.pd_v.append(v)

            self.last_pd_time = now
            self.packets += 1

            if len(self.pd_t) > BLE_MAX_SAMPLES:
                cut = len(self.pd_t) - BLE_MAX_SAMPLES
                del self.pd_t[:cut]
                del self.pd_v[:cut]

    def add_blow(self, value, now):
        with self.lock:
            self.blow_t.append(now)
            self.blow_v.append(int(round(value)))
            if len(self.blow_t) > 500:
                del self.blow_t[:100]
                del self.blow_v[:100]

    def sample_at(self, t):
        """返回 (pd_mm, blow_ml)；没有有效数据返回 (-1.0, -1)"""
        with self.lock:
            pd = -1.0
            if self.pd_t:
                i = bisect.bisect_left(self.pd_t, t)
                if i <= 0:
                    if (t >= self.pd_t[0]) and ((t - self.pd_t[0]) <= BLE_PD_STALE_S):
                        pd = self.pd_v[0]
                elif i >= len(self.pd_t):
                    if (t - self.pd_t[-1]) <= BLE_PD_STALE_S:
                        pd = self.pd_v[-1]
                else:
                    t0, t1 = self.pd_t[i - 1], self.pd_t[i]
                    if (t1 - t0) <= 0.30 and (t1 - t0) > 1e-6:
                        a = (t - t0) / (t1 - t0)
                        pd = self.pd_v[i - 1] * (1.0 - a) + self.pd_v[i] * a
                    else:
                        if (t - t0) <= BLE_PD_STALE_S:
                            pd = self.pd_v[i - 1]

            blow = -1
            if self.blow_t:
                j = bisect.bisect_right(self.blow_t, t) - 1
                if j >= 0 and (t - self.blow_t[j]) <= BLE_BLOW_STALE_S:
                    blow = self.blow_v[j]

            return pd, blow

    def latest(self):
        """UI 显示用：最近一次 PD / Blow"""
        with self.lock:
            pd = self.pd_v[-1] if self.pd_v else -1.0
            blow = self.blow_v[-1] if self.blow_v else -1
            return pd, blow


class BleProtocolParser(object):
    """把 BLE 通知里的 ASCII 流拆成 <...> 消息"""

    def __init__(self, store):
        self.store = store
        self.buf = ""
        self.last_error = ""

    def feed(self, data, now=None):
        if now is None:
            now = time.monotonic()
        try:
            text = data.decode("ascii", errors="ignore")
        except Exception:
            return

        self.buf += text
        if len(self.buf) > 512:
            self.buf = self.buf[-512:]

        while True:
            s = self.buf.find("<")
            e = self.buf.find(">", s + 1) if s >= 0 else -1
            if (s < 0) or (e < 0):
                break

            msg = self.buf[s + 1:e]
            self.buf = self.buf[e + 1:]
            self._handle(msg, now)

    def _checksum_ok(self, body, chk):
        """协议只说是“校验和的 ASCII 码”，这里兼容 sum/XOR，仅做统计"""
        if not chk or len(chk) != 2:
            return None
        try:
            want = int(chk, 16)
        except ValueError:
            return None

        s = 0
        x = 0
        for c in body:
            v = ord(c)
            s = (s + v) & 0xFF
            x ^= v
        return (want == s) or (want == x)

    def _handle(self, msg, now):
        body = msg
        chk = ""

        if "|" in msg:
            body, chk = msg.rsplit("|", 1)
            body = body.strip()
            chk = chk.strip()

        ok = self._checksum_ok(body, chk)
        if ok is False:
            self.store.bad_checksum += 1
            # 校验不通过也继续解析：不同固件版本可能用不同校验算法

        if body.startswith("PD="):
            raw = body[3:].split(",")
            vals = []
            for item in raw:
                item = item.strip()
                if not item:
                    continue
                try:
                    vals.append(float(item))
                except ValueError:
                    pass
            if vals:
                self.store.add_pd(vals, now)
            else:
                self.last_error = "PD 解析失败: " + body

        elif body.startswith("Blow="):
            try:
                value = float(body[5:].strip())
                self.store.add_blow(value, now)
            except ValueError:
                self.last_error = "Blow 解析失败: " + body

        elif body.startswith("Erno="):
            self.store.last_status = body
            self.last_error = body

        elif body.startswith("Battery=") or body == "OK":
            self.store.last_status = body

        else:
            self.store.last_status = body[:32]


class BleManager(object):
    """在后台线程里跑 asyncio + bleak，UI 线程只通过队列收状态"""

    def __init__(self, store, ui_queue):
        self.store = store
        self.ui_queue = ui_queue
        self.parser = BleProtocolParser(store)
        self.loop = None
        self.thread = None
        self.client = None
        self.connected = False
        self.scanning = False
        self._devices = []
        self._loop_ready = threading.Event()
        self._address = None
        self._auto_reconnect = True
        self._manual_disconnect = False
        self._reconnect_task = None
        self._keepalive_task = None
        self._keepalive_run = False
        self._test_running = False

        if BLE_AVAILABLE:
            self.thread = threading.Thread(target=self._run_loop, daemon=True)
            self.thread.start()
            # 等后台 asyncio loop 起来，避免第一次 scan 时 loop 还是 None
            self._loop_ready.wait(1.5)

    def _post(self, kind, payload=None):
        self.ui_queue.put((kind, payload))

    def _run_loop(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self._loop_ready.set()
        self.loop.run_forever()

    def _submit(self, coro):
        if (not BLE_AVAILABLE) or (self.loop is None) or (not self.loop.is_running()):
            try:
                coro.close()
            except Exception:
                pass
            return None
        try:
            return asyncio.run_coroutine_threadsafe(coro, self.loop)
        except Exception as e:
            self._post("ble_status", "蓝牙线程错误: %s" % e)
            return None

    # ------------------------------------------------------------------
    #  扫描 / 连接
    # ------------------------------------------------------------------
    def scan(self):
        if not BLE_AVAILABLE:
            self._post("ble_status", "未安装 bleak，请先 pip install bleak")
            return
        if self.scanning:
            return
        self.scanning = True
        self._post("ble_status", "扫描中（约 10 秒）…")
        self._submit(self._scan())

    async def _scan(self):
        try:
            # return_adv=True 才能拿到广播里的 Service UUID，用来优先识别目标设备
            result = await BleakScanner.discover(timeout=10.0, return_adv=True)
            items = []

            if isinstance(result, dict):
                entries = list(result.values())
            else:
                entries = [(d, None) for d in result]

            for dev, adv in entries:
                uuids = []
                if adv is not None:
                    uuids = [str(u).lower() for u in (adv.service_uuids or [])]

                name = (dev.name or "").strip()
                if (not name) and (adv is not None):
                    name = (adv.local_name or "").strip()

                is_target = BLE_SERVICE_UUID.lower() in uuids
                label = "%s  [%s]" % (name, dev.address) if name else dev.address
                if is_target:
                    label = "★ " + label

                items.append((label, dev.address, is_target))

            # 目标设备（广播里带 6e400001...）排最前
            items.sort(key=lambda x: (0 if x[2] else 1, x[0].lower()))
            self._post("ble_devices", [(x[0], x[1]) for x in items])

            n_target = sum(1 for x in items if x[2])
            if n_target:
                self._post("ble_status", "找到 %d 个设备（★ 为协议匹配设备）" % len(items))
            else:
                self._post("ble_status", "找到 %d 个设备（未识别到协议 UUID）" % len(items))
        except Exception as e:
            self._post("ble_status", "扫描失败: %s" % e)
        finally:
            self.scanning = False

    def connect(self, address):
        if not BLE_AVAILABLE:
            self._post("ble_status", "未安装 bleak，请先 pip install bleak")
            return
        self._address = address
        self._manual_disconnect = False
        self._auto_reconnect = True
        self._post("ble_status", "连接中…")
        self._submit(self._connect(address))

    async def _connect(self, address):
        self._address = address
        try:
            if self.client is not None and self.client.is_connected:
                # 已经连着就不重复断/连，避免把稳定连接打断
                self.connected = True
                self._post("ble_connected", address)
                self._post("ble_status", "已连接: %s" % address)
                self._start_keepalive()
                self.test_start()
                return

            self.client = BleakClient(address, disconnected_callback=self._on_disconnect)
            await self.client.connect()
            await self.client.start_notify(BLE_TX_UUID, self._on_notify)
            self.connected = True
            self._manual_disconnect = False
            self._test_running = False
            self._post("ble_connected", address)
            self._post("ble_status", "已连接: %s" % address)
            self._start_keepalive()

            # 连上就让它一直采，别等到点“开始采集”才 TestStart
            await asyncio.sleep(0.2)
            if not self._test_running:
                await self._write_async(b"<TestStart>")
                self._test_running = True
        except Exception as e:
            self.connected = False
            self._post("ble_status", "连接失败: %s" % e)
            self._schedule_reconnect()

    def disconnect(self):
        self._manual_disconnect = True
        self._auto_reconnect = False
        self._keepalive_run = False
        self._submit(self._disconnect())

    async def _disconnect(self):
        try:
            if self.client is not None:
                if self.client.is_connected:
                    await self.client.stop_notify(BLE_TX_UUID)
                await self.client.disconnect()
        except Exception:
            pass
        finally:
            self.connected = False
            self.client = None
            self._keepalive_run = False
            self._test_running = False
            self._post("ble_connected", None)
            self._post("ble_status", "已断开")

    def _on_disconnect(self, client):
        self.connected = False
        self._keepalive_run = False
        self._test_running = False
        self._post("ble_connected", None)
        self._post("ble_status", "蓝牙已断开")
        self._schedule_reconnect()

    def _schedule_reconnect(self):
        if (not self._auto_reconnect) or self._manual_disconnect or (not self._address):
            return
        if self._reconnect_task is not None and (not self._reconnect_task.done()):
            return
        self._reconnect_task = self._submit(self._reconnect_loop())

    async def _reconnect_loop(self):
        delay = 2
        while (not self.connected) and self._auto_reconnect and (not self._manual_disconnect):
            self._post("ble_status", "已断开，%d 秒后自动重连…" % delay)
            await asyncio.sleep(delay)
            if self.connected or self._manual_disconnect or (not self._auto_reconnect):
                break
            if self._address:
                await self._connect(self._address)
            if self.connected:
                break
            delay = min(delay * 2, 10)
        self._reconnect_task = None

    def _start_keepalive(self):
        self._keepalive_run = True
        if (self._keepalive_task is None) or self._keepalive_task.done():
            self._keepalive_task = self._submit(self._keepalive_loop())

    async def _keepalive_loop(self):
        # 定时发一个协议内的无害查询，防止 BLE 因空闲被系统/设备断开
        while self._keepalive_run and self.connected:
            await asyncio.sleep(5.0)
            if (not self._keepalive_run) or (not self.connected):
                break
            try:
                await self.client.write_gatt_char(BLE_RX_UUID, b"<Battery?>", response=False)
            except Exception:
                self._on_disconnect(self.client)
                break

    def _on_notify(self, sender, data):
        try:
            self.parser.feed(bytes(data), time.monotonic())
        except Exception as e:
            self._post("ble_status", "解析通知失败: %s" % e)

    # ------------------------------------------------------------------
    #  测试命令
    # ------------------------------------------------------------------
    def _write(self, payload):
        if (not self.connected) or (self.client is None):
            return
        self._submit(self._write_async(payload))

    async def _write_async(self, payload):
        try:
            await self.client.write_gatt_char(BLE_RX_UUID, payload, response=False)
        except Exception:
            try:
                await self.client.write_gatt_char(BLE_RX_UUID, payload, response=True)
            except Exception as e:
                self._post("ble_status", "发送失败: %s" % e)

    def test_start(self):
        if not self.connected:
            return
        if self._test_running:
            return
        self._write(b"<TestStart>")
        self._test_running = True

    def test_stop(self):
        self._test_running = False
        self._write(b"<TestStop>")

    def close(self):
        try:
            self._auto_reconnect = False
            self._manual_disconnect = True
            self._keepalive_run = False
            if BLE_AVAILABLE and self.loop is not None:
                fut = self._submit(self._disconnect())
                if fut is not None:
                    try:
                        fut.result(timeout=1.0)
                    except Exception:
                        pass
                self.loop.call_soon_threadsafe(self.loop.stop)
            if self.thread is not None:
                self.thread.join(timeout=1.5)
        except Exception:
            pass
