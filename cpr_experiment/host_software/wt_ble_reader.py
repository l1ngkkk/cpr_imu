# -*- coding: utf-8 -*-
"""
WT9011DCL 软件内 BLE 直连（通用 GATT 通知）

官方 App 是直接扫描 BLE 设备再连接，不依赖 Windows 先配对成 COM 口。
这里用 bleak 做同样的事：
    - 扫描附近的 BLE 设备；
    - 连接后枚举所有带 notify/indicate 的特征并订阅；
    - 把通知原始字节放进 data_queue，交给 WT9011Parser 解析。

WT9011DCL 的 BLE 服务通常是 FFE0/FFE1（有些固件是别的 UUID），
所以这里不写死 UUID，而是自动找 notify 特征。
"""

import queue
import threading

try:
    import asyncio
    from bleak import BleakScanner, BleakClient
    WT_BLE_AVAILABLE = True
    WT_BLE_IMPORT_ERROR = ""
except Exception as e:
    asyncio = None
    BleakScanner = None
    BleakClient = None
    WT_BLE_AVAILABLE = False
    WT_BLE_IMPORT_ERROR = str(e)


class WTBleManager(object):
    def __init__(self, ui_queue, data_queue):
        self.ui_queue = ui_queue
        self.data_queue = data_queue
        self.loop = None
        self.thread = None
        self.client = None
        self.connected = False
        self.scanning = False
        self.address = None
        self._loop_ready = threading.Event()

        if WT_BLE_AVAILABLE:
            self.thread = threading.Thread(target=self._run_loop, daemon=True)
            self.thread.start()
            self._loop_ready.wait(1.5)

    def _post(self, kind, payload=None):
        self.ui_queue.put((kind, payload))

    def _run_loop(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self._loop_ready.set()
        self.loop.run_forever()

    def _submit(self, coro):
        if (not WT_BLE_AVAILABLE) or (self.loop is None) or (not self.loop.is_running()):
            try:
                coro.close()
            except Exception:
                pass
            return None
        try:
            return asyncio.run_coroutine_threadsafe(coro, self.loop)
        except Exception as e:
            self._post("wt_status", "WT BLE 线程错误: %s" % e)
            return None

    # ------------------------------------------------------------------
    def scan(self):
        if not WT_BLE_AVAILABLE:
            self._post("wt_status", "未安装 bleak，无法扫描 WT BLE")
            return
        if self.scanning:
            return
        self.scanning = True
        self._post("wt_status", "扫描 WT BLE（约 8 秒）…")
        self._submit(self._scan())

    async def _scan(self):
        try:
            result = await BleakScanner.discover(timeout=8.0, return_adv=True)
            items = []
            if isinstance(result, dict):
                entries = list(result.values())
            else:
                entries = [(d, None) for d in result]

            for dev, adv in entries:
                name = (dev.name or "").strip()
                if (not name) and (adv is not None):
                    name = (adv.local_name or "").strip()
                upper = name.upper()
                is_wt = any(k in upper for k in ("WT", "WIT", "9011", "BT50", "BLE"))
                label = "%s  [%s]" % (name, dev.address) if name else dev.address
                if is_wt:
                    label = "★ " + label
                items.append((label, dev.address, is_wt))

            items.sort(key=lambda x: (0 if x[2] else 1, x[0].lower()))
            self._post("wt_devices", [(x[0], x[1]) for x in items])
            n_wt = sum(1 for x in items if x[2])
            self._post("wt_status", "找到 %d 个 BLE 设备（★ 为疑似 WT）" % len(items))
            if n_wt == 0:
                self._post("wt_status", "未找到名称含 WT 的设备，请确认 WT9011DCL 已开机")
        except Exception as e:
            self._post("wt_status", "WT BLE 扫描失败: %s" % e)
        finally:
            self.scanning = False

    def connect(self, address):
        if not WT_BLE_AVAILABLE:
            self._post("wt_status", "未安装 bleak，无法连接 WT BLE")
            return
        self._post("wt_status", "连接 WT BLE…")
        self._submit(self._connect(address))

    async def _connect(self, address):
        try:
            if self.client is not None and self.client.is_connected:
                await self.client.disconnect()

            self.client = BleakClient(address, disconnected_callback=self._on_disconnect)
            await self.client.connect()
            self.address = address

            notify_chars = []
            for service in self.client.services:
                for ch in service.characteristics:
                    props = [str(p).lower() for p in ch.properties]
                    if ("notify" in props) or ("indicate" in props):
                        notify_chars.append(ch)

            if not notify_chars:
                raise RuntimeError("没有找到 notify 特征，可能不是 WT9011DCL")

            for ch in notify_chars:
                await self.client.start_notify(ch.uuid, self._on_notify)

            # 部分 WitMotion BLE 固件需要往 FFE4 写 "1" 才开始推数据；
            # 没有这个特征就跳过，不影响其他型号。
            for service in self.client.services:
                for ch in service.characteristics:
                    props = [str(p).lower() for p in ch.properties]
                    if ("ffe4" in str(ch.uuid).lower()) and \
                       (("write" in props) or ("write-without-response" in props)):
                        try:
                            await self.client.write_gatt_char(ch.uuid, b"1",
                                                              response=False)
                        except Exception:
                            pass

            # 清掉连接前可能残留的数据
            try:
                while True:
                    self.data_queue.get_nowait()
            except queue.Empty:
                pass

            self.connected = True
            self._post("wt_connected", address)
            self._post("wt_status", "WT BLE 已连接: %s" % address)
        except Exception as e:
            self.connected = False
            self._post("wt_status", "WT BLE 连接失败: %s" % e)

    def _on_notify(self, sender, data):
        try:
            self.data_queue.put(bytes(data))
        except Exception:
            pass

    def _on_disconnect(self, client):
        self.connected = False
        self._post("wt_connected", None)
        self._post("wt_status", "WT BLE 已断开")

    def disconnect(self):
        self._submit(self._disconnect())

    async def _disconnect(self):
        try:
            if self.client is not None:
                if self.client.is_connected:
                    await self.client.disconnect()
        except Exception:
            pass
        finally:
            self.connected = False
            self.client = None
            self._post("wt_connected", None)
            self._post("wt_status", "WT BLE 已断开")

    def close(self):
        try:
            if WT_BLE_AVAILABLE and self.loop is not None:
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
