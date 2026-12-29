# -*- coding: utf-8 -*-
"""
WT9011DCL 蓝牙串口原始六轴解析

协议（WitMotion 标准二进制包）：
    0x55 0x51 AxL AxH AyL AyH AzL AzH TL TH SUM   # 加速度 + 温度
    0x55 0x52 WxL WxH WyL WyH WzL WzH TL TH SUM   # 角速度 + 温度
    SUM = 前 10 字节之和 & 0xFF

Output 保持原始 int16 LSB，不在这里做量程换算；换算关系写在保存文件头里。
"""

import struct


class WT9011Parser(object):
    def __init__(self):
        self.buf = bytearray()
        self.bad_checksum = 0
        self.packets = 0

    @staticmethod
    def _i16(low, high):
        v = (high << 8) | low
        return v - 65536 if v >= 32768 else v

    def feed(self, data):
        """喂入串口字节，返回本次解析出的包列表"""
        if data:
            self.buf.extend(data)

        out = []
        while len(self.buf) >= 11:
            if self.buf[0] != 0x55:
                del self.buf[0]
                continue

            # 0x61：默认包，包含加速度 + 角速度 + 角度，通常 20 字节；
            # 有些固件在末尾多一个 checksum，共 21 字节。
            if self.buf[1] == 0x61:
                if len(self.buf) < 20:
                    break
                pkt = bytes(self.buf[:20])
                take = 20
                if (len(self.buf) >= 21) and \
                   ((sum(pkt) & 0xFF) == self.buf[20]):
                    take = 21

                vals = struct.unpack("<9h", pkt[2:20])
                out.append({
                    "type": 0x61,
                    "ax": vals[0], "ay": vals[1], "az": vals[2],
                    "gx": vals[3], "gy": vals[4], "gz": vals[5],
                    "angle_x": vals[6], "angle_y": vals[7], "angle_z": vals[8],
                    "temp": -1,
                })
                self.packets += 1
                del self.buf[:take]
                continue

            if self.buf[1] not in (0x51, 0x52):
                del self.buf[0]
                continue

            if len(self.buf) < 11:
                break

            pkt = bytes(self.buf[:11])
            if (sum(pkt[:10]) & 0xFF) != pkt[10]:
                self.bad_checksum += 1
                del self.buf[0]
                continue

            ptype = pkt[1]
            if ptype == 0x51:
                out.append({
                    "type": 0x51,
                    "ax": self._i16(pkt[2], pkt[3]),
                    "ay": self._i16(pkt[4], pkt[5]),
                    "az": self._i16(pkt[6], pkt[7]),
                    "temp": self._i16(pkt[8], pkt[9]),
                })
            elif ptype == 0x52:
                out.append({
                    "type": 0x52,
                    "gx": self._i16(pkt[2], pkt[3]),
                    "gy": self._i16(pkt[4], pkt[5]),
                    "gz": self._i16(pkt[6], pkt[7]),
                    "temp": self._i16(pkt[8], pkt[9]),
                })

            self.packets += 1
            del self.buf[:11]

        return out
