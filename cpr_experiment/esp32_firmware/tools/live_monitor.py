# -*- coding: utf-8 -*-
"""实时监视 ESP32 逐拍深度（COM9 = UART0 调试口）。
用法: python live_monitor.py [COM9] [ logfile.csv ]
实时打印 #D / #BEAT / 协议行；可选把每拍 (t, depth, stroke, rate) 追加存 csv。
向 ESP32 发命令: 在本脚本 stdin 输入 start [sec] / stop / sim / stat 回车转发。
"""
import sys, time, threading, csv
import serial

port = sys.argv[1] if len(sys.argv) > 1 else 'COM9'
log = sys.argv[2] if len(sys.argv) > 2 else None
p = serial.Serial(port, 115200, timeout=0.1)
f = open(log, 'a', newline='') if log else None
w = csv.writer(f) if f else None
if w:
    w.writerow(['t_s', 'depth_mm', 'stroke_mm', 'rate_cpm'])

def reader():
    while True:
        line = p.readline().decode('utf-8', 'replace').strip()
        if not line:
            continue
        print(line, flush=True)
        if line.startswith('#BEAT') and w:
            kv = dict(tok.split('=', 1) for tok in line.split() if '=' in tok)
            w.writerow([kv.get('t'), kv.get('depth'), kv.get('stroke'), kv.get('rate')])
            f.flush()

th = threading.Thread(target=reader, daemon=True)
th.start()
print('# monitoring %s; type start [sec]/stop/sim/stat to send; Ctrl+C quit' % port, flush=True)
try:
    for cmd in sys.stdin:
        cmd = cmd.strip()
        if cmd:
            p.write((cmd + '\n').encode())
except KeyboardInterrupt:
    pass
finally:
    if f:
        f.close()
    p.close()
