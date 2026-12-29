# -*- coding: utf-8 -*-
"""
新数据集（2026-11-13 上海会议测试）的读取与算法库
=================================================
IMU: LSM6DSV 原始 txt, ax/ay/az 单位 0.122 mg/LSB
平台:
  mannequin  20 Hz, mannequin_wave_cm  -> 压力垫位移 (mm)
  camera     ~10 Hz, camera_wave_cm    -> 深度相机位移 (mm)
  mannequin_peak / camera_depth        -> 平台自报的逐次绝对深度
"""
import os
import io
import csv
import re
import datetime
import numpy as np

ACC_LSB = 0.122
G = 9.80665
HERE = os.path.dirname(os.path.abspath(__file__))
IMU_DIR = os.path.join(HERE, "data_cpr_imu")
CSV_DIR = os.path.join(HERE, "上海会议测试数据-所有数据的CSV数据-20261113")


# ---------------------------------------------------------------- IMU
def load_imu(path):
    t, acc = [], []
    meta = {}
    with io.open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if s.startswith("#"):
                m = re.search(r"start=(\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2})", s)
                if m:
                    meta["start"] = datetime.datetime.strptime(m.group(1), "%Y-%m-%d %H:%M:%S")
                continue
            if not s:
                continue
            p = s.split(",")
            if len(p) != 8:
                continue
            try:
                v = [int(x) for x in p]
            except ValueError:
                continue
            t.append(v[0])
            acc.append(v[1:4])
    if len(t) < 50:
        return None, meta
    return (np.array(t, float), np.array(acc, float) * ACC_LSB), meta


# ---------------------------------------------------------------- 平台
def load_platform(path):
    mn_t, mn_v, cam_t, cam_v = [], [], [], []
    peak = []
    with io.open(path, "r", encoding="utf-8-sig", errors="replace") as f:
        for r in csv.DictReader(f):
            s = r.get("source")
            try:
                el = float(r["elapsed_s"])
            except (TypeError, ValueError):
                continue
            if s == "mannequin" and r.get("mannequin_wave_cm"):
                mn_t.append(el); mn_v.append(float(r["mannequin_wave_cm"]) * 10.0)
            elif s == "camera" and r.get("camera_wave_cm"):
                cam_t.append(el); cam_v.append(float(r["camera_wave_cm"]) * 10.0)
            elif s == "mannequin_peak" and r.get("mannequin_depth"):
                peak.append((el, float(r["mannequin_depth"]) * 10.0))
    return (np.array(mn_t), np.array(mn_v),
            np.array(cam_t), np.array(cam_v),
            np.array(peak) if peak else np.zeros((0, 2)))


# ---------------------------------------------------------------- 预处理
def biquad(fs, fc, hp):
    w0 = 2 * np.pi * fc / fs
    cw, sw = np.cos(w0), np.sin(w0)
    al = sw / 1.41421356237
    a0 = 1 + al
    if hp:
        b = np.array([(1 + cw) / 2, -(1 + cw), (1 + cw) / 2]) / a0
    else:
        b = np.array([(1 - cw) / 2, (1 - cw), (1 - cw) / 2]) / a0
    a = np.array([1.0, -2 * cw / a0, (1 - al) / a0])
    return b, a


def _lfilter(b, a, x):
    y = np.zeros_like(x)
    x1 = x2 = y1 = y2 = 0.0
    for i in range(len(x)):
        v = b[0] * x[i] + b[1] * x1 + b[2] * x2 - a[1] * y1 - a[2] * y2
        x2, x1 = x1, x[i]
        y2, y1 = y1, v
        y[i] = v
    return y


def vertical_acc(acc, fs, tau=1.0):
    """重力方向 EMA -> 竖直加速度 (mg, 向下为正)"""
    n = len(acc)
    a = 1.0 / (tau * fs + 1.0)
    u = np.zeros(3)
    m = np.linalg.norm(acc[0])
    u = acc[0] / m if m > 1 else np.array([0, 0, 1.0])
    av = np.empty(n)
    for i in range(n):
        m = np.linalg.norm(acc[i])
        if m > 1:
            u = u + a * (acc[i] / m - u)
            nu = np.linalg.norm(u)
            if nu > 0:
                u = u / nu
        av[i] = float(acc[i] @ u) - 1000.0
    return av


def bandpass(av, fs, hp=1.0, lp=8.0):
    b, a = biquad(fs, hp, True)
    y = _lfilter(b, a, av)
    y = _lfilter(b, a, y)
    b, a = biquad(fs, lp, False)
    y = _lfilter(b, a, y)
    y = _lfilter(b, a, y)
    return y


# ---------------------------------------------------------------- 估计器
def leaky(av, fs, f0=0.5):
    w0 = 2 * np.pi * f0
    dt = 1.0 / fs
    n = len(av)
    v = np.empty(n)
    d = np.empty(n)
    vv = dd = 0.0
    for i in range(n):
        vv += (av[i] * G - w0 * vv) * dt
        dd += (vv - w0 * dd) * dt
        v[i] = vv
        d[i] = dd
    return v, d


def events_from(vel, fs, min_gap=0.15):
    s = np.sign(vel); s[s == 0] = 1
    idx = np.where(np.diff(s) != 0)[0] + 1
    ev = []
    for i in idx:
        kind = "top" if vel[i - 1] < 0 <= vel[i] else "bot"
        if ev and ev[-1][1] == kind:
            continue
        if ev and (i - ev[-1][0]) / fs < min_gap:
            continue
        ev.append((i, kind))
    return ev


def cycles(events):
    """返回 [(i_top, i_bot, i_next_top)]"""
    out = []
    for j in range(len(events) - 2):
        (i0, k0), (i1, k1), (i2, k2) = events[j], events[j + 1], events[j + 2]
        if k0 == "top" and k1 == "bot" and k2 == "top":
            out.append((i0, i1, i2))
    return out


def est_all(av, bp, d, v, fs, cyc):
    """每个周期返回 leaky / dft1 / rms / ppacc 四种行程估计 (mm, 未标定)"""
    res = []
    for (i0, i1, i2) in cyc:
        T = (i2 - i0) / fs
        w = 2 * np.pi / T
        seg = d[i0:i2 + 1]
        lk = float(seg.max() - seg.min())
        # dft1: 基波幅值
        n = i2 - i0
        if n < 20:
            continue
        tt = (np.arange(n) - (n - 1)) / fs
        b = bp[i0:i2]
        S = float(b @ np.sin(w * tt))
        C = float(b @ np.cos(w * tt))
        A = 2.0 / n * np.hypot(S, C)
        dft = 2.0 * A * G / (w * w)
        # rms
        a_rms = float(np.sqrt(np.mean(b ** 2)))
        rms = 2.0 * np.sqrt(2.0) * a_rms * G / (w * w)
        # 加速度峰峰值 / w^2
        ppa = float(b.max() - b.min()) * G / (w * w)
        res.append((i0, i2, T, lk, dft, rms, ppa))
    return np.array(res)


def pad_cycles(mn_t, mn_v, min_amp=8.0):
    """压力垫：按阈值跨越分周期，返回 (t_top, t_bot, travel)"""
    if len(mn_v) < 30:
        return np.zeros((0, 3))
    base = np.percentile(mn_v, 5)
    thr = base + 0.35 * (np.percentile(mn_v, 99) - base)
    # 找上升过阈值的起点（top）和之后的峰值（bot）
    out = []
    above = mn_v > thr
    i = 0
    n = len(mn_v)
    while i < n:
        if above[i] and (i == 0 or not above[i - 1]):
            # 向前找局部最小作为 top
            j0 = i
            k = i - 1
            while k > max(0, i - 40) and mn_v[k] > mn_v[k + 1]:
                k -= 1
            t_top = mn_t[max(k, 0)]
            v_top = mn_v[max(k, 0)]
            # 向后找峰
            k2 = i
            while k2 < min(n - 1, i + 60) and mn_v[k2 + 1] >= mn_v[k2]:
                k2 += 1
            v_bot = mn_v[k2]
            t_bot = mn_t[k2]
            out.append((t_top, t_bot, v_bot - v_top))
            i = k2 + 1
        else:
            i += 1
    return np.array(out)

# ---------------------------------------------------------------- 实时算法
def rt_estimator(av, bp, d, v, fs, k0=0.87, k1=0.0, ref_rate=110.0):
    """
    实时（因果）深度估计 —— 面向单片机部署
    ----------------------------------------
    与离线方法的区别：
      1) 因果：只用到"当前时刻"为止的数据，每到谷底立刻输出本次深度，
         延迟 = 1 个采样（约 8 ms），远小于要求的 2 个按压周期。
      2) 极值用线性插值定位：速度过零处线性插值出精确时刻 t* 与位移 d*，
         消除"极值恰好落在两个采样之间"造成的量化误差。
      3) 增益按当前节拍自适应：K = k0 + k1*(rate - ref_rate)，
         抵消漏积分对按压频率的依赖。
    返回 [(t_bot, depth, rate_cpm)]，每次按压一条。
    """
    n = len(v)
    if n < 20:
        return []
    out = []
    prev_top_d = None
    prev_bot_t = None
    rate = ref_rate
    for i in range(1, n):
        if (v[i - 1] < 0 <= v[i]) or (v[i - 1] > 0 >= v[i]):
            # 线性插值求 v=0 的时刻与位移
            denom = v[i] - v[i - 1]
            frac = (-v[i - 1] / denom) if abs(denom) > 1e-12 else 0.5
            frac = min(max(frac, 0.0), 1.0)
            t_star = (i - 1 + frac) / fs
            d_star = d[i - 1] + frac * (d[i] - d[i - 1])
            if v[i - 1] < 0:            # 由负变正 -> 回弹顶点
                prev_top_d = d_star
            else:                        # 由正变负 -> 压缩谷底
                if prev_top_d is not None:
                    stroke = d_star - prev_top_d
                    if stroke > 5.0:
                        if prev_bot_t is not None:
                            dt = t_star - prev_bot_t
                            if 0.25 < dt < 2.0:
                                rate = 60.0 / dt
                        prev_bot_t = t_star
                        K = k0 + k1 * (rate - ref_rate)
                        out.append((t_star, K * stroke, rate, stroke))
    return out

def rt_from_events(d, v, fs, cyc, k0=0.8457, k1=0.00553, ref_rate=110.0):
    """
    实时算法（与 est_all 同一事件集合，便于公平对比）
    ------------------------------------------------
    每个周期 [顶点, 谷底, 下一顶点]：
      - 顶点/谷底的位置用线性插值到 v=0 的时刻（消除亚采样误差）
      - 行程 = 谷底位移 - 顶点位移
      - 增益 K = k0 + k1*(rate-120) 反对漏积分的频率依赖
    因果性：谷底那一采样到达即可输出本拍深度，延迟 < 10 ms。
    """
    out = []
    prev_bot_t = None
    rate = ref_rate
    n = len(v)
    def interp(idx):
        """在 idx 处线性插值 v=0 的时刻与位移"""
        i = int(idx)
        if i <= 0 or i >= n:
            return i / fs, d[max(0, min(n - 1, i))]
        den = v[i] - v[i - 1]
        f = (-v[i - 1] / den) if abs(den) > 1e-12 else 0.5
        f = min(max(f, 0.0), 1.0)
        return (i - 1 + f) / fs, d[i - 1] + f * (d[i] - d[i - 1])
    for (i0, i1, i2) in cyc:
        t_top, d_top = interp(i0)
        t_bot, d_bot = interp(i1)
        stroke = d_bot - d_top
        if prev_bot_t is not None:
            dt = t_bot - prev_bot_t
            if 0.3 < dt < 1.5:
                rate = 60.0 / dt
        prev_bot_t = t_bot
        K = k0 + k1 * (rate - ref_rate)
        out.append((t_bot, K * stroke, rate, stroke))
    return out

# ---------------------------------------------------------------- 自动对齐
def _onset_time(t, x, thr, hold=3):
    above = np.abs(x) > thr
    c = 0
    for i in range(len(x)):
        if above[i]:
            c += 1
            if c >= hold:
                return t[i - hold + 1]
        else:
            c = 0
    return None


def wave_r(ti, di, tp, wp, lag, fsg=100.0):
    """对齐后波形相关：pad(t+lag) ~ imu(t)"""
    t0 = max(ti[0], tp[0] - lag)
    t1 = min(ti[-1], tp[-1] - lag)
    if t1 - t0 < 3:
        return np.nan
    g = np.arange(t0, t1, 1.0 / fsg)
    y = np.interp(g, ti, di)
    p = np.interp(g + lag, tp, wp)
    # 0.3 Hz 高通后再比较：去掉积分慢漂，只保留按压波形
    a = np.exp(-2 * np.pi * 0.3 / fsg)
    for arr in (y, p):
        acc = 0.0
        for i in range(len(arr)):
            acc = a * acc + (1 - a) * arr[i]
            arr[i] -= acc
    y = y - y.mean(); p = p - p.mean()
    if y.std() < 1e-9 or p.std() < 1e-9:
        return np.nan
    return float(np.corrcoef(y, p)[0, 1])


def auto_lag(ti, bp, d, tp, wp, thr_imu=120.0, thr_pad=6.0, half=0.2):
    """
    自动求时间偏移：以"首次运动起点"为唯一锚点（两段记录前都有长静置），
    再在 ±half 内用波形相关微调。返回 (lag, r)。
    若起点检测失败，退化到 ±15 s 粗扫。
    """
    base = np.percentile(wp, 5)
    ti_on = _onset_time(ti, bp, thr_imu)
    tp_on = _onset_time(tp, wp - base, thr_pad)
    if ti_on is not None and tp_on is not None:
        lag0 = tp_on - ti_on
        best, br = lag0, -9.0
        for lg in np.arange(lag0 - half, lag0 + half + 1e-9, 0.005):
            r = wave_r(ti, d, tp, wp, lg)
            if np.isfinite(r) and r > br:
                br, best = r, lg
        if br >= 0.45:
            return best, br
        # 起点对齐不可信 -> 在它附近 ±15 s 重新粗扫
        cbest, cbr = best, br
        for lg in np.arange(lag0 - 15.0, lag0 + 15.01, 0.05):
            r = wave_r(ti, d, tp, wp, lg)
            if np.isfinite(r) and r > cbr:
                cbr, cbest = r, lg
        best, br = cbest, cbr
        for lg in np.arange(cbest - 0.06, cbest + 0.06, 0.005):
            r = wave_r(ti, d, tp, wp, lg)
            if np.isfinite(r) and r > br:
                br, best = r, lg
        return best, br
    # 兜底：粗扫
    best, br = 0.0, -9.0
    for lg in np.arange(-15, 15.01, 0.05):
        r = wave_r(ti, d, tp, wp, lg)
        if np.isfinite(r) and r > br:
            br, best = r, lg
    return best, br
