# -*- coding: utf-8 -*-
"""
采集后分析：IMU 拟合 vs 参考平台（蓝牙 bt_pd）
================================================
输入：serial_logger.py 保存的原始 txt（8 列纯 IMU，或 10 列含 bt_pd/bt_blow；
      兼容旧 12/15/17 列格式与 WT9011 格式）。
输出：一张 PNG 对比图（曲线 + 全部指标都写在图里）与指标摘要。

IMU 深度 = 冻结权重的 Ridge 模型（27 特征：S0~S6 + duty/g_ratio/rate + 16 逐拍
新物理特征 + 体重输入），由 train_depth_model.py 在 97 组 + 11/26 胸面 8 组 +
11/30 新采集上 LOSO 训练后固化（depth_model_weights.py）。体重为会话级输入
（UI 默认 80 kg；97 组训练用真值）。**运行时不用任何平台数据、
不做逐人/逐组标定**；平台 bt_pd 只用于对比列与曲线。
权重文件缺失时回退到物理链：行程×K_phy + 3.23 mm（人群常数）。

特征口径与训练侧逐字一致（opt_extract.py / adv_features.py / build_corpus.py）：
    S0  leaky 过零插值取差（mm）          S1  leaky 0.1s 平滑 max−min（mm）
    S2  频域双积分 max−min（mg·s²）       S3/S4  正弦拟合 1/2 谐波（mg·s²）
    S5/S6  零相位带通+窗积分（mg·s²）     duty/g_ratio  会话级（build_corpus 口径）
    16 NEW  陀螺/水平加速度/倾角/杠杆/回弹（adv_features 口径，rad/s 去零偏）

判据（图中注明，按侧区分）：深度 平台 50~60 / IMU 51~59 mm；频率 100~120 cpm；
回弹残余 两侧统一 < 15 mm。
"""

import io
import os
import datetime
import numpy as np

ACC_LSB_LSM = 0.122      # mg/LSB, ±4g
ACC_LSB_WT = 0.4883      # mg/LSB, ±16g
GYRO_LSB = 0.0175 * np.pi / 180.0   # rad/s per LSB (±500 dps)
G = 9.80665
X0 = 3.23                # 人群静息下沉常数 (mm)，仅物理链回退/曲线顶点用

# 判据按侧区分（2026-11-30 用户指定）：IMU 合格率结构性偏乐观，
# 故 IMU 深度带收窄、回弹收紧到 1 cm，平台用 AHA 原口径。
PLAT_LO, PLAT_HI = 50.0, 60.0      # 平台深度判据 mm
IMU_LO, IMU_HI = 50.5, 59.5        # IMU 拟合深度判据 mm（加体重后的平衡点，用户选定）
RATE_LO, RATE_HI = 100.0, 120.0    # 频率判据 cpm（两侧同）
PLAT_REC = 15.0                    # 平台回弹残余判据 mm
IMU_REC = 15.0                     # IMU 回弹残余判据 mm（2026-11-30 与平台统一 15）

SM = ["S0", "S1", "S2", "S3", "S4", "S5", "S6"]
GRP = ["duty", "g_ratio", "rate"]
BEAT_NEW = ["g_rms", "g_peak", "g_int", "gx_rms", "gy_rms", "gz_rms",
            "ah_rms", "ah_peak", "av_rms", "rot_trans", "tilt_pp", "lever",
            "rec_rms", "rec_peak", "rec_decay", "rec_zc"]
FEATURES = SM + GRP + BEAT_NEW
MODEL_FEATURES = FEATURES + ["wt"]   # 部署模型另加体重（会话级输入，UI 默认 80 kg）

try:
    import depth_model_weights as W
except Exception:
    W = None


# ---------------------------------------------------------------- 基础滤波
def _biquad(fs, fc, hp):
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


def _bandpass(av, fs, hp=1.0, lp=8.0):
    b, a = _biquad(fs, hp, True)
    y = _lfilter(b, a, av)
    y = _lfilter(b, a, y)
    b, a = _biquad(fs, lp, False)
    y = _lfilter(b, a, y)
    y = _lfilter(b, a, y)
    return y


def _bp_zero(x, fs, f0, f1):
    n = len(x)
    X = np.fft.rfft(x)
    fr = np.fft.rfftfreq(n, 1.0 / fs)
    m = (fr >= f0) & (fr <= f1)
    X2 = np.zeros_like(X)
    X2[m] = X[m]
    return np.fft.irfft(X2, n)


def _double_int_freq(x, fs, f0=0.8, f1=6.0):
    n = len(x)
    X = np.fft.rfft(x)
    fr = np.fft.rfftfreq(n, 1.0 / fs)
    w = 2 * np.pi * fr
    H = np.zeros_like(X)
    m = (fr >= f0) & (fr <= f1) & (w > 1e-9)
    H[m] = -1.0 / (w[m] ** 2)
    return np.fft.irfft(X * H, n)


def _win_int(av, fs, i0, i2):
    seg = av[i0:i2 + 1].astype(float)
    n = len(seg)
    if n < 8:
        return None
    dt = 1.0 / fs
    v = np.cumsum(seg) * dt
    d = np.cumsum(v) * dt
    t = np.arange(n) * dt
    if t[-1] > 0:
        v = v - v[-1] * t / t[-1]
        d = np.cumsum(v) * dt
    if t[-1] > 0:
        d = d - (d[0] + (d[-1] - d[0]) * t / t[-1])
    return d


def _sinfit(av, fs, i0, i2, nh):
    seg = av[i0:i2 + 1].astype(float)
    n = len(seg)
    T = n / fs
    if n < 12 or T <= 0:
        return np.nan
    t = np.arange(n) / fs
    w = 2 * np.pi / T
    cols = []
    for h in range(1, nh + 1):
        cols.append(np.sin(h * w * t))
        cols.append(np.cos(h * w * t))
    X = np.column_stack(cols + [np.ones(n)])
    try:
        c, *_ = np.linalg.lstsq(X, seg, rcond=None)
    except np.linalg.LinAlgError:
        return np.nan
    a1 = np.hypot(c[0], c[1])
    return 2.0 * a1 / (w ** 2)


# ---------------------------------------------------------------- 信号链
def _vertical_acc(acc_mg, fs, tau=1.0):
    """重力方向 EMA -> 竖直加速度 (mg, 向下为正)；同时返回重力方向 u(t)"""
    n = len(acc_mg)
    a = 1.0 / (tau * fs + 1.0)
    m = np.linalg.norm(acc_mg[0])
    u = acc_mg[0] / m if m > 1 else np.array([0, 0, 1.0])
    av = np.empty(n)
    U = np.empty((n, 3))
    for i in range(n):
        m = np.linalg.norm(acc_mg[i])
        if m > 1:
            u = u + a * (acc_mg[i] / m - u)
            nu = np.linalg.norm(u)
            if nu > 0:
                u = u / nu
        av[i] = float(acc_mg[i] @ u) - 1000.0
        U[i] = u
    return av, U


def _leaky(av, fs, f0=0.5):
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


def _events_from(vel, fs, min_gap=0.15):
    s = np.sign(vel)
    s[s == 0] = 1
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


def _cycles(events):
    out = []
    for j in range(len(events) - 2):
        (i0, k0), (i1, k1), (i2, k2) = events[j], events[j + 1], events[j + 2]
        if k0 == "top" and k1 == "bot" and k2 == "top":
            out.append((i0, i1, i2))
    return out


def _smooth(x, fs, win_s=0.10):
    w = max(3, int(win_s * fs))
    if len(x) < w:
        return x.copy()
    k = np.ones(w) / w
    return np.convolve(x, k, mode="same")


def _gyro_bias(gyr, acc, fs, nsec=2.0):
    n = min(len(gyr), int(nsec * fs))
    m = np.linalg.norm(acc[:n], axis=1)
    ok = np.abs(m - 1000.0) < 60.0
    if ok.sum() > n * 0.4:
        return np.median(gyr[:n][ok], axis=0)
    return np.median(gyr[:n], axis=0)


# ---------------------------------------------------------------- 读取
def load_capture(path):
    """返回 (t_s, acc_mg[n,3], gyr_rad[s,n,3], pd[n] 或 None, meta)"""
    rows = []
    is_wt = False
    pd_idx = None
    saw_format = False
    wt_hdr = None
    with io.open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if s.startswith("#"):
                if "WT9011" in s:
                    is_wt = True
                if "wt_kg=" in s and wt_hdr is None:
                    try:
                        wt_hdr = float(s.split("wt_kg=", 1)[1].split()[0].strip())
                    except (ValueError, IndexError):
                        pass
                if "format:" in s:
                    saw_format = True
                    cols = s.split("format:", 1)[1].strip().split(",")
                    for j, c in enumerate(cols):
                        if c.strip().startswith("bt_pd"):
                            pd_idx = j
                continue
            if not s:
                continue
            p = s.split(",")
            if len(p) < 8:
                continue
            try:
                v8 = [int(float(x)) for x in p[:8]]
            except ValueError:
                continue
            if any(v == -1 for v in v8[1:8]):
                continue      # 固件读失败帧(-1)丢弃，避免污染特征
            pd = None
            idx = pd_idx
            if idx is None and not saw_format:
                if len(p) >= 17:
                    idx = 15
                elif len(p) >= 12:
                    idx = 10
                elif len(p) >= 10:
                    idx = 8
            if idx is not None and len(p) > idx:
                try:
                    pd = float(p[idx])
                except ValueError:
                    pd = None
            rows.append((v8, pd))

    if len(rows) < 50:
        raise ValueError("有效数据行不足（<50），无法分析")

    raw = np.array([r[0] for r in rows], float)
    t_ms = raw[:, 0]
    scale = ACC_LSB_WT if is_wt else ACC_LSB_LSM
    acc_mg = raw[:, 1:4] * scale
    gyr = raw[:, 4:7] * GYRO_LSB          # rad/s（WT 量程不同，仅 NEW 特征用）

    span_s = (t_ms[-1] - t_ms[0]) / 1000.0
    if span_s <= 0:
        raise ValueError("时间戳异常")
    fs = (len(raw) - 1) / span_s
    if is_wt:
        t = np.arange(len(raw)) / fs
    else:
        t = (t_ms - t_ms[0]) / 1000.0

    pd = None
    if any(r[1] is not None for r in rows):
        pd = np.array([r[1] if r[1] is not None else -1.0 for r in rows])
        if not np.any(pd >= 0):
            pd = None          # 全 -1 视为无有效平台参考数据

    meta = {"device": "WT9011DCL" if is_wt else "LSM6DSV",
            "fs": fs, "n": len(raw), "duration": span_s, "wt_kg": wt_hdr}
    return t, acc_mg, gyr, pd, meta


# ---------------------------------------------------------------- 特征提取
def extract_beats(t, acc_mg, gyr, fs):
    """逐拍 26 特征 + 会话 duty/g_ratio。口径与 opt_extract/adv_features/build_corpus 一致。
    返回 (beats, sess)；beats 含 idx/i0/i1/i2/t_bot/T/raw_stroke/K/stroke_phys 与 FEATURES。"""
    from scipy.signal import argrelextrema

    av, U = _vertical_acc(acc_mg, fs)
    # 扣除 av 慢变基线（τ=0.5s）：传感器零偏/姿态滞后偏置会让 v 不对称、过零切拍漏拍
    _ab = 1.0 / (0.5 * fs + 1.0)
    _bias = 0.0
    for i in range(len(av)):
        _bias += _ab * (av[i] - _bias)
        av[i] -= _bias
    v, d = _leaky(av, fs)
    cyc = _cycles(_events_from(v, fs))
    bp = _bandpass(av, fs)
    dds = _smooth(d, fs)
    d_fi = _double_int_freq(av, fs)
    av_bp = _bp_zero(av, fs, 0.8, 6.0)
    av_bp6 = _bp_zero(av, fs, 0.5, 8.0)

    gb = _gyro_bias(gyr, acc_mg, fs)
    g = gyr - gb
    gmag = np.linalg.norm(g, axis=1)
    amag = np.linalg.norm(acc_mg, axis=1)
    adot = np.einsum('ij,ij->i', acc_mg, U)
    ahoriz = np.sqrt(np.maximum(amag ** 2 - adot ** 2, 0))

    # ---- 会话级 duty / g_ratio（build_corpus 口径：gyro 用 dps）----
    gyro_dps = gyr * (180.0 / np.pi)
    act = np.abs(bp) > 0.25 * np.percentile(np.abs(bp), 99)
    g_rms_dps = float(np.sqrt(np.mean(gyro_dps[act] ** 2))) if act.sum() > 20 else np.nan
    duty_l, amp1_l = [], []
    for (i0, i1, i2) in cyc:
        T = (i2 - i0) / fs
        if not (0.3 < T < 1.2):
            continue
        seg = bp[i0:i2]
        n = len(seg)
        if n < 20:
            continue
        tt = np.arange(n) / fs
        w = 2 * np.pi / T
        S = float(seg @ np.sin(w * tt))
        C = float(seg @ np.cos(w * tt))
        A1 = 2.0 / n * np.hypot(S, C)
        if A1 < 1e-6:
            continue
        duty_l.append((i1 - i0) / max(i2 - i0, 1))
        amp1_l.append(A1)
    duty = float(np.median(duty_l)) if len(duty_l) >= 8 else np.nan
    arms = float(np.median(amp1_l)) if amp1_l else np.nan
    g_ratio = (g_rms_dps / (arms * 1e-3 * G)
               if np.isfinite(g_rms_dps) and np.isfinite(arms) else np.nan)
    sess = {"duty": duty, "g_ratio": g_ratio, "_d": d}

    # ---- S0：过零插值取差 ----
    def interp(idx):
        i = int(idx)
        if i <= 0 or i >= len(v):
            return d[max(0, min(len(v) - 1, i))]
        den = v[i] - v[i - 1]
        f = (-v[i - 1] / den) if abs(den) > 1e-12 else 0.5
        f = min(max(f, 0.0), 1.0)
        return d[i - 1] + f * (d[i] - d[i - 1])

    beats = []
    for j, (i0, i1, i2) in enumerate(cyc):
        n = i2 - i0 + 1
        T = (i2 - i0) / fs
        rec = {"idx": j + 1, "i0": i0, "i1": i1, "i2": i2,
               "t_bot": t[i1], "T": T, "rate": 60.0 / T if T > 0 else np.nan}
        rec["S0"] = float(interp(i1) - interp(i0))
        rec["S1"] = float(dds[i0:i2 + 1].max() - dds[i0:i2 + 1].min())
        rec["S2"] = float(d_fi[i0:i2 + 1].max() - d_fi[i0:i2 + 1].min())
        rec["S3"] = float(_sinfit(av, fs, i0, i2, 1))
        rec["S4"] = float(_sinfit(av, fs, i0, i2, 2))
        d5 = _win_int(av_bp, fs, i0, i2)
        rec["S5"] = float(d5.max() - d5.min()) if d5 is not None else np.nan
        d6 = _win_int(av_bp6, fs, i0, i2)
        rec["S6"] = float(d6.max() - d6.min()) if d6 is not None else np.nan
        rec["duty"] = duty
        rec["g_ratio"] = g_ratio

        if n >= 12:
            gseg = g[i0:i2 + 1]
            gm = gmag[i0:i2 + 1]
            ah = ahoriz[i0:i2 + 1]
            avseg = av[i0:i2 + 1]
            g_rms = float(np.sqrt(np.mean(gm ** 2)))
            av_rms = float(np.sqrt(np.mean(avseg ** 2)))
            ang_seg = np.cumsum(gm) / fs
            tilt_pp = float(ang_seg.max() - ang_seg.min())
            stroke = rec["S1"]
            rec.update(
                g_rms=g_rms, g_peak=float(gm.max()), g_int=float(np.sum(gm) / fs),
                gx_rms=float(np.sqrt(np.mean(gseg[:, 0] ** 2))),
                gy_rms=float(np.sqrt(np.mean(gseg[:, 1] ** 2))),
                gz_rms=float(np.sqrt(np.mean(gseg[:, 2] ** 2))),
                ah_rms=float(np.sqrt(np.mean(ah ** 2))), ah_peak=float(ah.max()),
                av_rms=av_rms, rot_trans=g_rms / (av_rms / G + 1e-9),
                tilt_pp=tilt_pp, lever=stroke / (tilt_pp + 1e-6))
            recseg = av[i1:i2 + 1]
            if len(recseg) > 6:
                env = np.abs(recseg)
                pk = argrelextrema(env, np.greater)[0]
                decay = np.nan
                if len(pk) >= 2:
                    t1, t2 = pk[0] / fs, pk[1] / fs
                    a1, a2 = env[pk[0]], env[pk[1]]
                    if a1 > 1e-6 and a2 > 1e-6 and t2 > t1:
                        decay = float(np.log(a1 / a2) / (t2 - t1))
                zc = float(np.sum(np.diff(np.sign(recseg)) != 0)) / (len(recseg) / fs)
                rec.update(rec_rms=float(np.sqrt(np.mean(recseg ** 2))),
                           rec_peak=float(env.max()), rec_decay=decay, rec_zc=zc)
            else:
                rec.update(rec_rms=np.nan, rec_peak=np.nan,
                           rec_decay=np.nan, rec_zc=np.nan)
        else:
            for c in BEAT_NEW:
                rec[c] = np.nan

        raw_stroke = rec["S1"]
        f = rec["rate"] / 60.0
        K = 1.0 + 1.0 / (4.0 * f * f)
        rec["raw_stroke"] = raw_stroke
        rec["K"] = K
        rec["stroke_phys"] = K * raw_stroke
        beats.append(rec)
    return beats, sess


def feature_matrix(beats):
    X = np.array([[b.get(c, np.nan) for c in MODEL_FEATURES] for b in beats], float)
    return np.nan_to_num(X, nan=0.0)


def model_depth(beats):
    """冻结权重 Ridge 预测；无权重/权重维度不符时回退物理链"""
    if W is None or len(W.COEF) != len(MODEL_FEATURES):
        return np.array([b["stroke_phys"] + X0 for b in beats])
    X = feature_matrix(beats)
    Xs = (X - np.asarray(W.MU)) / np.asarray(W.SD)
    return Xs @ np.asarray(W.COEF) + float(W.INTERCEPT)


# ---------------------------------------------------------------- IMU 逐拍
def imu_beats(t, acc_mg, gyr, fs, wt=80.0):
    """返回 (beats, depth_curve)。beats 含 depth/residual/stroke 等；wt 为体重输入 kg"""
    beats, sess = extract_beats(t, acc_mg, gyr, fs)
    keep = []
    for b in beats:
        if b["T"] < 0.25 or b["T"] > 1.5:
            continue
        if not np.isfinite(b["raw_stroke"]) or b["raw_stroke"] < 5.0:
            continue
        b["wt"] = float(wt)
        keep.append(b)
    depths = model_depth(keep)
    d = sess["_d"]
    dds = _smooth(d, fs)      # 全局平滑后切段：消除零填充接合台阶（小折）
    curve = np.full(len(t), X0)
    reb_pts = []
    # 回弹残余独立预测头（只服务回弹/绿点，深度头不受影响）；无权重时回退差值法
    Xk = feature_matrix(keep)
    if W is not None and getattr(W, "RES_COEF", None) is not None:
        Xs = (Xk - np.asarray(W.MU)) / np.asarray(W.SD)
        res_pred = Xs @ np.asarray(W.RES_COEF) + float(W.RES_INTERCEPT)
    else:
        res_pred = depths - np.array([b["stroke_phys"] for b in keep])
    for b, dep, rp in zip(keep, depths, res_pred):
        b["depth"] = float(dep)          # 深度 = 深度头预测，保持不变
        b["stroke"] = b["stroke_phys"]
        r = min(float(rp), float(dep) - 1.0)   # 残余物理上 < 深度
        b["residual"] = r
        i0, i2 = b["i0"], b["i2"]
        # 曲线：回弹顶点=残余 r（绿点同口径），谷底=模型深度（不变）
        seg = dds[i0:i2 + 1]
        top = float(seg.min())
        raw = float(seg.max() - top)
        span = float(dep) - r
        if raw < 1e-6:
            curve[i0:i2 + 1] = r
        else:
            curve[i0:i2 + 1] = r + (seg - top) * (span / raw)
        reb_pts.append((t[i0 + int(seg.argmin())], r))
    # 极端兜底试验（2026-11-30）：rtS 阈值法在本数据集零效果，已回退，
    # 评估记录见 out/extreme_check.txt。
    return keep, curve, reb_pts


# ---------------------------------------------------------------- 平台逐拍
def platform_beats(t, pd):
    """bt_pd 波形（mm）阈值跨越分拍。返回 beats 或 None（无有效平台数据）"""
    if pd is None:
        return None
    valid = pd >= 0
    if valid.sum() < 100 or (t[valid][-1] - t[valid][0]) < 3.0:
        return None
    wave = np.interp(t, t[valid], pd[valid])

    base = np.percentile(wave, 5)
    thr = base + 0.35 * (np.percentile(wave, 99) - base)
    above = wave > thr
    n = len(wave)
    fs = (n - 1) / (t[-1] - t[0])
    back = int(0.5 * fs)
    fwd = int(1.5 * fs)

    raw = []
    i = 0
    while i < n:
        if above[i] and (i == 0 or not above[i - 1]):
            # 回溯到局部极小（回弹顶点）：阶梯波平台处相邻相等，用 <= 跨过
            k = i - 1
            while k > max(0, i - back) and wave[k - 1] <= wave[k]:
                k -= 1
            k = max(k, 0)
            t_top, v_top = t[k], wave[k]
            k2 = i
            while k2 < min(n - 1, i + fwd) and wave[k2 + 1] >= wave[k2]:
                k2 += 1
            t_bot, v_bot = t[k2], wave[k2]
            raw.append((t_top, t_bot, v_top, v_bot))
            i = k2 + 1
        else:
            i += 1

    beats = []
    for j, (t_top, t_bot, v_top, v_bot) in enumerate(raw):
        stroke = v_bot - v_top
        if stroke < 8.0:
            continue
        if j + 1 < len(raw):
            v_next_top = raw[j + 1][2]
        else:
            k = int(np.searchsorted(t, t_bot))
            v_next_top = float(wave[k:].min()) if k < n else v_top
        beats.append({
            "t_top": t_top, "t_bot": t_bot,
            "rate": 0.0, "stroke": stroke,
            "depth": v_bot, "residual": v_next_top,
        })
    for j in range(1, len(beats)):
        dt = beats[j]["t_bot"] - beats[j - 1]["t_bot"]
        if 0.25 < dt < 1.5:
            beats[j]["rate"] = 60.0 / dt
    if len(beats) >= 2:
        beats[0]["rate"] = beats[1]["rate"]
    return beats


# ---------------------------------------------------------------- 指标
def _metrics(beats, lo, hi, rec):
    if not beats:
        return {"count": 0, "rate": float("nan"), "depth": float("nan"),
                "pass": float("nan"), "recoil": float("nan")}
    depths = np.array([b["depth"] for b in beats])
    residuals = np.array([b["residual"] for b in beats])
    tb = np.array([b["t_bot"] for b in beats])
    if len(tb) >= 2:
        dts = np.diff(tb)
        dts = dts[(dts > 0.25) & (dts < 1.5)]
        rate = 60.0 / float(np.median(dts)) if len(dts) else float("nan")
    else:
        rate = beats[0].get("rate") or float("nan")
    return {
        "count": len(beats),
        "rate": rate,
        "depth": float(depths.mean()),
        "pass": 100.0 * float(np.mean((depths >= lo) & (depths <= hi))),
        "recoil": 100.0 * float(np.mean(residuals < rec)),
    }


def _fmt(v, unit="", nd=1):
    if v is None or (isinstance(v, float) and not np.isfinite(v)):
        return "—"
    if unit == "%":
        return "%.1f%%" % v
    if unit == "cpm":
        return "%.0f" % v
    if unit == "n":
        return "%d" % v
    return ("%." + str(nd) + "f") % v


# ---------------------------------------------------------------- 出图
def make_figure(t, imu_curve, imu_m, pd, plat_m, meta, path, extra_note="", reb_pts=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.gridspec import GridSpec

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "sans-serif"]
    plt.rcParams["axes.unicode_minus"] = False

    fig = plt.figure(figsize=(12.0, 7.8), dpi=150)
    gs = GridSpec(2, 1, height_ratios=[1.35, 1.0], hspace=0.32,
                  left=0.07, right=0.97, top=0.90, bottom=0.06)

    name = os.path.basename(path)
    fig.suptitle("按压质量对比：%s    (%s, %.0f s, %.0f Hz)" %
                 (name, meta["device"], meta["duration"], meta["fs"]),
                 fontsize=12)

    ax = fig.add_subplot(gs[0])
    if pd is not None and plat_m is not None:
        valid = pd >= 0
        ax.plot(t[valid], pd[valid], "-", color="#1f77b4", lw=1.2,
                label="参考平台 bt_pd")
    ax.plot(t, imu_curve, "-", color="#d62728", lw=1.0, alpha=0.85,
            label="IMU 拟合深度")
    if reb_pts:
        ax.plot([p[0] for p in reb_pts], [p[1] for p in reb_pts], "o",
                color="#2ca02c", ms=3.5, mec="none",
                label="IMU 回弹顶点=回弹残余(判 <%g mm)" % IMU_REC)
        ax.axhline(IMU_REC, color="#2ca02c", lw=0.6, ls=":")
    ax.set_xlabel("时间 (s)")
    ax.set_ylabel("深度 (mm)")
    ax.set_xlim(0, meta["duration"])
    ax.axhspan(PLAT_LO, PLAT_HI, color="#2ca02c", alpha=0.08)
    ax.axhline(PLAT_LO, color="#2ca02c", lw=0.7, ls="--")
    ax.axhline(PLAT_HI, color="#2ca02c", lw=0.7, ls="--")
    ax.axhline(IMU_LO, color="#d62728", lw=0.7, ls=":")
    ax.axhline(IMU_HI, color="#d62728", lw=0.7, ls=":")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(alpha=0.25)
    ax.set_title("全程深度曲线对比（绿带=平台合格区 %g~%g，红点线=IMU合格区 %g~%g）"
                 % (PLAT_LO, PLAT_HI, IMU_LO, IMU_HI), fontsize=10)

    ax2 = fig.add_subplot(gs[1])
    ax2.axis("off")

    def col(m):
        if m is None:
            return ["—"] * 5
        rate_s = _fmt(m["rate"], "cpm")
        if np.isfinite(m["rate"]):
            ok = RATE_LO <= m["rate"] <= RATE_HI
            rate_s += " √" if ok else " ×"
        return [_fmt(m["count"], "n"), rate_s, _fmt(m["depth"]),
                _fmt(m["pass"], "%"), _fmt(m["recoil"], "%")]

    rows = [
        ["按压次数", col(plat_m)[0], col(imu_m)[0]],
        ["频率 (cpm, 100~120)", col(plat_m)[1], col(imu_m)[1]],
        ["平均深度 (mm)", col(plat_m)[2], col(imu_m)[2]],
        ["深度合格率 (平台%g~%g/IMU%g~%g)"
         % (PLAT_LO, PLAT_HI, IMU_LO, IMU_HI), col(plat_m)[3], col(imu_m)[3]],
        ["回弹合格率 (平台<%.0f/IMU<%.0fmm)" % (PLAT_REC, IMU_REC),
         col(plat_m)[4], col(imu_m)[4]],
    ]
    tab = ax2.table(cellText=rows,
                    colLabels=["指标", "参考平台", "IMU 拟合"],
                    loc="upper center", cellLoc="center")
    tab.auto_set_font_size(False)
    tab.set_fontsize(11)
    tab.scale(1.0, 1.7)
    for j in range(3):
        tab[0, j].set_facecolor("#e8e8e8")
        tab[0, j].set_text_props(weight="bold")

    if W is not None:
        note = ("IMU 深度 = 冻结权重 Ridge（26 特征，LOSO 训练，无逐人/逐组标定，"
                "运行时不用平台数据）。")
    else:
        note = ("IMU 深度 = 行程×K_phy + 3.23 mm（人群常数，未做逐人标定）。")
    note += ("判据：深度 平台%g~%g / IMU%g~%g mm；频率 100~120 cpm；"
             "回弹残余 平台<%.0f / IMU<%.0f mm。"
             % (PLAT_LO, PLAT_HI, IMU_LO, IMU_HI, PLAT_REC, IMU_REC))
    note += ("IMU 回弹残余 = 深度−物理行程，绝对零点不可观测，结果偏乐观；"
             "曲线回弹顶点与绿点即该残余（与判定同口径）。")
    if plat_m is None:
        note += "  本次未收到参考平台蓝牙数据（bt_pd），仅显示 IMU 结果。"
    if extra_note:
        note += "  " + extra_note
    ax2.text(0.0, -0.08, note, transform=ax2.transAxes,
             fontsize=8.5, color="#555555", va="top", wrap=True)

    buf = io.BytesIO()
    fig.savefig(buf, format="png", dpi=150)
    plt.close(fig)
    return buf.getvalue()


# ---------------------------------------------------------------- 入口
def analyze_file(path, extra_note="", wt=80.0):
    """分析一个采集文件，返回 {"png","imu","platform","meta","raw_path"}。
    wt = 体重输入 kg（UI 可改；97 组训练时用真值，外部按 80 假设）。"""
    t, acc_mg, gyr, pd, meta = load_capture(path)
    beats, curve, reb_pts = imu_beats(t, acc_mg, gyr, meta["fs"], wt=wt)
    imu_m = _metrics(beats, IMU_LO, IMU_HI, IMU_REC)
    plat_beats = platform_beats(t, pd)
    plat_m = (_metrics(plat_beats, PLAT_LO, PLAT_HI, PLAT_REC)
              if plat_beats is not None else None)
    note = (extra_note + " 体重按 %.0f kg 输入。" % wt).strip()
    png = make_figure(t, curve, imu_m, pd, plat_m, meta, path, note, reb_pts=reb_pts)
    return {"png": png, "imu": imu_m, "platform": plat_m,
            "meta": meta, "raw_path": path}


if __name__ == "__main__":
    import sys
    p = sys.argv[1] if len(sys.argv) > 1 else None
    if p is None:
        print("usage: python capture_analysis.py <raw.txt>")
        sys.exit(0)
    r = analyze_file(p)
    out = os.path.splitext(p)[0] + "_对比.png"
    with open(out, "wb") as f:
        f.write(r["png"])
    print("IMU:", r["imu"])
    print("平台:", r["platform"])
    print("->", out)
