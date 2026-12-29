# -*- coding: utf-8 -*-
"""
批量评估：编号配对 + 信号自对齐 + 多算法横评
==========================================
配对规则：只按编号（文件名前 5 位）+ 组内时间顺序，k 对 k。忽略墙上时钟。
对齐规则：用"活动区间"做互相关对齐（两边都是"静置→按压→静置"的结构）。
质量闸门：对齐后波形相关系数 < 0.6 的组直接标为不可靠，可从统计里剔除。
"""
import os
import io
import re
import sys
import csv
import collections
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cprlib as L

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)
FS_GRID = 50.0


def list_pairs():
    imu = collections.defaultdict(list)
    for fn in sorted(os.listdir(L.IMU_DIR)):
        if fn.endswith(".txt") and re.match(r"^\d+", fn):
            imu[re.match(r"^(\d+)", fn).group(1)].append(fn)
    pla = collections.defaultdict(list)
    for fn in sorted(os.listdir(L.CSV_DIR)):
        if fn.endswith(".csv") and re.match(r"^\d+_", fn):
            pla[re.match(r"^(\d+)_", fn).group(1)].append(fn)

    pairs = []
    for k in sorted(imu, key=int):
        a = sorted(imu[k], key=lambda f: (len(f), f))          # 20060.txt 先于 20060_2.txt
        b = sorted(pla.get(k, []))                              # 文件名含时间戳，字典序即时间序
        for i in range(min(len(a), len(b))):
            pairs.append((k, i + 1, os.path.join(L.IMU_DIR, a[i]), os.path.join(L.CSV_DIR, b[i])))
    return pairs


def envelope(t, x, fs, smooth=0.15):
    """低通后的包络"""
    e = np.abs(x)
    w = max(1, int(smooth * fs))
    k = np.ones(w) / w
    return np.convolve(e, k, mode="same")


def activity_onsets(ti, ei, tp, ep):
    """两边的活动起点（阈值的 30%）"""
    def onset(t, e):
        thr = 0.30 * (e.max() - np.median(e))
        idx = np.where(e > np.median(e) + thr)[0]
        return t[idx[0]] if len(idx) else t[0]
    return onset(ti, ei), onset(tp, ep)


def resample(t, x, t0, t1, fs=FS_GRID):
    g = np.arange(t0, t1, 1.0 / fs)
    return g, np.interp(g, t, x)


def align(ti, ei, tp, ep):
    """对齐：先按活动起点粗对齐，再在 ±2 s 内用包络互相关精调"""
    oi, op = activity_onsets(ti, ei, tp, ep)
    t0 = max(ti[0], tp[0])
    t1 = min(ti[-1], tp[-1])
    if t1 - t0 < 5:
        return None
    g, y = resample(ti, ei, t0, t1)
    _, p = resample(tp, ep, t0, t1)
    y = y - y.mean(); p = p - p.mean()
    if y.std() < 1e-9 or p.std() < 1e-9:
        return None
    best, blag = -2, 0
    for lag in np.arange(-2.0, 2.01, 0.02):
        pp = np.interp(g + lag, g, p)
        r = float(np.corrcoef(y, pp)[0, 1])
        if r > best:
            best, blag = r, lag
    return dict(lag=blag, r=best, onset_i=oi, onset_p=op, overlap=t1 - t0)


def pad_cycles(t, v, min_amp=8.0):
    """压力垫：按阈值跨越切分周期，返回 (t_top, t_bot, travel)"""
    if len(v) < 50:
        return np.zeros((0, 3))
    base = np.percentile(v, 5)
    thr = base + 0.35 * (np.percentile(v, 99) - base)
    out = []
    n = len(v)
    above = v > thr
    i = 0
    while i < n:
        if above[i] and (i == 0 or not above[i - 1]):
            k = i - 1
            while k > max(0, i - 60) and v[k] > v[k + 1]:
                k -= 1
            k = max(k, 0)
            k2 = i
            while k2 < min(n - 1, i + 90) and v[k2 + 1] >= v[k2]:
                k2 += 1
            if v[k2] - v[k] >= min_amp:
                out.append((t[k], t[k2], v[k2] - v[k]))
            i = k2 + 1
        else:
            i += 1
    return np.array(out)


def main():
    pairs = list_pairs()
    print("按编号配对：%d 组" % len(pairs))

    rows = []
    for (key, take, f_imu, f_csv) in pairs:
        try:
            data, meta = L.load_imu(f_imu)
            if data is None:
                rows.append((key, take, None, "IMU样本不足", None))
                continue
            t_ms, acc = data
            fs = 1000.0 / np.median(np.diff(t_ms))
            if not (60 < fs < 300):
                rows.append((key, take, None, "采样率异常", None))
                continue
            ti = t_ms / 1000.0
            av = L.vertical_acc(acc, fs)
            bp = L.bandpass(av, fs)
            v, d = L.leaky(av, fs)
            ei = envelope(ti, bp, fs)

            mn_t, mn_v, cam_t, cam_v, pk = L.load_platform(f_csv)
            if len(mn_v) < 100:
                rows.append((key, take, None, "平台垫数据不足", None))
                continue
            ep = envelope(mn_t, mn_v - np.percentile(mn_v, 5), 20.0, 0.2)

            al = align(ti, ei, mn_t, ep)
            if al is None:
                rows.append((key, take, None, "对齐失败", None))
                continue

            cyc = L.cycles(L.events_from(v, fs))
            est = L.est_all(av, bp, d, v, fs, cyc)
            pc = pad_cycles(mn_t, mn_v)
            rows.append((key, take, None, "ok", dict(
                fs=fs, ti=ti, est=est, pad=pc, al=al, n_imu=len(est), n_pad=len(pc),
                dur=ti[-1] - ti[0], mn_t=mn_t, mn_v=mn_v)))
        except Exception as e:
            rows.append((key, take, None, "异常:%s" % e, None))

    ok = [r for r in rows if r[3] == "ok"]
    print("成功解析：%d 组；失败 %d 组" % (len(ok), len(rows) - len(ok)))
    bad = collections.Counter(r[3] for r in rows if r[3] != "ok")
    for k, n in bad.items():
        print("   %-16s %d" % (k, n))
    print("")
    print("对齐质量 r 分布：")
    rr = np.array([r[4]["al"]["r"] for r in ok])
    print("   中位 %.3f, 最小 %.3f, r>0.6 的组数 %d/%d"
          % (np.median(rr), rr.min(), (rr > 0.6).sum(), len(rr)))

    # 保存中间结果供后续分析
    import pickle
    with open(os.path.join(OUT, "eval_raw.pkl"), "wb") as f:
        pickle.dump([(r[0], r[1], {kk: vv for kk, vv in r[4].items()
                                   if kk in ("fs", "est", "pad", "al", "n_imu", "n_pad", "dur")})
                     for r in ok], f)
    print("中间结果: out/eval_raw.pkl")


if __name__ == "__main__":
    main()
