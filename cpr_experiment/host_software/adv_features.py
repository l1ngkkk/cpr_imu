# -*- coding: utf-8 -*-
"""
adv_features.py —— 新物理特征提取（陀螺仪 + 回弹力学 + 三轴信息）
================================================================
目标：找到能预测"组间增益 gain=pt/rt"的新特征，从而修正绝对深度。
已有特征（anthro/shape）与 gain 相关 ~0.5；本脚本检验陀螺仪/回弹是否提供增量信息。

输出: out/adv_session_features.csv  (97 组 × 新特征)
      out/adv_beat_features.csv     (2766 拍 × 新特征)
"""
import io, os, sys, csv
import numpy as np
from scipy.signal import lfilter, butter, sosfiltfilt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "data_raw", "out")
sys.path.insert(0, os.path.join(ROOT, "data_raw"))
import cprlib as L
from run_eval import list_pairs

ACC_LSB = 0.122            # mg/LSB
GYRO_LSB = 0.0175 * np.pi / 180.0   # rad/s per LSB (±500 dps)
G = 9.80665


def load_raw(path):
    t, acc, gyr = [], [], []
    with io.open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            p = s.split(",")
            if len(p) < 7:
                continue
            try:
                v = [int(x) for x in p[:7]]
            except ValueError:
                continue
            t.append(v[0]); acc.append(v[1:4]); gyr.append(v[4:7])
    if len(t) < 50:
        return None
    t = np.array(t, float) / 1000.0
    acc = np.array(acc, float) * ACC_LSB       # mg
    gyr = np.array(gyr, float) * GYRO_LSB      # rad/s
    return t, acc, gyr


def leaky_fast(av, fs, f0=0.5):
    w0 = 2 * np.pi * f0; dt = 1.0 / fs
    a1 = 1.0 - w0 * dt
    v = lfilter([G * dt], [1.0, -a1], av)
    d = lfilter([dt], [1.0, -a1], v)
    return v, d


def gyro_bias(gyr, acc, fs, nsec=2.0):
    n = min(len(gyr), int(nsec * fs))
    m = np.linalg.norm(acc[:n], axis=1)
    ok = np.abs(m - 1000.0) < 60.0
    if ok.sum() > n * 0.4:
        return np.median(gyr[:n][ok], axis=0)
    return np.median(gyr[:n], axis=0)


def tilt_from_gyro(gyr, acc, fs):
    """互补滤波估倾角变化（相对初始），返回 tilt(t) 标量（绕水平轴的角度, rad）
    用加速度低频定重力方向，陀螺高频传播。这里只关心按压频段的倾角波动。"""
    n = len(gyr); dt = 1.0 / fs
    # 重力方向（加速度 EMA, tau=1s）
    u = np.zeros((n, 3))
    a = 1.0 / (1.0 * fs + 1.0)
    uu = acc[0] / max(np.linalg.norm(acc[0]), 1e-9)
    for i in range(n):
        m = np.linalg.norm(acc[i])
        if m > 1:
            uu = uu + a * (acc[i] / m - uu)
            uu /= max(np.linalg.norm(uu), 1e-9)
        u[i] = uu
    # 陀螺传播倾角：只取垂直于重力的角速度分量（绕水平轴）
    # ω_perp = ω - (ω·u)u  （去掉绕竖直轴的 yaw）
    wdot = np.einsum('ij,ij->i', gyr, u)
    wperp = gyr - wdot[:, None] * u
    wmag = np.linalg.norm(wperp, axis=1)
    # 积分得角度，再高通去漂移（0.3 Hz）
    ang = np.cumsum(wmag) * dt
    sos = butter(2, 0.3, btype='high', fs=fs, output='sos')
    ang_hp = sosfiltfilt(sos, ang)
    return ang_hp, u, wmag


def beat_features(acc, gyr, av, v, d, fs, cyc, u):
    """逐拍新特征"""
    rows = []
    gmag = np.linalg.norm(gyr, axis=1)
    amag = np.linalg.norm(acc, axis=1)
    # 水平加速度（垂直于重力）
    adot = np.einsum('ij,ij->i', acc, u)
    ahoriz = np.sqrt(np.maximum(amag**2 - adot**2, 0))
    for (i0, i1, i2) in cyc:
        n = i2 - i0 + 1
        if n < 12:
            continue
        T = n / fs
        gseg = gyr[i0:i2+1]; aseg = acc[i0:i2+1]
        gm = gmag[i0:i2+1]; ah = ahoriz[i0:i2+1]
        avseg = av[i0:i2+1]
        # 陀螺特征
        g_rms = float(np.sqrt(np.mean(gm**2)))
        g_peak = float(gm.max())
        g_int = float(np.sum(gm) / fs)          # 总角路程 (rad)
        # 逐轴陀螺 RMS
        gx_rms = float(np.sqrt(np.mean(gseg[:,0]**2)))
        gy_rms = float(np.sqrt(np.mean(gseg[:,1]**2)))
        gz_rms = float(np.sqrt(np.mean(gseg[:,2]**2)))
        # 水平加速度特征
        ah_rms = float(np.sqrt(np.mean(ah**2)))
        ah_peak = float(ah.max())
        # 竖直加速度 RMS
        av_rms = float(np.sqrt(np.mean(avseg**2)))
        # 旋转/平移能量比
        rot_trans = g_rms / (av_rms / G + 1e-9)   # (rad/s) / (m/s2 / g)
        # 行程（leaky 平滑 max-min）
        ns = max(3, int(0.10 * fs))
        dds = np.convolve(d, np.ones(ns)/ns, 'same')
        stroke = float(dds[i0:i2+1].max() - dds[i0:i2+1].min())
        # 每拍倾角峰峰（高通积分）
        # 用陀螺幅值积分的峰峰近似
        ang_seg = np.cumsum(gm) / fs
        tilt_pp = float(ang_seg.max() - ang_seg.min())
        # 杠杆臂代理：行程 / 倾角
        lever = stroke / (tilt_pp + 1e-6)
        # 回弹相位特征：i1(谷底)→i2(顶点) 是回弹
        rec = av[i1:i2+1]
        if len(rec) > 6:
            rec_rms = float(np.sqrt(np.mean(rec**2)))
            rec_peak = float(np.abs(rec).max())
            # 回弹衰减率：拟合 log|envelope|
            env = np.abs(rec)
            # 找前两个峰
            from scipy.signal import argrelextrema
            pk = argrelextrema(env, np.greater)[0]
            decay = np.nan
            if len(pk) >= 2:
                t1, t2 = pk[0]/fs, pk[1]/fs
                a1, a2 = env[pk[0]], env[pk[1]]
                if a1 > 1e-6 and a2 > 1e-6 and t2 > t1:
                    decay = float(np.log(a1/a2) / (t2-t1))   # 1/s
            # 回弹过零率（振荡频率代理）
            zc = float(np.sum(np.diff(np.sign(rec)) != 0)) / (len(rec)/fs)
        else:
            rec_rms = rec_peak = decay = zc = np.nan
        rows.append(dict(
            g_rms=g_rms, g_peak=g_peak, g_int=g_int,
            gx_rms=gx_rms, gy_rms=gy_rms, gz_rms=gz_rms,
            ah_rms=ah_rms, ah_peak=ah_peak, av_rms=av_rms,
            rot_trans=rot_trans, tilt_pp=tilt_pp, lever=lever,
            rec_rms=rec_rms, rec_peak=rec_peak, rec_decay=decay, rec_zc=zc,
            stroke=stroke, T=T))
    return rows


def main():
    PAIRS = dict(((k, t), (f, p)) for (k, t, f, p) in list_pairs())
    ses = {}
    with io.open(os.path.join(OUT, "sessions2.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            ses[(r["key"], int(r["take"]))] = r
    # 参考标签（严格队列）
    lab = {}
    with io.open(os.path.join(ROOT, "data_raw", "imu_only_research",
                              "full_evaluation", "reference_labels.csv"),
                 encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            if r["score_eligible"] != "1":
                continue
            try:
                lab[(r["key"], int(r["take"]), int(r["imu_beat"]))] = (
                    float(r["reference_depth_mm"]), float(r["reference_travel_mm"]),
                    float(r["imu_start_s"]))
            except (ValueError, KeyError):
                continue
    keys = sorted(set((k[0], k[1]) for k in lab))
    beat_rows = []; sess_rows = []
    for si, (key, take) in enumerate(keys):
        if (key, take) not in PAIRS:
            continue
        fi, fp = PAIRS[(key, take)]
        loaded = load_raw(fi)
        if loaded is None:
            continue
        t, acc, gyr = loaded
        fs = 1.0 / np.median(np.diff(t))
        bias = gyro_bias(gyr, acc, fs)
        gyr = gyr - bias
        av = L.vertical_acc(acc, fs)
        v, d = leaky_fast(av, fs)
        cyc = L.cycles(L.events_from(v, fs))
        ang, u, wmag = tilt_from_gyro(gyr, acc, fs)
        bf = beat_features(acc, gyr, av, v, d, fs, cyc, u)
        s = ses.get((key, take))
        person = s["person"] if s else str(key)
        # 匹配标签
        matched = []
        for j, (i0, i1, i2) in enumerate(cyc):
            kk = (key, take, j+1)
            if kk not in lab:
                continue
            pa, pt, ts = lab[kk]
            if abs(t[i0] - ts) > 0.03:
                continue
            if j < len(bf):
                rec = dict(bf[j]); rec.update(key=key, take=take, person=person,
                                              imu_beat=j+1, pa=pa, pt=pt)
                matched.append(rec); beat_rows.append(rec)
        if len(matched) < 8:
            continue
        # 组级聚合
        agg = dict(key=key, take=take, person=person, nbeat=len(matched))
        fkeys = [k for k in bf[0].keys()]
        for fk in fkeys:
            vals = np.array([m[fk] for m in matched], float)
            vals = vals[np.isfinite(vals)]
            if len(vals):
                agg[fk+"_mean"] = float(vals.mean())
                agg[fk+"_sd"] = float(vals.std())
                agg[fk+"_med"] = float(np.median(vals))
        # 组级倾角峰峰（整段）
        agg["tilt_session_pp"] = float(ang.max() - ang.min())
        agg["tilt_session_rms"] = float(np.sqrt(np.mean(ang**2)))
        # 真值增益
        paS = np.mean([m["pa"] for m in matched])
        ptS = np.mean([m["pt"] for m in matched])
        rtS = np.mean([m["stroke"] for m in matched])
        agg["paS"] = paS; agg["ptS"] = ptS; agg["rtS"] = rtS
        agg["gain_pt_rt"] = ptS / rtS if rtS > 1 else np.nan
        agg["gain_pa_rt"] = paS / rtS if rtS > 1 else np.nan
        if s:
            for c in ["wt","ht","bmi","bsa","sex","age","rate","duty","g_ratio",
                      "amp1","sharp","skew","t_rise","t_fall","h21","h31","g_rms"]:
                try: agg[c] = float(s[c])
                except: agg[c] = np.nan
        sess_rows.append(agg)
        if (si+1) % 20 == 0:
            print("  %d/%d 会话" % (si+1, len(keys)))
    # 保存
    import pandas as pd
    bdf = pd.DataFrame(beat_rows)
    sdf = pd.DataFrame(sess_rows)
    bdf.to_csv(os.path.join(HERE, "out", "adv_beat_features.csv"), index=False)
    sdf.to_csv(os.path.join(HERE, "out", "adv_session_features.csv"), index=False)
    print("拍级 %d 行, 组级 %d 行" % (len(bdf), len(sdf)))
    # 快速相关分析
    print("\n=== 组级新特征 vs gain_pt_rt 相关 ===")
    g = sdf["gain_pt_rt"].astype(float)
    newcols = [c for c in sdf.columns if c.endswith(("_mean","_med")) and
               any(c.startswith(p) for p in ("g_","gx_","gy_","gz_","ah_","av_","rot_",
                                              "tilt_","lever_","rec_"))]
    cors = []
    for c in newcols:
        x = sdf[c].astype(float)
        ok = np.isfinite(x) & np.isfinite(g)
        if ok.sum() > 20:
            r = np.corrcoef(x[ok], g[ok])[0,1]
            cors.append((abs(r), r, c))
    for _, r, c in sorted(cors, reverse=True)[:25]:
        print("  %+.3f  %s" % (r, c))
    print("\n-> out/adv_session_features.csv, out/adv_beat_features.csv")


if __name__ == "__main__":
    main()
