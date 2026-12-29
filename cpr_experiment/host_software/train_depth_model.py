# -*- coding: utf-8 -*-
"""
train_depth_model.py —— 合并数据集重训纯 IMU 深度模型并固化权重
================================================================
数据集 = 97 组主队列（data_raw）+ 11/26 胸面 8 组 + 11/30 新采集（本目录 txt）。
特征   = S0~S6 + duty/g_ratio/rate + 16 逐拍新物理特征 + 体重（27 维）。
         体重：97 组真值；外部按 80 kg 假设（用户指定）。不含 red（上游泄漏）。
模型   = Ridge(alpha=10)，标准化在训练折内；LOSO 按人做诚实泛化评估。
产出   = depth_model_weights.py（MU/SD/COEF/INTERCEPT，供 capture_analysis 部署）
         out/train_figs/<组>_对比.png（逐组曲线+指标对比图，训练集 in-sample 披露）
         训练报告_CPR_IMU_20261130.md

运行：D:\\Anaconda3\\envs\\elec\\python.exe train_depth_model.py
（sklearn 在受限环境需 OMP_NUM_THREADS=1 / LOKY_MAX_CPU_COUNT=1）
"""
import io
import os
import sys
import glob
import datetime
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "data_raw"))
import capture_analysis as ca
import cprlib as L
from adv_features import load_raw
from run_eval import list_pairs
from sklearn.linear_model import Ridge
from sklearn.model_selection import LeaveOneGroupOut

ALPHA = 10.0
# 深度头训练集截止（用户要求深度冻结在 4006 拍、不含 201728）；残差头用全量。
# 将来深度要纳入新数据时改 None 或换截止串；CLI --depth-exclude= 可覆盖。
DEPTH_EXCLUDE = "201728"
FIGD = os.path.join(HERE, "out", "train_figs")
os.makedirs(FIGD, exist_ok=True)

EXT_1126 = ["lsm6dsv_raw_20261126_100033.txt", "lsm6dsv_raw_20261126_100033_2.txt",
            "lsm6dsv_raw_20261126_100033_2_2.txt", "lsm6dsv_raw_20261126_102645.txt",
            "lsm6dsv_raw_20261126_102645_2.txt", "lsm6dsv_raw_20261126_105611.txt",
            "lsm6dsv_raw_20261126_105611_2.txt", "lsm6dsv_raw_20261126_105611_2_2.txt"]


def _ok_beat(b):
    if not (0.25 <= b["T"] <= 1.5):
        return False
    if not np.isfinite(b.get("raw_stroke", np.nan)) or b["raw_stroke"] < 5.0:
        return False
    for c in ca.SM:
        v = b.get(c, np.nan)
        if not np.isfinite(v) or v <= 1:
            return False
    return True


def cohort_rows():
    """97 组：直接用 opt_beats + adv_beat_features（与 adv 管线同口径）+ 真值体重"""
    bdf = pd.read_csv(os.path.join(ROOT, "data_raw", "out", "opt_beats.csv"))
    abf = pd.read_csv(os.path.join(HERE, "out", "adv_beat_features.csv"))
    ses = pd.read_csv(os.path.join(ROOT, "data_raw", "out", "sessions2.csv"))
    for df in (bdf, abf, ses):
        df["key"] = df["key"].astype(str)
        df["take"] = df["take"].astype(int)
    bdf["imu_beat"] = bdf["imu_beat"].astype(int)
    abf["imu_beat"] = abf["imu_beat"].astype(int)
    keep = ["key", "take", "imu_beat"] + [c for c in ca.BEAT_NEW if c in abf]
    m = bdf.merge(abf[keep], on=["key", "take", "imu_beat"], how="left")
    m = m.merge(ses[["key", "take", "wt"]], on=["key", "take"], how="left")
    rows = []
    for r in m.itertuples():
        b = {c: getattr(r, c, np.nan) for c in ca.FEATURES}
        b["raw_stroke"] = b["S1"]
        b["T"] = 60.0 / b["rate"] if b["rate"] else np.nan
        if not np.isfinite(r.pa) or not _ok_beat(b):
            continue
        b["wt"] = float(r.wt) if np.isfinite(r.wt) else 60.5
        b["stroke_phys"] = b["S1"] * (1 + 1 / (4 * (b["rate"] / 60.0) ** 2))
        b["res"] = (float(r.pa) - float(r.pt)
                    if np.isfinite(r.pt) else np.nan)
        b.update(pa=float(r.pa), person=str(r.person),
                 group="%s_%d" % (r.key, r.take), subset="97")
        rows.append(b)
    return rows


def ext_rows():
    """11/26 胸面 + 11/30：现提特征，真值 pa 取 bt_pd 峰（时间最近匹配）"""
    files = [(f, "1126") for f in EXT_1126]
    files += [(os.path.basename(f), "1130")
              for f in sorted(glob.glob(os.path.join(HERE, "lsm6dsv_raw_20261130_*.txt")))]
    rows = []
    match_stat = []
    for name, tag in files:
        path = os.path.join(HERE, name)
        if not os.path.exists(path):
            print("  [skip] 缺文件", name)
            continue
        t, acc, gyr, pd_, meta = ca.load_capture(path)
        beats, _sess = ca.extract_beats(t, acc, gyr, meta["fs"])
        plat = ca.platform_beats(t, pd_)
        if plat is None:
            print("  [skip] 无平台真值", name)
            continue
        ptb = np.array([p["t_bot"] for p in plat])
        n_match = 0
        for b in beats:
            if not _ok_beat(b):
                continue
            j = int(np.argmin(np.abs(ptb - b["t_bot"])))
            if abs(ptb[j] - b["t_bot"]) > 0.35:
                continue
            b2 = dict(b)
            b2["wt"] = 80.0      # 用户指定：11/26 与 11/30 受试者约 80 kg
            b2["res"] = float(plat[j]["depth"] - plat[j]["stroke"])
            b2.update(pa=float(plat[j]["depth"]), person="ext_self",
                      group=os.path.splitext(name)[0], subset=tag)
            rows.append(b2)
            n_match += 1
        match_stat.append((name, len(beats), n_match))
        print("  %s: 拍 %d, 匹配真值 %d" % (name, len(beats), n_match))
    return rows, match_stat


def loso_predict(X, y, persons):
    pred = np.full(len(y), np.nan)
    for tr, te in LeaveOneGroupOut().split(X, y, persons):
        if len(tr) < 100:
            continue
        mu, sd = X[tr].mean(0), X[tr].std(0) + 1e-9
        m = Ridge(alpha=ALPHA).fit((X[tr] - mu) / sd, y[tr])
        pred[te] = m.predict((X[te] - mu) / sd)
    return pred


def mae_report(rows, pred):
    df = pd.DataFrame(rows)
    df["pred"] = pred
    out = []
    good = np.isfinite(pred)
    out.append(("全体", good.sum(),
                np.mean(np.abs(pred[good] - df.pa.values[good])),
                _group_mae(df[good])))
    for sub in ("97", "1126", "1130"):
        sel = (df.subset == sub).values & good
        if sel.sum():
            out.append((sub, sel.sum(),
                        np.mean(np.abs(pred[sel] - df.pa.values[sel])),
                        _group_mae(df[sel])))
    return out


def _group_mae(df):
    g = df.groupby("group").agg(pm=("pred", "mean"), tm=("pa", "mean"))
    return float(np.mean(np.abs(g.pm - g.tm)))


def make_all_figs(rows):
    """逐组对比图（部署模型，in-sample 披露）；返回张数"""
    nfig = 0
    pairs = dict(((k, t), (f, p)) for (k, t, f, p) in list_pairs())
    lag_tab = {}
    wt_tab = {}
    ses = pd.read_csv(os.path.join(ROOT, "data_raw", "out", "sessions2.csv"))
    for r in ses.itertuples():
        wt_tab[(str(r.key), int(r.take))] = float(r.wt)
    bp_path = os.path.join(ROOT, "data_raw", "out", "beats.csv")
    if os.path.exists(bp_path):
        bdf = pd.read_csv(bp_path)
        for (k, t), gg in bdf.groupby(["key", "take"]):
            lag_tab[(str(k), int(t))] = float(gg["lag_s"].median())
    done_groups = set()
    for r in rows:
        g = r["group"]
        if g in done_groups:
            continue
        done_groups.add(g)
        sub = r["subset"]
        if sub == "97":
            key, take = g.rsplit("_", 1)
            if (key, int(take)) not in pairs:
                continue
            fi, fp = pairs[(key, int(take))]
            loaded = load_raw(fi)
            if loaded is None:
                continue
            t, acc, gyr = loaded
            fs = 1.0 / np.median(np.diff(t))
            mn_t, mn_v, _ct, _cv, _pk = L.load_platform(fp)
            if len(mn_t) < 30:
                continue
            lag = lag_tab.get((key, int(take)), 0.0)
            pd_ = np.interp(t + lag, mn_t, mn_v)
            meta = {"device": "LSM6DSV", "fs": fs, "n": len(t),
                    "duration": t[-1] - t[0]}
            name = g
            wt = wt_tab.get((key, int(take)), 60.5)
        else:
            path = os.path.join(HERE, g + ".txt")
            t, acc, gyr, pd_, meta = ca.load_capture(path)
            fs = meta["fs"]
            if pd_ is None:
                continue
            name = g
            wt = 80.0
        beats, curve, reb_pts = ca.imu_beats(t, acc, gyr, fs, wt=wt)
        imu_m = ca._metrics(beats, ca.IMU_LO, ca.IMU_HI, ca.IMU_REC)
        plat = ca.platform_beats(t, pd_)
        plat_m = (ca._metrics(plat, ca.PLAT_LO, ca.PLAT_HI, ca.PLAT_REC)
                  if plat is not None else None)
        png = ca.make_figure(t, curve, imu_m, pd_, plat_m, meta, name + ".txt",
                             extra_note="本组属训练集（in-sample）；LOSO 泛化误差见训练报告。",
                             reb_pts=reb_pts)
        with open(os.path.join(FIGD, name + "_对比.png"), "wb") as f:
            f.write(png)
        nfig += 1
    return nfig


def main():
    print("# 合并数据集重训（Ridge alpha=%.0f, 27 特征含体重, LOSO 按人）" % ALPHA)
    rows = cohort_rows()
    print("97 组队列：%d 拍 / %d 组" % (len(rows), len(set(r["group"] for r in rows))))
    erows, match_stat = ext_rows()
    print("外部：%d 拍 / %d 组" % (len(erows), len(set(r["group"] for r in erows))))
    rows += erows

    if "--figs" in sys.argv:
        import depth_model_weights as W
        ca.W = W
        n = make_all_figs(rows)
        print("-> out/train_figs/ %d 张对比图（--figs：权重未变）" % n)
        return

    X = ca.feature_matrix(rows)
    y = np.array([r["pa"] for r in rows])
    persons = np.array([r["person"] for r in rows])
    groups = np.array([r["group"] for r in rows])
    print("合计 %d 拍 / %d 组 / %d 人（外部合并为 ext_self）" %
          (len(rows), len(set(groups)), len(set(persons))))

    pred = loso_predict(X, y, persons)
    rep = mae_report(rows, pred)
    print("\n| 子集 | 拍数 | 逐拍MAE | 组MAE | (LOSO 泛化)")
    print("|---|---:|---:|---:|")
    for nm, n, b, g in rep:
        print("| %s | %d | %.3f | %.3f |" % (nm, n, b, g))

    # 物理链对照（同批拍）
    phys = np.array([r["stroke_phys"] + ca.X0 if "stroke_phys" in r
                     else r["S1"] * (1 + 1 / (4 * (r["rate"] / 60) ** 2)) + ca.X0
                     for r in rows])
    gp = pd.DataFrame(dict(p=phys, t=y, g=groups)).groupby("g").agg(
        pm=("p", "mean"), tm=("t", "mean"))
    print("\n物理链对照（无训练）：逐拍MAE %.3f / 组MAE %.3f" %
          (np.mean(np.abs(phys - y)), np.mean(np.abs(gp.pm - gp.tm))))

    # ---- 全量训练 → 冻结权重（RT 兜底阈值在出图收集 rtS 后回填）----
    wp = os.path.join(HERE, "depth_model_weights.py")
    excl = next((a.split("=", 1)[1] for a in sys.argv
                 if a.startswith("--depth-exclude=")), DEPTH_EXCLUDE)
    if "--freeze-depth" in sys.argv and os.path.exists(wp) and excl is None:
        import depth_model_weights as Wold
        mu = np.asarray(Wold.MU, float)
        sd = np.asarray(Wold.SD, float)
        coef = np.asarray(Wold.COEF, float)
        intercept = float(Wold.INTERCEPT)
        print("# --freeze-depth：深度头沿用现有冻结权重，仅训练残差头")
    else:
        mask = (np.ones(len(rows), bool) if excl is None
                else np.array([excl not in r["group"] for r in rows]))
        mu, sd = X[mask].mean(0), X[mask].std(0) + 1e-9
        _f = Ridge(alpha=ALPHA).fit((X[mask] - mu) / sd, y[mask])
        coef, intercept = _f.coef_, float(_f.intercept_)
        if excl is not None:
            print("# 深度头训练集排除含 '%s' 的组 (n=%d)，残差头用全量"
                  % (excl, int(mask.sum())))

    # ---- 回弹残余独立预测头（只服务回弹/绿点；深度头系数不动）----
    sub = np.array([r["subset"] for r in rows])
    yres = np.array([r.get("res", np.nan) for r in rows])
    okres = np.isfinite(yres)
    final_res = Ridge(alpha=ALPHA).fit((X[okres] - mu) / sd, yres[okres])
    stroke_arr = np.array([r.get("stroke_phys", np.nan) for r in rows])
    old_res = pred - stroke_arr
    pr_res = np.full(len(y), np.nan)
    for tr, te in LeaveOneGroupOut().split(X, yres, persons):
        tr2 = tr[okres[tr]]
        te2 = te[okres[te]]
        if len(tr2) < 100 or len(te2) == 0:
            continue
        m2, s2 = X[tr2].mean(0), X[tr2].std(0) + 1e-9
        pr_res[te2] = Ridge(alpha=ALPHA).fit(
            (X[tr2] - m2) / s2, yres[tr2]).predict((X[te2] - m2) / s2)
    res_rep = []
    print("\n回弹残余 LOSO MAE（vs 真值残余）：")
    for nm, sel in [("97", sub == "97"), ("1126", sub == "1126"),
                    ("1130", sub == "1130"), ("全体", sub != "")]:
        s2 = sel & okres & np.isfinite(pr_res) & np.isfinite(old_res)
        if s2.sum():
            o = float(np.mean(np.abs(old_res[s2] - yres[s2])))
            n = float(np.mean(np.abs(pr_res[s2] - yres[s2])))
            res_rep.append((nm, o, n, int(s2.sum())))
            print("  %s: 差值法 %.2f -> 残差头 %.2f mm (n=%d)"
                  % (nm, o, n, s2.sum()))

    import types
    Wobj = types.SimpleNamespace(
        MU=mu, SD=sd, COEF=coef, INTERCEPT=intercept,
        RES_COEF=final_res.coef_, RES_INTERCEPT=float(final_res.intercept_),
        FEATURES=ca.MODEL_FEATURES)
    ca.W = Wobj

    nfig = make_all_figs(rows)
    print("-> out/train_figs/ %d 张对比图" % nfig)

    wp = os.path.join(HERE, "depth_model_weights.py")
    with io.open(wp, "w", encoding="utf-8") as f:
        f.write("# -*- coding: utf-8 -*-\n")
        f.write('"""冻结权重：train_depth_model.py 生成于 %s。\n'
                % datetime.datetime.now().strftime("%Y-%m-%d %H:%M"))
        f.write("数据集=97组+11/26胸面8组+11/30新采集；Ridge alpha=10；27 特征(26信号+体重)。\n")
        f.write("体重：97组用真值；外部按 80 kg 假设（用户指定）。\n")
        f.write("LOSO 泛化：逐拍MAE %.3f / 组MAE %.3f（全体）。\n" % (rep[0][2], rep[0][3]))
        f.write("极端兜底(rtS阈值法)：试验零效果已回退，记录见 out/extreme_check.txt。\n")
        f.write("部署：capture_analysis.model_depth；运行时不用平台数据、无逐组标定。\n\"\"\"\n")
        f.write("FEATURES = %r\n" % (ca.MODEL_FEATURES,))
        f.write("MU = %r\n" % [float(v) for v in mu])
        f.write("SD = %r\n" % [float(v) for v in sd])
        f.write("COEF = %r\n" % [float(v) for v in coef])
        f.write("INTERCEPT = %r\n" % intercept)
        f.write("RES_COEF = %r\n" % [float(v) for v in final_res.coef_])
        f.write("RES_INTERCEPT = %r\n" % float(final_res.intercept_))
        f.write("META = %r\n" % {
            "date": datetime.datetime.now().strftime("%Y-%m-%d %H:%M"),
            "n_beats": len(rows), "n_groups": len(set(groups)),
            "n_persons": len(set(persons)), "alpha": ALPHA,
            "loso_beat_mae": float(rep[0][2]), "loso_group_mae": float(rep[0][3]),
            "subsets": {nm: [int(n), float(b), float(g)] for nm, n, b, g in rep},
        })
    print("-> depth_model_weights.py")

    # ---- 报告 ----
    lines = ["# 纯 IMU 深度模型重训报告（2026-11-30）", "",
             "> 数据集：97 组主队列 + 11/26 胸面 8 组 + 11/30 新采集 %d 组" %
             len(set(r["group"] for r in erows)),
             "> 特征：S0~S6 + duty/g_ratio/rate + 16 逐拍 NEW + 体重（27 维；无 red）",
             "> 体重：97 组用 sessions2 真值；11/26 与 11/30 按 80 kg 假设（用户指定）",
             "> 模型：Ridge(alpha=10)，折内标准化；LOSO 按人（外部 13 组合并为 ext_self）",
             "> 部署：depth_model_weights.py 冻结权重；运行时零平台输入、无逐人/逐组标定", "",
             "## LOSO 泛化（诚实口径）", "",
             "| 子集 | 拍数 | 逐拍MAE | 组MAE |", "|---|---:|---:|---:|"]
    for nm, n, b, g in rep:
        lines.append("| %s | %d | %.3f | %.3f |" % (nm, n, b, g))
    lines += ["", "物理链对照（无训练）：逐拍MAE %.3f / 组MAE %.3f" %
              (np.mean(np.abs(phys - y)), np.mean(np.abs(gp.pm - gp.tm))), "",
              "## 回弹残余头（LOSO，vs 真值残余）", "",
              "| 子集 | 差值法 MAE | 残差头 MAE | n |", "|---|---:|---:|---:|"]
    for nm, o, n, cnt in res_rep:
        lines.append("| %s | %.2f | %.2f | %d |" % (nm, o, n, cnt))
    lines += ["", "残差头只服务回弹判定与绿点；深度头系数与深度指标不受影响。", "",
              "## 外部真值匹配", ""]
    for name, nb, nm in match_stat:
        lines.append("- %s：IMU 拍 %d，匹配平台真值 %d" % (name, nb, nm))
    lines += ["", "## 披露", "",
              "- 对比图（out/train_figs/）为部署模型在训练集上的 in-sample 结果，仅作展示；",
              "  泛化能力以 LOSO 数字为准。",
              "- 外部真值 pa 取 bt_pd 峰（±0.35 s 最近匹配），口径比主队列参考标签粗。",
              "- 不含 ht/bmi/sex：与体重共线、无额外贡献；体重为唯一身体输入。",
              "- 外部体重按 80 kg 假设（用户告知受试者约 80），非实测。",
              "- 回弹残余（IMU）= 深度−物理行程，绝对零点不可观测，偏乐观。", ""]
    with io.open(os.path.join(HERE, "训练报告_CPR_IMU_20261130.md"), "w",
                 encoding="utf-8") as f:
        f.write("\n".join(lines))
    print("-> 训练报告_CPR_IMU_20261130.md")


if __name__ == "__main__":
    main()
