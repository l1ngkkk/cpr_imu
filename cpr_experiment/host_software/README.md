# PC 上位机与离线分析（host_software）

运行环境：Windows + Python 3（建议带 `tkinter`、`pyserial`、`numpy`、`scipy`、`matplotlib`、`bleak`）；语音使用 Windows `System.Speech`（`voice_tts.py`，中文 Huihui）。

## `host_ui.py`（ESP 上位机，推荐）
- 链路：ESP 串口（COMx 115200）或 ESP 蓝牙 NUS（`IMU-CPR-…`，可扫描或手填地址）；平台蓝牙 `bt_pd`（默认地址 `24:D5:FA:B8:78:AF`，按需改）。
- 采集流程：填体重（30–150kg，必填；为空则取消并语音“请输入体重”）→ 开始采集 → 语音“请准备，将手轻放在假人上” → 5s → 语音“开始按压”说完后发 `wt N` + `start N` 并开始计时 → 到时自动 `stop`、语音“时间到”，平台曲线按设定时长截断。
- 显示：平台 vs ESP 完整深度曲线（ESP 连续曲线由板端回传），ESP 回弹顶点绿点，大字号当前/平均深度，表格：按压次数、频率、平均深度、深度合格率、回弹合格率、回弹残余均值、**逐拍深度 MAE mm**。
- 逐拍 MAE：`#SOLVED` 逐拍深度与平台分拍深度按 `t_bot` 最近邻 ±0.15s 匹配，取 `mean(|ESP-平台|)`；本次采集未连接平台时不计算（表格 `—`，并给 ESP 发 `mae off`，ESP 结果页显示 `MAE --`）；匹配拍数不足也不计算。
- 保存：默认 `host_software/raw_data/esp_raw_<时间>.txt`，10 列 `t_ms,ax,ay,az,gx,gy,gz,temp,bt_pd_mm,bt_blow_ml`，文件头含 `wt_kg/duration_s/platform/link` 等；收到 `#RAW_END` 后在文件末尾追加 `# ===== ESP 板载解算结果 =====` 段（`#SOLVED/#RECOIL/#CURVE_*/#SESSION`）；`capture_analysis.load_capture()` 可忽略 `#` 行读回。
- 图片保存：同 raw 目录、同文件名前缀 `esp_raw_<时间>.png`，不弹文件框。
- 防截断：停止后若仍有数据持续到达会继续等待（仅当 12s 无任何新行才兜底收尾）；`#RAWB/#CURVEB` 解码兼容每行 8/10 帧、10/20 点。

## `serial_logger.py`（旧 STM32 直连上位机）
保留旧流程：STM32 通过 USB CDC/串口或旧蓝牙直连，支持 LSM6DSV / WT9011DCL 双路、平台 `bt_pd`、语音播报与 `capture_analysis` 出图；用于 `stm32_firmware` 直接连 PC 的场景。

## 离线解算与训练
- `capture_analysis.py`：`load_capture()` 读取 8 列或 10 列 raw（含 `# format:` / `wt_kg=`）；`extract_beats()` 切拍与 26 特征；`imu_beats()` 调用 `model_depth()` 做 27 维 Ridge 深度头+残差头并重建曲线（与 ESP `solve.c` 同口径）；`platform_beats()`/`_metrics()`/`make_figure()`/`analyze_file()`。
- `depth_model_weights.py`：当前冻结权重（2026-12-28 重训；float32 常量；`META` 含 LOSO 指标）；改权重后运行 `../esp32_firmware/tools/export_weights.py` 生成 ESP 头文件。
- `train_depth_model.py`：离线重训脚本（sklearn Ridge，LOSO 按人留一；依赖数据集 CSV/原始文件，未随仓库上传）；`adv_features.py / cprlib.py / run_eval.py` 为其依赖。
- `ble_reader.py`：平台蓝牙协议（NUS UUID；`<PD=pd1,...,pdn|XY>`/`<Blow=..>` 约 20Hz，展开为时间序列并插值 `sample_at`）；`voice_tts.py` 语音；`wt9011_reader.py`/`wt_ble_reader.py` 旧 WT9011 支持。
