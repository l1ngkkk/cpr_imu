# CPR-IMU 实验系统（机器学习补偿初版）

本目录为 2026-12 最新版的 CPR 按压质量评估实验系统，包含 **STM32 固件、ESP32 固件、PC 上位机与离线训练/分析脚本**。

系统链路：

```
LSM6DSV（单 IMU，I2C）
        │  STM32F103C8（CubeMX/Keil，USART2 PA2/PA3 115200 8列原始流）
        ▼
ESP32-S3（UART1 GPIO18/17）
  ├─ 采集期：流式物理公式实时切拍（#BEAT / #D，K·S1 + 3.23mm）
  ├─ EOF 后：27 维特征 + 两个冻结 Ridge 模型（深度头 / 回弹残差头）
  │     → #SOLVED / #RECOIL / 曲线 #CURVE_* / #SESSION
  ├─ 原始帧打包（#RAW_START / #RAWB / #RAW_END，base64 每行 10 帧）
  ├─ ST7735 横屏 160×128 UI + 右上角电池（ADC GPIO6，91k/30k 分压）
  └─ BLE NUS（IMU-CPR-xxxxxx）+ UART0 调试串口
        ▼
PC 上位机 host_ui.py
  ├─ ESP 串口 / ESP 蓝牙 二选一 + 平台蓝牙（bt_pd）
  ├─ 实时曲线/大字号深度/语音播报（请准备→5s→开始按压→时间到）
  ├─ 表格：平台 vs ESP（平均深度/合格率/回弹残余/逐拍 MAE）
  └─ 保存 raw（含 bt_pd/bt_blow 参考列 + 末尾板载解算报告）与同名 PNG
```

## 目录结构

```
cpr_experiment/
├── README.md
├── stm32_firmware/        # STM32F103 最新固件（imu_process_04 的代码部分）
│   ├── Core/              # main.c / usart.c / i2c.c / adc.c ...
│   ├── Drivers/           # STM32F1 HAL + CMSIS（必要部分）
│   ├── Middlewares/       # STM32 USB CDC 中间件
│   ├── USB_DEVICE/        # USB CDC 虚拟串口
│   ├── user_process/      # imu_process.c/.h：IMU 驱动与板端算法
│   ├── MDK-ARM/           # Keil 工程（imu_process_01.uvprojx）
│   └── imu_process_01.ioc
├── esp32_firmware/        # ESP32-S3 固件（ESP-IDF v5.4.3）
│   ├── main/              # main.c / solve.c / ble_nus.c / display.c / battery.c / out.c / model_weights.h
│   ├── tools/             # export_weights.py / live_monitor.py
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults
│   └── README.md
└── host_software/         # PC 端：上位机 + 离线解算/训练/权重
    ├── host_ui.py         # 新 ESP 上位机（串口/蓝牙 + 平台蓝牙 + 语音 + 保存）
    ├── serial_logger.py   # STM32 直连旧上位机（保留）
    ├── capture_analysis.py# 离线解算/特征提取/出图（与 ESP 同口径）
    ├── depth_model_weights.py  # 当前冻结权重（float32 常量）
    ├── train_depth_model.py    # 离线重训脚本（需要训练数据集）
    ├── adv_features.py / cprlib.py / run_eval.py
    ├── ble_reader.py / voice_tts.py / wt9011_reader.py / wt_ble_reader.py
    └── README.md
```

## 1. STM32 固件

- MCU：STM32F103C8（Keil MDK / ARMCC 5.06），CubeMX 工程 `imu_process_01.ioc`。
- IMU：单颗 LSM6DSV（I2C，地址自动探测 0x6B/0x6A 中取一颗），ODR≈117–120 Hz，±4g / ±500dps。
- 输出：USART2 实体串口（PA2=TX, PA3=RX，115200），每帧 8 列：`t_ms,ax,ay,az,gx,gy,gz,temp`；USB CDC 可作为虚拟串口。
- 采集协议：上位机/ESP 等待 `# READY` → 发 `S`（或 `1`）开始、`X`（或 `0`）停止、`T<秒>\n` 设置时长（默认 40s）→ `# ACK` → `# BEGIN` → 原始数据 → `# EOF`。
- 本目录只包含固件源码与必要驱动；`imu_process_04` 里的分析脚本、原始数据、历史实验脚本不在此目录，保留下方 `host_software/` 与本地原始工程中。

## 2. ESP32 固件

详见 `esp32_firmware/README.md`，要点：

- ESP32-S3（ESP-IDF v5.4.3）：UART1（GPIO17 TX/GPIO18 RX）接 STM32 USART2；UART0（GPIO43/44）调试控制台。
- 流式实时链：重力 EMA → 0.5s 基线扣除 → 0.5Hz 漏积分 → 速度过零切拍 → 行程 → **物理公式** `K·S1 + 3.23mm`（`#BEAT` / `#D`，不走 ML）。
- EOF 后板端解算 `solve_run()`：
  - 信号处理切拍并提取 **27 维特征**（S0~S6、duty、g_ratio、rate、16 个 NEW 物理特征、wt）；
  - 两个冻结线性 **Ridge** 模型：深度头预测逐拍深度（`#SOLVED` 第 3 列），残差头预测回弹残余（`#SOLVED` 第 4 列 / `#RECOIL`）；
  - 重建连续深度曲线（`#CURVE_START / #CURVEB / #CURVE_END`），最后发 `#SESSION`（拍数/频率/平均深度/深度合格率/回弹合格率/体重）；
  - 随后发 `#RAW_START / #RAWB / #RAW_END`（每帧 16B：uint16 t_ms + 7×int16；base64 每行 10 帧）供上位机落盘训练集。
- UI：ST7735 128×160 横屏 160×128（MADCTL `0xA0`，`rot` 可翻转 180° 并存 NVS），右上角电池图标+百分比+电压（GPIO6 ADC1_CH5，12dB 衰减，上臂 91k / 下臂 30k，分压比 4.033）；采集结束切 `CPR RESULT` 结果页（平均深度/频率/拍数/合格率/逐拍 MAE）。
- BLE：NimBLE NUS（UUID `6e400001/2/3-b5a3-f393-e0a9-e50e24dcca9e`），设备名 `IMU-CPR-<MAC后3字节>`；连接后 RX 写入命令与 UART0 控制台共用 `handle_cmd()`。
- 命令：`sim`、`testraw`（板内嵌样本自检）、`wt N`、`rawon/rawoff`、`start [sec]`、`stop`、`stat`、`bat`、`rot`、`mae X|off`（上位机计算逐拍 MAE 后回写结果页）、`pintest`、`help`。

### 机器学习补偿（当前已部署权重）

- 训练脚本：`host_software/train_depth_model.py`（sklearn Ridge，LOSO 按人评估）；权重导出：`esp32_firmware/tools/export_weights.py` → `main/model_weights.h`（全部常量按 float32 存储，PC/ESP 数值一致）。
- 当前权重日期：2026-12-28；数据：97 组主队列 + 11/26 外采 8 组 + 11/30 新采集 + 12/28 两组完整数据（157 拍，wt=79）= **4437 拍 / 121 组 / 65 人**。
- 深度头：Ridge `alpha=1.0`，27 特征含体重（体重系数正常学习约 0.221 mm/kg，未做人工衰减）；回弹残差头：Ridge `alpha=10.0`。
- 同口径 LOSO（按人留一）：

| 子集 | 拍数 | 逐拍 MAE | 组 MAE |
|---|---:|---:|---:|
| 全体 | 4437 | 4.030 | 3.176 |
| 97 组主队列 | 2764 | 3.418 | 2.919 |
| 11/30 外采 | 978 | 3.972 | 3.314 |
| 12/28 新两组 | 157 | 3.597 | 2.369 |
| 回弹残差头（全体） | 4437 | 3.071 | 2.291 |

- 判据/阈值：深度合格区 平台 50~60mm、ESP 50.5~59.5mm；回弹残余两侧 <15mm；频率 100~120 cpm（表中展示）。
- 已知局限（2026-12 实测）：
  1. 深压 ≥65mm 时 Ridge 向均值收缩，ML 平均偏低约 6mm（物理行程链 `K·S1+3.23` 在该区间反而更接近平台，可后续用于分段校准/特征增强）；
  2. 体重特征影响约 0.221 mm/kg（80kg 相对均值 67kg 约 +2.9mm，55kg 约 -2.7mm），测试时应固定真实体重；
  3. 回弹残余头受训练集绝对零点口径不一致影响（97 组均值约 3.3mm、外部数据 10~15mm），在阈值 15mm 附近判定相关性低，偏乐观。

## 3. PC 上位机（host_software）

### `host_ui.py`（推荐，配 ESP 固件）

- 运行：`python host_ui.py`（需要 Python 3 + `pyserial numpy scipy matplotlib bleak tkinter`；Windows 语音使用 `System.Speech`）。
- 链路：
  - ESP 串口（COMx，115200）或 ESP 蓝牙 NUS（扫描 `IMU-CPR` / 手填 MAC）；
  - 平台蓝牙 `bt_pd`（`ble_reader.py`，20Hz 上报，内部展开并按主机时间插值）。
- 操作流程：必须填体重（30–150kg；为空点开始会取消并语音“请输入体重”）→ 点“开始采集” → 语音“请准备，将手轻放在假人上” → 5s → 语音“开始按压”说完后发送 `wt N` + `start N` 并开始计时 → 到时自动发 `stop` 并按设定时长截断平台曲线；ESP 发回 `#SOLVED/#RECOIL/#CURVE/#SESSION` 画图，随后 `#RAWB` 原始帧落盘，最后把板载解算报告追加到 raw 文件末尾。
- 表格指标：按压次数、频率、平均深度、深度合格率、回弹合格率、回弹残余均值、**逐拍深度 MAE**（ESP 逐拍深度 vs 平台分拍深度，按 t_bot 最近邻 ±0.15s 匹配；**本次采集未连接平台时不计算 MAE**，表格显示 `—`，ESP 结果页显示 `MAE --`）。
- 保存：raw 默认 `host_software/raw_data/esp_raw_<时间>.txt`；图片默认同目录同名 `esp_raw_<时间>.png`，不弹框；`#RAW_END` 后追加 `# ===== ESP 板载解算结果 =====` 段（`#SOLVED/#RECOIL/#CURVE_START/#CURVEB/#CURVE_END/#SESSION`）。
- raw 格式（10 列，`#` 开头为元数据，`capture_analysis.load_capture` 可跳过）：
  ```
  # start=... link=ESP-BLE wt_kg=79 duration_s=40 prep_s=5 platform=connected
  # format: t_ms,ax,ay,az,gx,gy,gz,temp,bt_pd_mm,bt_blow_ml
  t_ms,ax,ay,az,gx,gy,gz,temp,bt_pd_mm,bt_blow_ml
  ```
  `bt_pd_mm/bt_blow_ml` 为平台参考按主机时间插值到每行 IMU 时间；`-1` 表示无平台数据。

### `serial_logger.py`（旧 STM32 直连上位机）

保留原 STM32 直连采集流程（串口/蓝牙 + 平台 bt_pd + 语音 + `capture_analysis` 出图），用于旧版 STM32 直接连 PC 的场景。

### 离线分析与训练

- `capture_analysis.py`：解析 raw、IMU 切拍/27 特征/Ridge 深度与残差头、平台分拍、出图（`analyze_file` 等）。
- `train_depth_model.py`：离线重训（需完整训练集 CSV/原始文件，仓库未上传大数据集）；使用 `sklearn.linear_model.Ridge`，LOSO 按人留一；训练后在 `depth_model_weights.py` 冻结 MU/SD/COEF/INTERCEPT/RES_COEF/RES_INTERCEPT。
- `depth_model_weights.py`：当前部署权重（2026-12-28）。
- `adv_features.py / cprlib.py / run_eval.py`：训练管线依赖的辅助模块。

## 4. 构建与烧录

### STM32

用 Keil MDK 打开 `stm32_firmware/MDK-ARM/imu_process_01.uvprojx`，编译下载（STM32F103C8，SWD）；USART2 接 ESP32-S3 UART1（PA2→GPIO18，PA3→GPIO17，共地），或接 USB-TTL 用 `serial_logger.py`。

### ESP32-S3

```bash
# ESP-IDF v5.4.3（或兼容版本）
cd cpr_experiment/esp32_firmware
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

`sdkconfig.defaults` 已配置 16MB Flash、PSRAM（OCT 80MHz）、NimBLE、ATT MTU 247、任务看门狗 10s 等。权重更新流程：

```bash
cd cpr_experiment
python host_software/train_depth_model.py   # 需要本地训练数据环境，更新 host_software/depth_model_weights.py
python esp32_firmware/tools/export_weights.py  # 生成 esp32_firmware/main/model_weights.h
```

## 5. 已验证结果（2026-12-28/29）

- BLE 全链路 40s 真实数据（`testraw`，4686 帧）：`76 #SOLVED / 76 #RECOIL / 235 #CURVEB(4686 点) / 469 #RAWB(4686 帧) / #SESSION` 全部完整，约 15s；串口模式约 14s、无 WDT。
- 板载 `testraw` vs PC 离线（同一权重）：ESP 55.21mm vs PC 55.14mm（差 0.07mm）。
- UI 端到端：raw 4686 行 + 平台参考列 + 末尾解算结果段；`capture_analysis.load_capture` 可正常读回；逐拍 MAE 与独立复算一致（152213: 3.7mm/77 拍匹配，152448: 4.2mm/80 拍匹配）；未连平台时 MAE 显示 `—/--`。
- ST7735 横屏 160×128 + 电池显示（GPIO6，91k/30k）：实测 `# BAT pin=1.012V vbat=4.08V pct=88%`；结果页在解算完成后显示平均深度/频率/拍数/合格率/MAE/体重；新采集开始回到 WAITING。
- 无 ML 的物理行程法与 ML 对比（2026-12-29 16 组完整数据，887 匹配拍）：ML 逐拍 MAE 3.57mm / 平均偏差 -1.74mm；物理法 `K·S1+3.23` MAE 4.21mm / 平均偏差 +2.70mm；物理法在 ≥65mm 深压区间偏差 -0.4mm 明显优于 ML（-6.5mm），但浅压 <50mm 高估 +6.6mm 且无回弹模型。

## 6. 备注

- 本目录内代码来自本地最新工程副本；本地原始工程路径与数据未改动。
- 训练/验证用原始数据（`lsm6dsv_raw_*.txt`、`data_raw/out/*.csv`、`raw_data/` 等）体积较大未随仓库上传，需按需从实验机获取。
