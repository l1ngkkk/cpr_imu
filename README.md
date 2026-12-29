# CPR-IMU：基于 IMU 的心肺复苏按压深度与频率检测

用一颗 6 轴 IMU（ST **LSM6DSV**）贴在按压位置上，实时解算**胸外按压的深度（行程）与频率**，通过串口输出结果；配套一套"串口回放 + 逐样本复刻"的板级验证工具链，以及和标准测试平台（压力垫 + 视频）对比的离线分析脚本。

面向 STM32F103C8（Cortex-M3，64 KB Flash / 20 KB RAM），Keil MDK + ARMCC 5.06。

---

## 最新进展（2026-12）：ESP32-S3 板载解算 + 机器学习补偿初版

在原有 STM32 单 IMU 实时行程解算（物理公式 `K·S1 + 3.23mm`）基础上，新增了 ESP32-S3 终端与配套上位机，并引入板端 **Ridge 机器学习补偿初版**：

- **STM32F103 + 单 LSM6DSV**：只负责采集原始 8 列 IMU 流，经 USART2（PA2/PA3，115200）送给 ESP32-S3；
- **ESP32-S3**：UART1（GPIO17/18）接收原始流；采集期用物理公式实时显示每拍深度（`#BEAT/#D`，不走 ML）；采集结束后板端 `solve_run()` 提取 27 维特征（S0~S6、duty/g_ratio/rate、16 个 NEW 物理特征、体重 wt），用两个冻结 Ridge 模型预测逐拍深度与回弹残余（深度头 `alpha=1.0`、残差头 `alpha=10.0`，float32 权重），输出 `#SOLVED/#RECOIL/#CURVE_START/#CURVEB/#CURVE_END/#SESSION`，随后以 `#RAWB` 打包回传原始帧；
- **ESP32 UI/外设**：ST7735 横屏 160×128，右上角电池图标+百分比+电压（GPIO6 ADC1_CH5，分压 91k/30k），解算完成后显示 `CPR RESULT` 最终结果页（平均深度/频率/拍数/合格率/逐拍 MAE/体重）；NimBLE NUS 蓝牙（`IMU-CPR-xxxxxx`）+ UART0 调试控制台；
- **PC 上位机 `host_ui.py`**：ESP 串口/ESP 蓝牙二选一 + 平台蓝牙；实时/最终曲线（平台 vs ESP 连续深度曲线 + 回弹顶点绿点）、大字号深度、语音播报（请准备→5s→开始按压→时间到）、体重必填；表格含按压次数/频率/平均深度/深度合格率/回弹合格率/回弹残余均值/**逐拍深度 MAE**（未连平台不算 MAE）；raw 保存 10 列（含平台 `bt_pd_mm,bt_blow_ml` 参考列、文件头体重/时长/平台状态）并在末尾追加板端解算报告，图片默认同目录同名保存；
- **当前模型（2026-12-28 重训）**：97 组主队列 + 11/26 外采 + 11/30 新采集 + 12/28 两组完整数据（157 拍，wt=79）= **4437 拍 / 121 组 / 65 人**，27 特征含体重（系数正常学习约 0.221 mm/kg）；同口径 LOSO 全体逐拍 MAE **4.030mm** / 组 MAE **3.176mm**（97 组 3.418/2.919），回弹残差头 3.071/2.291mm；
- **已知局限**：深压 ≥65mm 时 Ridge 向均值收缩（ML 平均偏低约 6mm，物理行程链 `K·S1+3.23` 在该区间更接近平台）；体重项对结果约 0.221 mm/kg，测试需填真实体重；回弹残余头在 15mm 阈值附近偏乐观。

全部最新代码已统一放入 [`cpr_experiment/`](cpr_experiment/)，包含：
- [`cpr_experiment/stm32_firmware/`](cpr_experiment/stm32_firmware/)：STM32 固件（Core/Drivers/MDK-ARM/user_process）
- [`cpr_experiment/esp32_firmware/`](cpr_experiment/esp32_firmware/)：ESP32-S3 固件（main/tools/sdkconfig.defaults）
- [`cpr_experiment/host_software/`](cpr_experiment/host_software/)：上位机 `host_ui.py`、旧 `serial_logger.py`、离线解算/训练脚本与当前权重

详细说明见 [`cpr_experiment/README.md`](cpr_experiment/README.md)。下面保留 2026-11 的早期 STM32 实时物理算法版本说明。

---

## 本次更新（2026-11）

### 一、方法：新增「漏积分二次积分」深度估计算法

原来的实现把一次按压近似成正弦，用一个周期内的**基波幅值**反推位移（单频正交检测，`cpr_fit_depth`）。新方法改为**直接把竖直加速度积分两次得到位移**，再取峰谷差：

```
ω0 = 2π · 0.5 Hz                     // 泄漏频率
v += (a_vertical · 9.80665 − ω0·v) · dt      // 一次积分 → 速度
d += (v − ω0·d) · dt                          // 二次积分 → 位移
depth = K · (max d − min d)                   // 峰谷差 = 本次行程
```

- `−ω0·v`、`−ω0·d` 两个泄漏项等价于一个 0.5 Hz 高通，用来抑制加速度计零偏被积分成漂移；它**乘在状态上，不是加在结果上**，所以结果里没有任何偏置常数。
- 位移极值用「本周期累计最大/最小」来取，速度过零只负责**定时**——实测这样比用 ±15 mm/s 滞回带去判定更准（早期版本用滞回带会把峰谷各截掉一点，sim01 深度偏小 20%）。
- 标定只有一个乘法系数 `K = 0.914`，三次实验离散度 3.9%。

**为什么换**：旧方法的深度 ∝ T²（周期抖 1% 深度抖 2%）、依赖带通滤波器的通带增益、且对波形形状敏感；新方法不需要周期估计、不需要滤波器增益标定、积分本身是 1/ω² 低通天然抗高频噪声，计算量从「每周期 60 次 sin/cos + 2×2 解方程」降到「每采样 4 次乘加」。

实测（板级，三次实验，与平台行程对比）：

| 指标 | 旧方法 dft1 | 新方法 漏积分 |
|---|---|---|
| MAE | 1.78 mm | **1.71 mm** |
| RMSE | 2.48 mm | **2.15 mm** |
| 最大误差 | 7.9 mm（单次最高 12.2） | **5.5 mm** |
| 标定增益离散度 | 5.6% | **3.9%** |
| 每个周期计算量 | 60 次 sin/cos + 2×2 求解 | 4 次乘加/采样 |

两种方法在工程里**并存**：`cpr_leaky_step()` 是新方法，`cpr_fit_depth()` 是旧方法，可通过 `CPR_DEBUG_OLD` 做 A/B 对比。

### 二、修复：按压检测门限误杀（旧问题）

周期门限 `(2·half) >= 0.75·period_avg` 假设"一次按压 = 一个负半周"，但带通后的加速度并不对称（负半周实测只有 0.36~0.38 个周期），门限 0.375 正好卡在上面，导致 **63 次按压只上报 12~19 次**。放宽到 `0.55` 后计数恢复到 62/69/65，与平台一致。

### 三、修复：首次按压的频率初值

首拍没有"上一次间隔"，原代码退化成 `2·half = 0.36 s → 167 cpm`（真实 117 cpm 上下），且一阶平滑要 15~20 拍才收敛。改为用当前节奏均值（初值 0.5 s ≈ 120 cpm），**第一拍就准**。

### 四、新增功能

| 功能 | 位置 | 说明 |
|---|---|---|
| 实机固件工程 | `imu_process_01/` | IMU 直连（I2C），串口只输出解算结果 |
| 串口回放验证工程 | `imu_process_03/` | 串口"模拟 I2C"，上位机逐行喂原始数据，固件输出 EV/EVL |
| 回放上位机（GUI） | `imu_process_03/board_replay.py` | 选串口/文件/倍速，收发双窗口，自动存日志 |
| 回放上位机（命令行） | `imu_process_03/board_replay_cli.py` | 无界面批量回放，适合脚本化 |
| 板级比对工具 | `imu_process_03/board_check.py` | 逐行复刻固件 + 解析板子日志 + 与平台真值比对，出表出图 |
| 离线分析工具链 | `imu_process_03/fit_work/` | 方法横评、延迟预算、误差预算、论文表格生成 |

---

## 目录结构（2026-11 早期版本；最新结构见 `cpr_experiment/README.md`）

```
.
├── cpr_experiment/                 # 2026-12 最新版：STM32固件 + ESP32固件 + 上位机/训练
│   ├── stm32_firmware/             # STM32F103 + 单 LSM6DSV 原始流采集固件
│   ├── esp32_firmware/             # ESP32-S3 板载解算/UI/BLE 固件（含 ML 权重）
│   └── host_software/              # host_ui.py + 旧 serial_logger.py + 离线分析/训练
│
├── imu_process_01/                 # 2026-11 实机固件（IMU 直连，历史版本）
│   ├── Core/Src/main.c             # I2C 读 IMU → CPR_Update → 串口输出
│   ├── user_process/imu_process.c  # IMU 驱动 + CPR 算法
│   ├── user_process/imu_process.h
│   ├── Drivers/                    # HAL + CMSIS（已去掉未使用的 DSP/数学库）
│   └── MDK-ARM/imu_process_01.uvprojx
│
└── imu_process_03/                 # 2026-11 板级回放验证 + 离线分析（历史版本）
    ├── Core/Src/main.c             # 串口回放版固件
    ├── user_process/               # 同一份算法
    ├── board_replay.py             # 上位机 GUI
    ├── board_replay_cli.py         # 上位机命令行
    ├── board_check.py              # 板级比对（复刻 + 日志 + 平台真值）
    ├── board_logs/                 # 实测回放日志（三次实验）
    ├── sim01/ sim02/ sim03/        # 三次实验的 IMU 原始数据 + 平台 csv
    ├── fit_work/                   # 离线分析与论文表格
    │   ├── pipeline.py             # 主流程（标定 + 图表 + 报告）
    │   ├── realtime_eval.py        # 实时逐次评估
    │   ├── budget.py               # 延迟预算扫描
    │   ├── board_summary.py        # 板级汇总图
    │   ├── paper_tables.py         # 论文表格生成
    │   ├── method_compare.py       # 两种方法对比图
    │   └── out/                    # 生成的图与表
    └── README_板级验证.txt          # 板级验证流程说明
```

---

## 算法流程

```
   I2C 读 LSM6DSV @120 Hz
            │
            ▼
   重力方向估计（一阶低通 τ=1 s）      u = a/|a| 平滑
            │
            ▼
   av = a·u − 1000 mg               竖直加速度
            │
            ├──────────────► 带通（1 Hz 高通 ×2 + 8 Hz 低通） ──► 周期/频率检测（滞回过零）
            │                                                          │
            ▼                                                          ▼
   漏积分两次 → 位移 d                                       单频正交 → 基波幅值 A
            │                                                          │
            ▼                                                          ▼
   速度过零 → 峰谷差 → depth                                  depth = 2A·g/ω²
        （新方法，K=0.914）                                    （旧方法，+13 mm 偏置）
```

**深度口径**：新方法输出的是**行程**（一个周期内的峰谷差），与前文定义的"压缩行程"一致。标准测试平台自报的 `mannequin_depth` 是从**最初静置**算起的，包含施救者手压的静息位移（实测 10~15 mm），两者相差约 12 mm，需要换算后再比较。

**频率**：由相邻两次按压的时间差反算 `60/Δt`；比基于一阶平滑的方案收敛快得多（第一拍即准）。

---

## 硬件与数据

| | |
|---|---|
| MCU | STM32F103C8（Cortex-M3，64 KB Flash / 20 KB RAM） |
| IMU | LSM6DSV，I2C，ODR 120 Hz，±4 g / ±500 dps（0.122 mg/LSB） |
| 输出 | USART2 @115200，每次按压一行 |
| 真值 | 标准测试平台（5 路压力/位移垫，20 Hz，1 mm 量化）+ 视频 |

三次实验（`sim01` ~ `sim03`），每次约 35 s、63~71 次按压。

---

## 验证结果

### 板级实测（实机固件 vs 标准测试平台行程）

| 实验 | 按压次数 | 平台行程 | 本方法 | MAE | RMSE | 最大误差 | MAPE |
|---|---|---|---|---|---|---|---|
| sim01 | 62 | 46.2 mm | 47.1 mm | 1.86 mm | 2.29 mm | 4.6 mm | 4.1% |
| sim02 | 69 | 45.7 mm | 44.8 mm | 1.49 mm | 1.90 mm | 5.6 mm | 3.3% |
| sim03 | 65 | 55.1 mm | 54.7 mm | 1.88 mm | 2.24 mm | 6.1 mm | 3.4% |
| **平均** | — | — | — | **1.71 mm** | **2.15 mm** | **5.5 mm** | **3.5%** |

### 频率

| 实验 | 平台上报 | 本方法 | 偏差 |
|---|---|---|---|
| sim01 | 116.4 cpm | 116.9 cpm | +0.53 |
| sim02 | 128.1 cpm | 128.8 cpm | +0.62 |
| sim03 | 117.9 cpm | 118.5 cpm | +0.58 |

### 移植一致性

板子回放输出与 PC 逐样本复刻逐次比对，**最大差 0.21 mm**（基本是 `printf("%.1f")` 的打印精度），说明固件实现与离线验证完全一致。

---

## 编译与运行

**实机固件**

1. Keil 打开 `imu_process_01/MDK-ARM/imu_process_01.uvprojx`
2. 编译下载，串口 115200
3. 上电后保持静止约 2 s（等待积分器收敛），然后开始按压

**板级回放验证**（不需要真实按压）

```bash
pip install pyserial
cd imu_process_03
python board_replay_cli.py COM3 sim03        # 烧录回放版固件后
python board_check.py sim03 board_logs/board_xxx.txt
```

**离线分析**

```bash
cd imu_process_03
python fit_work/pipeline.py        # 标定 + 全部图表
python fit_work/paper_tables.py    # 论文表格
python fit_work/board_summary.py   # 板级汇总图
```

---

## 串口输出格式

**实机固件**（每次按压一行，在压到底后约 8.5 ms 输出）：

```
#12  t=7107 ms  dt=488 ms  depth= 51.0 mm  avg= 51.6 mm  rate=123 cpm
```

`depth` = 本次行程，`avg` = 最近 2 次平均，`dt` = 与上一次的间隔，`rate` = 由 `dt` 反算的频率。

**回放固件**：

```
EV,<n>,<tick>,<interval>,<depth_old>,<rate>,<数据时间ms>     # 旧方法
EVL,<n>,<数据时间ms>,<depth>,<depth_avg>                     # 新方法
```

---

## 已知限制

1. **绝对深度不可测**：正弦/直流位移在频域上是 0 Hz，任何高通都会把它滤掉；不做高通的二次积分在 30 s 内会漂 128~2237 mm（见 `fit_work/absint.py`）。因此「从最初静置算起的深度」只能靠一个经验常数（约 12 mm）补，且该常数随操作者手压轻重变化。
2. **与平台的口径差异**：平台自报深度含手压静息位移，比本方法输出的行程高 10~15 mm。
3. **按压频率相关**：若带通高通截止取 1 Hz，则 90 cpm 与 150 cpm 下基波增益差约 16%，会让深度随频率漂移；把截止降到 0.6~0.7 Hz 可把该差异压到 2% 以内（新方法因积分自带高通，不受此影响）。
4. 三次实验的按压频率都在 117~129 cpm，**未覆盖 90~100 cpm 与 140~150 cpm**，频率相关性还需补测。

---

## 参考

- LSM6DSV datasheet（ST）
- AHA 2020 CPR/ECC 指南：按压深度 50~60 mm，频率 100~120 cpm，每次按压后胸廓充分回弹
