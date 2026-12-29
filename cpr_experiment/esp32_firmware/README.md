# ESP32-S3 固件（imu_cpr_esp32，机器学习补偿初版）

## 功能
- 通过 UART1（GPIO17 TX / GPIO18 RX，115200）接收 STM32 USART2（PA2/PA3）发来的单 IMU 原始流（8 列 `t_ms,ax,ay,az,gx,gy,gz,temp`，带 `# BEGIN` / `# EOF` 等协议行）。
- 调试串口 UART0（GPIO43 TX / GPIO44 RX，115200，CH343 USB）。
- 采集期流式解算：重力 EMA → 0.5s 基线扣除 → 0.5Hz 漏积分 → 速度过零切拍 → 行程 → **物理公式 `depth = K·S1 + 3.23mm`**，实时打印 `#BEAT` / `#D`（不是 ML）。
- **采集结束 `# EOF` 后板载后期解算 `solve_run()`**（`main/solve.c`）：
  1. 全段信号处理切拍（av 基线扣除 / 0.5s 平滑 / FFT S3~S6 / 16 个 NEW 特征 / duty / g_ratio / rate / wt → 27 维）；
  2. **机器学习补偿**：两个冻结 Ridge 线性模型（权重在 `main/model_weights.h`，float32 常量，由 `tools/export_weights.py` 从 `host_software/depth_model_weights.py` 导出）：
     - 深度头：`#SOLVED idx t depth residual stroke rate` 的 `depth`、`#SESSION` 平均深度/深度合格率、曲线重建；
     - 回弹残差头：`#SOLVED` 的 `residual`、`#RECOIL idx t_top residual`、回弹合格率、绿点；
  3. 发送连续深度曲线 `#CURVE_START n / #CURVEB（base64，每点 6B: uint32 t_ms + uint16 深度×100，20 点/行）/ #CURVE_END n`；
  4. 发送 `#SESSION {"beats","freq","depth","pass","recoil","wt"}`；
  5. 发送原始帧 `#RAW_START n / #RAWB（base64，每帧 16B: uint16 t_ms + 7×int16，10 帧/行）/ #RAW_END n`。
- ST7735 128×160 SPI 屏横屏 160×128（MADCTL `0xA0`；`rot` 可在 `0xA0/0x60` 翻转 180° 并存 NVS）：
  - 待机页、每拍实时深度页、**解算完成后的 `CPR RESULT` 最终结果页**（平均深度/频率/拍数/深度合格率/回弹合格率/体重/逐拍 MAE）；
  - 右上角电池：小电池图标 + 百分比 + 电压（ADC GPIO6 = ADC1_CH5，12dB 衰减 + 出厂曲线校准，64 点平均 + EMA 滤波，1s 刷新；分压按 VBAT→ADC 上臂 91k、ADC→GND 下臂 30k，分压比 4.033；1S 锂电放电曲线估算百分比；无电池显示 `--%`/`--.--V`）。
- BLE NUS（NimBLE）：Service/RX/TX UUID = `6e400001/6e400002/6e400003-b5a3-f393-e0a9-e50e24dcca9e`；设备名 `IMU-CPR-<MAC后3字节>`；8KB TX 发送环形队列 + 独立任务逐行 notify（失败重试，不丢行），未连接不囤积；断连自动重广播。
- 蓝牙 RX 写入命令与 UART0 控制台共用 `handle_cmd()`（经独立 cmd 队列任务执行，避免 NimBLE 主机任务里跑解算/等待造成死锁）。

## 接线
| 功能 | ESP32-S3 引脚 | 对端 |
|---|---|---|
| 调试串口 UART0 | GPIO43 TX / GPIO44 RX | CH343 USB（115200） |
| IMU 链路 UART1 | GPIO17 TX / GPIO18 RX | STM32 USART2：PA3 RX / PA2 TX（共地，115200） |
| ST7735 LCD | SCL=12, SDA=11, CS=10, DC=9, RES=8, BLK=7 | 1.8" ST7735 模块（SPI2，10MHz） |
| 电池 ADC | GPIO6（ADC1_CH5） | 分压 91k（VBAT→ADC）/ 30k（ADC→GND） |

## 命令
`sim`（6s 合成信号自检）、`testraw`（用 `main/sample_raw.h` 内嵌 4686 帧真实样本自检）、`wt N`、`rawon/rawoff`、`start [sec]`、`stop`、`stat`、`bat`、`rot`、`mae X|off`（上位机计算逐拍 MAE 后回写结果页底部）、`pintest`、`help`。
> `mae X` 由 `host_ui.py` 在收到 `#SESSION` 后发送；本次未连平台时发 `mae off`，结果页显示 `MAE --`。

## 构建与烧录
使用 ESP-IDF v5.4.3（`sdkconfig.defaults` 已含 16MB Flash、PSRAM OCT 80MHz、NimBLE、ATT MTU 247、WDT 10s 等）：

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash
```

更新权重（在 `cpr_experiment/` 下）：
```bash
python esp32_firmware/tools/export_weights.py   # 读取 ../host_software/depth_model_weights.py -> main/model_weights.h
```

## 串口/BLE 行协议摘要
- `#SOLVED <idx> <t_bot_s> <depth_mm> <residual_mm> <stroke_mm> <rate_cpm>`
- `#RECOIL <idx> <t_top_s> <residual_mm>`
- `#CURVE_START <n>` / `#CURVEB <base64>` / `#CURVE_END <n>`
- `#SESSION {"beats":..,"freq":..,"depth":..,"pass":..,"recoil":..,"wt":..}`
- `#RAW_START <n>` / `#RAWB <base64>` / `#RAW_END <n>`
- 调试：`#BEAT idx=.. t=.. stroke=.. depth=.. rate=..`、`#D t depth`、`# BAT pin=..V vbat=..V pct=..%`、`# LCD ..`、`# MAE ..`

## 已实测
- BLE 全链路 `testraw`（4686 帧 40s 样本）：`76 #SOLVED / 76 #RECOIL / 235 #CURVEB(4686 点) / 469 #RAWB(4686 帧) / #SESSION` 完整无丢行（约 15s）。
- 串口全链路：14s 左右完整，`out_printf` 每 32 行让出 1 tick，避免串口长输出饿死 IDLE0 触发 task watchdog。
- 板载解算 vs PC 离线同一权重 `testraw`：55.21mm vs 55.14mm（差 0.07mm）。
- 画面/电池：`# LCD 160x128 landscape madctl=0xA0`；`# BAT pin=1.012V vbat=4.08V pct=88% (gpio=6 Rtop=91k Rbot=30k)`；`sim`、`bat`、`rot`、`mae` 均验证。
- 当前权重（2026-12-28 重训，4437 拍/121 组/65 人）：LOSO 全体 4.030/3.176mm（97 组 3.418/2.919mm），残差头 3.071/2.291mm。
