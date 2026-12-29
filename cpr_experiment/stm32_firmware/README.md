# STM32 固件（单 LSM6DSV 原始流采集，STM32F103C8）

- 工程：Keil MDK `MDK-ARM/imu_process_01.uvprojx`（ARMCC 5.06）；CubeMX 配置 `imu_process_01.ioc`。
- IMU：单颗 LSM6DSV，I2C（自动探测 0x6B/0x6A），ODR≈117–120Hz，±4g / ±500dps；`user_process/imu_process.c/.h` 负责 IMU 驱动与算法。
- 采集输出：
  - USART2 实体串口：PA2=TX、PA3=RX，115200；每帧 `t_ms,ax,ay,az,gx,gy,gz,temp`（供 ESP32-S3 UART1 接收，或 USB-TTL 接 PC）；
  - USB CDC 虚拟串口同格式输出，可用于 `serial_logger.py` 直连采集。
- 采集协议（与 `host_ui.py` / `serial_logger.py` 对应）：
  - 上电/空闲每 0.5s 输出 `# READY`；
  - 命令：`S` 或 `1` 开始；`X` 或 `0` 停止；`T<秒>\n` 设置采集时长（1~600s，默认 40s，0 表示持续到手动停）；
  - 收到开始：`# ACK` → `# BEGIN` → 连续输出 8 列原始帧 → 到时/停止 `# EOF elapsed=.. samples=..` → 回 `# READY`；
  - 固件内部保留旧实时物理算法（漏积分二次积分 `K·S1`），但新架构下 ESP32 只取原始流，之后在 ESP32 完成物理实时显示（`#BEAT`）与 EOF 后 ML 补偿解算（`#SOLVED/#SESSION` 等）；PC 不再需要 STM32 解算行。
- 目录说明：只保留固件源码与必要 HAL/CMSIS/USB 中间件/Keil 工程文件；本地 `imu_process_04` 中的分析脚本、原始数据和历史实验脚本未复制进此目录（分析/上位机在 `../host_software/`）。
