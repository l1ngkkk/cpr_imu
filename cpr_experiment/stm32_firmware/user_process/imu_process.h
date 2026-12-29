/**
  ******************************************************************************
  * @file    imu_process.h
  * @brief   LSM6DSV 六轴 IMU 驱动头文件（I2C 接口 / STM32 HAL）
  * @note    器件：ST LSM6DSV（3 轴加速度 + 3 轴陀螺，带 SFLP/FSM）
  *          总线：I2C1，PB6 = SCL，PB7 = SDA，400 kHz
  *
  * ---------------------------------------------------------------------------
  *  一、硬件连接（Mode 1，I2C 从机）
  * ---------------------------------------------------------------------------
  *      LSM6DSV 引脚            STM32F103
  *      ------------------------------------------------
  *      VDD   (8)   -------->   3.3 V   （100 nF + 1 uF 去耦）
  *      VDDIO (5)   -------->   3.3 V   （100 nF 去耦）
  *      GND   (6,7) -------->   GND
  *      SCL   (13)  -------->   PB6     （4.7k 上拉到 3.3 V）
  *      SDA   (14)  -------->   PB7     （4.7k 上拉到 3.3 V）
  *      CS    (12)  -------->   3.3 V   （I2C 模式必须为高！）
  *      SDO/SA0 (1) -------->   3.3 V   （本板地址 0x6B；接 GND 则是 0x6A）
  *      SDx   (2)   -------->   GND     （Mode 1 不能悬空）
  *      SCx   (3)   -------->   GND
  *      INT1  (4)   ------->   可选，接 MCU 外部中断
  *      OCS_Aux(10)、SDO_Aux(11) -> 悬空
  *
  * ---------------------------------------------------------------------------
  *  二、量程与灵敏度（换算用，来自数据手册 Table 3）
  * ---------------------------------------------------------------------------
  *      加速度：±2g  -> 0.061 mg/LSB    陀螺：±125  dps -> 4.375 mdps/LSB
  *              ±4g  -> 0.122 mg/LSB           ±250  dps -> 8.75  mdps/LSB
  *              ±8g  -> 0.244 mg/LSB           ±500  dps -> 17.5  mdps/LSB
  *              ±16g -> 0.488 mg/LSB           ±1000 dps -> 35    mdps/LSB
  *                                             ±2000 dps -> 70    mdps/LSB
  *                                             ±4000 dps -> 140   mdps/LSB
  *
  * ---------------------------------------------------------------------------
  *  三、快速使用（详见 imu_process.c 顶部说明）
  * ---------------------------------------------------------------------------
  *      IMU_Config_t cfg;
  *      IMU_Data_t   data;
  *
  *      IMU_DefaultConfig(&cfg);        // 先取默认配置
  *      cfg.acc_odr = IMU_ODR_120;      // 再按需修改
  *      cfg.gyr_odr = IMU_ODR_120;
  *      cfg.acc_fs  = IMU_ACC_FS_4G;
  *      cfg.gyr_fs  = IMU_GYR_FS_500;
  *
  *      if (IMU_Init(&cfg) != IMU_OK) { Error_Handler(); }
  *      IMU_CalibrateGyro(200);         // 保持静止，校准陀螺零偏
  *
  *      while (1) {
  *          if (IMU_Read(&data) == IMU_OK) {
  *              // data.acc_mg.x / data.gyr_dps.x / data.temp_c
  *          }
  *          HAL_Delay(10);
  *      }
  ******************************************************************************
  */

#ifndef __IMU_PROCESS_H
#define __IMU_PROCESS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/*==============================================================================
 *                              一、硬件相关宏
 *============================================================================*/

/* I2C 句柄：如果以后换用 I2C2，只改这一处即可 */
#define IMU_I2C_HANDLE          hi2c1

/* 7 位从机地址左移 1 位，HAL 需要 8 位格式。
 * SDO/SA0 接 GND   -> 7 位地址 0x6A
 * SDO/SA0 接 VDDIO -> 7 位地址 0x6B   <-- 本板 SA0 接 VCC，所以用 0x6B
 * 手册第 20 页给的 0xD4/0xD5 是把读/写位也算进去的 8 位写法，HAL 里不要直接用。 */
#define IMU_I2C_ADDR            (0x6B << 1)

/* I2C 超时（ms）与失败重试次数 */
#define IMU_I2C_TIMEOUT         100
#define IMU_I2C_RETRY           3

/* WHO_AM_I 固定值，用来确认通信正常、型号正确 */
#define IMU_WHO_AM_I_VALUE      0x70

/*==============================================================================
 *                           二、寄存器地址（数据手册第 49 页）
 *============================================================================*/

#define IMU_REG_FUNC_CFG_ACCESS 0x01    /* 嵌入式功能/传感器 Hub 页切换 */
#define IMU_REG_PIN_CTRL        0x02    /* 引脚上拉控制 */
#define IMU_REG_IF_CFG          0x03    /* 接口配置（中断极性、3/4 线等） */
#define IMU_REG_FIFO_CTRL1      0x07    /* FIFO 水位 */
#define IMU_REG_FIFO_CTRL2      0x08    /* FIFO 压缩等 */
#define IMU_REG_FIFO_CTRL3      0x09    /* FIFO 批处理速率 BDR */
#define IMU_REG_FIFO_CTRL4      0x0A    /* FIFO 模式选择 */
#define IMU_REG_INT1_CTRL       0x0D    /* INT1 引脚中断使能 */
#define IMU_REG_INT2_CTRL       0x0E    /* INT2 引脚中断使能 */
#define IMU_REG_WHO_AM_I        0x0F    /* 器件 ID */
#define IMU_REG_CTRL1           0x10    /* 加速度：功耗模式 + ODR */
#define IMU_REG_CTRL2           0x11    /* 陀螺：功耗模式 + ODR */
#define IMU_REG_CTRL3           0x12    /* BDU / IF_INC / SW_RESET */
#define IMU_REG_CTRL4           0x13    /* 数据就绪、INT2 路由等 */
#define IMU_REG_CTRL5           0x14    /* I3C 相关 */
#define IMU_REG_CTRL6           0x15    /* 陀螺：LPF1 带宽 + 量程 FS_G */
#define IMU_REG_CTRL7           0x16    /* 保留/内部 */
#define IMU_REG_CTRL8           0x17    /* 加速度：LPF2 带宽 + 双通道 + 量程 FS_XL */
#define IMU_REG_CTRL9           0x18    /* 加速度高通/斜率滤波 */
#define IMU_REG_CTRL10          0x19    /* 自检 */
#define IMU_REG_STATUS          0x1E    /* 数据就绪状态 */
#define IMU_REG_OUT_TEMP_L      0x20    /* 温度低字节 */
#define IMU_REG_OUT_TEMP_H      0x21    /* 温度高字节 */
#define IMU_REG_OUTX_L_G        0x22    /* 陀螺 X 低字节（0x22~0x27 为 GX/GY/GZ） */
#define IMU_REG_OUTX_L_A        0x28    /* 加速度 X 低字节（0x28~0x2D 为 AX/AY/AZ） */
#define IMU_REG_X_OFS_USR       0x73    /* 用户零偏补偿 X（0x73~0x75） */
#define IMU_REG_FIFO_DATA_OUT   0x78    /* FIFO 读出：1 字节 TAG + 6 字节数据 */

/*------------------------------------------------------------------------------
 * 常用寄存器位定义
 *----------------------------------------------------------------------------*/

/* CTRL3 (0x12) */
#define IMU_CTRL3_BOOT          0x80    /* 重新加载出厂校准值 */
#define IMU_CTRL3_BDU           0x40    /* 1 = 高低字节读齐之前不更新输出寄存器 */
#define IMU_CTRL3_IF_INC        0x04    /* 1 = 多字节访问时地址自动递增 */
#define IMU_CTRL3_SW_RESET      0x01    /* 1 = 软复位（自动清零） */

/* CTRL4 (0x13) */
#define IMU_CTRL4_INT2_ON_INT1  0x10    /* 把 INT2 的信号也送到 INT1 */
#define IMU_CTRL4_DRDY_MASK     0x08    /* 滤波器稳定前屏蔽 DRDY */
#define IMU_CTRL4_DRDY_PULSED   0x02    /* 1 = DRDY 输出 65us 脉冲 */

/* STATUS (0x1E) */
#define IMU_STATUS_XLDA         0x01    /* 加速度新数据就绪 */
#define IMU_STATUS_GDA          0x02    /* 陀螺新数据就绪 */
#define IMU_STATUS_TDA          0x04    /* 温度新数据就绪 */
#define IMU_STATUS_GDA_EIS      0x10    /* EIS 陀螺新数据 */
#define IMU_STATUS_OIS_DRDY     0x20    /* OIS 数据就绪 */

/* INT1_CTRL (0x0D) */
#define IMU_INT1_DRDY_XL        0x01
#define IMU_INT1_DRDY_G         0x02
#define IMU_INT1_FIFO_TH        0x08
#define IMU_INT1_FIFO_OVR       0x10
#define IMU_INT1_FIFO_FULL      0x20
#define IMU_INT1_CNT_BDR        0x40

/*==============================================================================
 *                              三、返回状态
 *============================================================================*/

typedef enum
{
    IMU_OK           =  0,   /* 成功 */
    IMU_ERR_I2C      = -1,   /* I2C 读写失败（无应答、总线忙、超时） */
    IMU_ERR_ID       = -2,   /* WHO_AM_I 不匹配（接线/地址/CS 有问题） */
    IMU_ERR_PARAM    = -3,   /* 入参非法 */
    IMU_ERR_NOT_INIT = -4,   /* 还没调用 IMU_Init */
    IMU_ERR_TIMEOUT  = -5    /* 等待数据就绪超时 */
} IMU_Status_t;

/*==============================================================================
 *                        四、配置用的枚举（对应寄存器编码）
 *============================================================================*/

/* 输出数据率 ODR。
 * 注意：加速度编码 1 = 1.875 Hz，但只在低功耗模式下有效；
 *       陀螺没有 1.875 Hz 这一档，写 1 是保留值。 */
typedef enum
{
    IMU_ODR_OFF    = 0,     /* 掉电 */
    IMU_ODR_1H875  = 1,     /* 1.875 Hz（仅加速度 LPM） */
    IMU_ODR_7H5    = 2,     /* 7.5 Hz */
    IMU_ODR_15     = 3,     /* 15 Hz */
    IMU_ODR_30     = 4,     /* 30 Hz */
    IMU_ODR_60     = 5,     /* 60 Hz */
    IMU_ODR_120    = 6,     /* 120 Hz */
    IMU_ODR_240    = 7,     /* 240 Hz */
    IMU_ODR_480    = 8,     /* 480 Hz */
    IMU_ODR_960    = 9,     /* 960 Hz */
    IMU_ODR_1920   = 10,    /* 1.92 kHz */
    IMU_ODR_3840   = 11,    /* 3.84 kHz */
    IMU_ODR_7680   = 12     /* 7.68 kHz */
} IMU_Odr_t;

/* 加速度量程（写进 CTRL8 的 FS_XL[1:0]） */
typedef enum
{
    IMU_ACC_FS_2G  = 0,     /* ±2 g  */
    IMU_ACC_FS_4G  = 1,     /* ±4 g  */
    IMU_ACC_FS_8G  = 2,     /* ±8 g  */
    IMU_ACC_FS_16G = 3      /* ±16 g */
} IMU_AccFs_t;

/* 陀螺量程（写进 CTRL6 的 FS_G[3:0]，注意 ±4000 dps 的编码是 1100 不是 0101） */
typedef enum
{
    IMU_GYR_FS_125  = 0,    /* ±125  dps */
    IMU_GYR_FS_250  = 1,    /* ±250  dps */
    IMU_GYR_FS_500  = 2,    /* ±500  dps */
    IMU_GYR_FS_1000 = 3,    /* ±1000 dps */
    IMU_GYR_FS_2000 = 4,    /* ±2000 dps */
    IMU_GYR_FS_4000 = 5     /* ±4000 dps（需关闭 OIS 链） */
} IMU_GyrFs_t;

/* 加速度功耗模式（写进 CTRL1 的 OP_MODE_XL[2:0]） */
typedef enum
{
    IMU_ACC_MODE_HP     = 0,    /* 高性能，全 ODR 可用 */
    IMU_ACC_MODE_HAODR  = 1,    /* 高精度 ODR */
    IMU_ACC_MODE_LPM1   = 4,    /* 低功耗 1（2 次平均） */
    IMU_ACC_MODE_LPM2   = 5,    /* 低功耗 2（4 次平均） */
    IMU_ACC_MODE_LPM3   = 6,    /* 低功耗 3（8 次平均） */
    IMU_ACC_MODE_NORMAL = 7     /* 普通模式（7.5 Hz~1.92 kHz） */
} IMU_AccMode_t;

/* 陀螺功耗模式（写进 CTRL2 的 OP_MODE_G[2:0]） */
typedef enum
{
    IMU_GYR_MODE_HP    = 0,     /* 高性能 */
    IMU_GYR_MODE_HAODR = 1,     /* 高精度 ODR */
    IMU_GYR_MODE_SLEEP = 4,     /* 睡眠 */
    IMU_GYR_MODE_LP    = 5      /* 低功耗（7.5~240 Hz） */
} IMU_GyrMode_t;

/*==============================================================================
 *                              五、数据结构
 *============================================================================*/

/* 三轴原始值（有符号 16 位补码） */
typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} IMU_Raw3_t;

/* 三轴物理量 */
typedef struct
{
    float x;
    float y;
    float z;
} IMU_Vec3f_t;

/* 一次读取得到的完整数据 */
typedef struct
{
    IMU_Raw3_t  acc_raw;    /* 加速度原始 LSB */
    IMU_Raw3_t  gyr_raw;    /* 陀螺原始 LSB */
    IMU_Vec3f_t acc_mg;     /* 加速度物理量，单位 mg（只做量程换算，未扣零偏） */
    IMU_Vec3f_t gyr_dps;    /* 陀螺物理量，单位 dps（已扣掉 IMU_CalibrateGyro 得到的零偏） */
    float       temp_c;     /* 芯片温度，单位 ℃ */
} IMU_Data_t;

/* 初始化配置 */
typedef struct
{
    uint8_t acc_odr;        /* IMU_Odr_t，加速度 ODR */
    uint8_t gyr_odr;        /* IMU_Odr_t，陀螺 ODR */
    uint8_t acc_fs;         /* IMU_AccFs_t，加速度量程 */
    uint8_t gyr_fs;         /* IMU_GyrFs_t，陀螺量程 */
    uint8_t acc_mode;       /* IMU_AccMode_t，加速度功耗模式 */
    uint8_t gyr_mode;       /* IMU_GyrMode_t，陀螺功耗模式 */
} IMU_Config_t;

/*==============================================================================
 *                              六、对外接口
 *============================================================================*/

/**
 * @brief  用默认参数填充配置结构体（120 Hz / ±4 g / ±500 dps / 高性能）
 * @param  cfg  待填充的结构体指针
 * @retval 无
 */
void IMU_DefaultConfig(IMU_Config_t *cfg);

/**
 * @brief  初始化 LSM6DSV
 * @param  cfg  配置参数，不能为 NULL
 * @retval IMU_OK 成功；其余见 IMU_Status_t
 * @note   内部流程：等上电 -> 读 WHO_AM_I -> 软复位 -> 配 BDU/IF_INC
 *         -> 配量程/ODR -> 等陀螺稳定 30 ms
 */
IMU_Status_t IMU_Init(const IMU_Config_t *cfg);

/**
 * @brief  读 WHO_AM_I
 * @param  id  输出，正常应为 0x70
 */
IMU_Status_t IMU_WhoAmI(uint8_t *id);

/**
 * @brief  读指定 7 位地址的 WHO_AM_I（双 IMU 用）
 */
IMU_Status_t IMU_WhoAmIAt(uint8_t addr7, uint8_t *id);

/**
 * @brief  在指定 7 位地址上初始化一颗 IMU（不重新初始化 I2C 外设）
 */
IMU_Status_t IMU_InitAt(uint8_t addr7, const IMU_Config_t *cfg);

/**
 * @brief  探测某个 7 位地址上有没有器件应答（I2C 扫描用）
 * @param  addr7  7 位地址，例如 0x6A、0x6B
 * @retval IMU_OK 有应答；IMU_ERR_I2C 无应答
 * @note   只做地址探测，不读写寄存器，用来快速判断“芯片在不在总线上”
 */
IMU_Status_t IMU_ProbeAddr(uint8_t addr7);

/**
 * @brief  软复位，所有寄存器恢复默认值（之后需要重新 IMU_Init）
 */
IMU_Status_t IMU_SoftReset(void);

/**
 * @brief  让加速度和陀螺都进入掉电模式（电流约 2.6 uA）
 */
IMU_Status_t IMU_PowerDown(void);

/**
 * @brief  读取原始数据（一次连续读 14 字节，保证同一采样时刻）
 * @param  acc       加速度原始值，可传 NULL
 * @param  gyr       陀螺原始值，可传 NULL
 * @param  temp_raw  温度原始值，可传 NULL
 */
IMU_Status_t IMU_ReadRaw(IMU_Raw3_t *acc, IMU_Raw3_t *gyr, int16_t *temp_raw);

/**
 * @brief  读取指定 7 位地址的原始数据（双 IMU 用）
 */
IMU_Status_t IMU_ReadRawAt(uint8_t addr7, IMU_Raw3_t *acc,
                           IMU_Raw3_t *gyr, int16_t *temp_raw);

/**
 * @brief  读取并换算成物理量（mg / dps / ℃）
 * @param  out  输出结构体
 * @note   陀螺会自动减去 IMU_CalibrateGyro() 得到的零偏
 */
IMU_Status_t IMU_Read(IMU_Data_t *out);

/**
 * @brief  轮询等待加速度和陀螺都产生新数据
 * @param  timeout_ms  超时时间（ms）
 */
IMU_Status_t IMU_WaitDataReady(uint32_t timeout_ms);

/**
 * @brief  等指定 7 位地址的 IMU 数据就绪（双 IMU 用）
 */
IMU_Status_t IMU_WaitDataReadyAt(uint8_t addr7, uint32_t timeout_ms);

/**
 * @brief  陀螺零偏校准：芯片静止时调用，取 samples 次平均作为零偏
 * @param  samples  采样次数，0 表示使用默认 200 次（约 1 秒）
 * @note   校准期间必须保持静止，否则零偏会被运动污染
 */
IMU_Status_t IMU_CalibrateGyro(uint16_t samples);

/**
 * @brief  取当前陀螺零偏
 * @param  bx/by/bz  输出，单位 dps
 */
void IMU_GetGyroBias(float *bx, float *by, float *bz);

/**
 * @brief  把加速度/陀螺的数据就绪信号路由到 INT1 引脚
 * @param  en  0 = 关闭，非 0 = 打开
 */
IMU_Status_t IMU_EnableDrdyInt1(uint8_t en);

/**
 * @brief  读状态寄存器
 * @param  status  输出，位定义见 IMU_STATUS_xxx
 */
IMU_Status_t IMU_ReadStatus(uint8_t *status);

/**
 * @brief  写一个寄存器（调试用）
 */
IMU_Status_t IMU_WriteReg(uint8_t reg, uint8_t val);

/**
 * @brief  读一个寄存器（调试用）
 */
IMU_Status_t IMU_ReadReg(uint8_t reg, uint8_t *val);

/**
 * @brief  当前配置下加速度的灵敏度
 * @retval mg/LSB；未初始化返回 0
 */
float IMU_GetAccLsbMg(void);

/**
 * @brief  当前配置下陀螺的灵敏度
 * @retval dps/LSB；未初始化返回 0
 */
float IMU_GetGyrLsbDps(void);

/*==============================================================================
 *                七、CPR 心肺复苏按压监测（上下位移 / 深度 / 频率）
 *============================================================================*/

/*
 * 原理简述（为什么不做二次积分）：
 *   1. 加速度计测到的是"重力 + 运动加速度"。用慢速低通估计重力方向，
 *      把三轴加速度投影到重力方向并减去 1 g，得到竖直运动加速度。
 *   2. 做 0.8~20 Hz 带通，滤掉手的慢移、噪声和残余零偏。
 *   3. 按压是准周期运动，a = d''，所以一个周期内：
 *          d_pp = a_pp / ω² ,  ω = 2π/T
 *      只要测出"加速度峰峰值"和"周期"，就能直接算位移，不需要积分。
 *      积分器的漂移、转动、冲击在这里只影响当前周期，下一周期自动恢复。
 *   4. 用"上升过零 + 迟滞"划分周期，迟滞 30 mg 防止噪声反复触发。
 *
 * 使用限制：
 *   - 采样率必须与 IMU ODR 一致（默认 120 Hz），并在 CPR_Init 里传进去；
 *   - 设备要"贴"在按压位置上，随胸廓一起上下运动；
 *   - 深度和按压波形形状有关，出厂前用标准深度（5 cm 标尺/复苏模型）
 *     标定一次：实际深度 / 显示深度 -> CPR_SetDepthGain()。
 */

/* CPR 算法配置。传 NULL 给 CPR_Init 表示全部用默认值 */
typedef struct
{
    float fs;             /* 采样率 Hz，必须与 IMU ODR 一致，默认 120 */
    float hp_hz;          /* 带通高通截止（两级级联=4阶），默认 1.0 Hz */
    float lp_hz;          /* 带通低通截止，默认 8 Hz */
    float cross_hyst_mg;  /* 过零迟滞，mg，默认 30 */
    float warmup_s;       /* 滤波器稳定时间，默认 2 s，这段时间不出结果 */
    float min_depth_mm;   /* 有效深度下限，默认 15 mm */
    float max_depth_mm;   /* 有效深度上限，默认 90 mm */
    float gravity_tau_s;  /* 重力估计时间常数，默认 1.0 s */
} CPR_Config_t;

/* CPR 输出结果 */
typedef struct
{
    float    disp_mm;     /* 本版本未使用（保留，兼容旧代码） */
    float    vel_mm_s;    /* 本版本未使用 */
    float    depth_mm;    /* 最近一次按压深度，mm（单次，可能受冲击影响） */
    float    depth_avg_mm;/* 平滑后的深度，mm（推荐显示这个） */
    float    rate_cpm;    /* 按压频率，次/分 */
    uint32_t count;       /* 累计有效按压次数 */
    uint32_t t_ms;        /* 本次按压发生的时刻（HAL_GetTick，上电后的 ms） */
    uint32_t interval_ms; /* 距上一次按压的间隔，ms（第一次为 0） */
    uint8_t  valid;       /* 最近一次按压深度是否在有效范围内 */
    uint8_t  ready;       /* 1 = 已过预热期，输出可信 */
    /* --- 以下为调试量，正常使用可以忽略 --- */
    float    acc_v_mg;    /* 滤后的竖直加速度，mg（看按压波形） */
    float    acc_mag_mg;  /* 三轴合加速度，mg（正常约 1000） */
    float    gyr_mag_dps; /* 三轴合角速度，dps（正常 < 100） */
    uint8_t  stat;        /* 本帧状态（保留） */
    uint16_t cross_n;     /* 检测到的上升过零次数（调试） */
    uint16_t rej_period;  /* 周期超范围被丢弃次数（调试） */
    uint16_t rej_depth;   /* 深度超范围被丢弃次数（调试） */
    uint16_t rej_gyro;    /* 转动过大被丢弃次数（调试） */
} CPR_Result_t;

/**
 * @brief  初始化 CPR 算法
 * @param  cfg  配置，传 NULL 使用默认（120 Hz）
 * @note   必须在 IMU_Init 之后、开始读数之前调用一次
 */
void CPR_Init(const CPR_Config_t *cfg);

/**
 * @brief  清空算法状态（重新开始计数）
 */
void CPR_Reset(void);

/**
 * @brief  设置深度标定增益
 * @param  gain  实际深度 / 测量深度，默认 1.0
 */
void CPR_SetDepthGain(float gain);

/**
 * @brief  送入一帧 IMU 数据，更新按压监测
 * @param  imu  IMU_Read() 得到的整帧数据（只用加速度）
 * @param  dt   距上一帧的时间，秒（建议用 HAL_GetTick 实测）
 * @param  out  输出结果，不能为 NULL
 * @retval 1 = 本次完成一次按压（深度/频率已更新）；0 = 普通数据帧
 * @note   每来一帧新数据调用一次，不要重复喂同一帧
 */
uint8_t CPR_Update(const IMU_Data_t *imu, float dt, CPR_Result_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_PROCESS_H */
