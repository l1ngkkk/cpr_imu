/**
  ******************************************************************************
  * @file    imu_process.c
  * @brief   LSM6DSV 六轴 IMU 驱动实现（I2C / STM32 HAL）
  * @note    本文件只依赖：
  *            - STM32 HAL 的 I2C 阻塞式接口（HAL_I2C_Mem_Read / Mem_Write）
  *            - HAL_Delay / HAL_GetTick
  *          不依赖任何第三方库，可以直接放进 CubeMX 工程。
  *
  * ---------------------------------------------------------------------------
  *  一、上电到出数据的完整流程（也是 IMU_Init 内部做的事）
  * ---------------------------------------------------------------------------
  *   1. 上电后等 10 ms，让内部 LDO/振荡器稳定；
  *   2. 读 WHO_AM_I(0x0F)，应为 0x70。不对就说明 CS 没接高、地址错了或没上拉；
  *   3. 写 CTRL3(0x12) = 0x01 做软复位，等 15 ms；
  *   4. 写 CTRL3 = 0x44：
  *        bit6 BDU    = 1  保证 16 位数据高/低字节来自同一次采样
  *        bit2 IF_INC = 1  多字节连续读时地址自动加 1
  *   5. 先写量程：CTRL6(0x15) 的 FS_G[3:0]、CTRL8(0x17) 的 FS_XL[1:0]；
  *   6. 再写 ODR 启动：CTRL1(0x10) 的 OP_MODE_XL[6:4]+ODR_XL[3:0]、
  *      CTRL2(0x11) 的 OP_MODE_G[6:4]+ODR_G[3:0]；
  *   7. 等 30 ms（陀螺建立时间），之后数据才有效。
  *
  *  二、为什么一次读 14 个字节
  *     0x20~0x2D 依次是：温度(2) + 陀螺 X/Y/Z(6) + 加速度 X/Y/Z(6)。
  *     一次 burst 读完，既快又能保证陀螺和加速度是同一时刻的采样，
  *     做姿态解算时不会因为两次读之间的时间差引入误差。
  *
  *  三、数据换算
  *     加速度(mg)  = 原始值 × 灵敏度(mg/LSB)
  *     陀螺(dps)   = 原始值 × 灵敏度(mdps/LSB) / 1000 − 零偏(dps)
  *     温度(℃)     = 25 + 原始值 / 256      （25℃ 时输出 0，256 LSB/℃）
  *
  *  四、关于零偏
  *     陀螺出厂只校准灵敏度，不校准零偏。静止时仍有几 dps 的输出，
  *     积分成角度会一直漂。IMU_CalibrateGyro() 在静止时取 N 次平均，
  *     把结果存起来，之后 IMU_Read() 自动减掉。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "imu_process.h"
#include "i2c.h"
#include <math.h>

/*==============================================================================
 *                            内部常量与状态
 *============================================================================*/

/* 加速度灵敏度表，单位 mg/LSB，下标 = FS 档位（0:±2g 1:±4g 2:±8g 3:±16g） */
static const float s_acc_sens_mg[4] =
{
    0.061f,     /* ±2 g  */
    0.122f,     /* ±4 g  */
    0.244f,     /* ±8 g  */
    0.488f      /* ±16 g */
};

/* 陀螺灵敏度表，单位 mdps/LSB，下标 = FS 档位（0:±125 ... 5:±4000） */
static const float s_gyr_sens_mdps[6] =
{
    4.375f,     /* ±125  dps */
    8.75f,      /* ±250  dps */
    17.5f,      /* ±500  dps */
    35.0f,      /* ±1000 dps */
    70.0f,      /* ±2000 dps */
    140.0f      /* ±4000 dps */
};

/* 陀螺量程写进 CTRL6 的实际编码。
 * 注意 ±4000 dps 的编码是 1100(0x0C)，不是顺序的 0101，所以必须查表。 */
static const uint8_t s_gyr_fs_code[6] =
{
    0x00,       /* ±125  dps */
    0x01,       /* ±250  dps */
    0x02,       /* ±500  dps */
    0x03,       /* ±1000 dps */
    0x04,       /* ±2000 dps */
    0x0C        /* ±4000 dps */
};

/* 当前配置，换算时要用 */
static IMU_Config_t s_cfg;

/* 初始化标志：0 = 还没配置，1 = 已配置可读数据 */
static uint8_t s_inited = 0U;

/* 陀螺零偏，单位 dps，由 IMU_CalibrateGyro() 计算 */
static float s_gyro_bias[3] = { 0.0f, 0.0f, 0.0f };

/*==============================================================================
 *                          内部函数：I2C 读写
 *============================================================================*/

/**
 * @brief  写单个寄存器
 * @note   失败会自动重试 IMU_I2C_RETRY 次，覆盖总线偶发 BUSY 的情况
 */
static IMU_Status_t imu_write_reg_at(uint8_t addr7, uint8_t reg, uint8_t val)
{
    uint8_t i;
    uint16_t addr8 = (uint16_t)((uint16_t)addr7 << 1);

    for (i = 0U; i < IMU_I2C_RETRY; i++)
    {
        if (HAL_I2C_Mem_Write(&IMU_I2C_HANDLE,
                              addr8,
                              (uint16_t)reg,
                              I2C_MEMADD_SIZE_8BIT,
                              &val,
                              1U,
                              IMU_I2C_TIMEOUT) == HAL_OK)
        {
            return IMU_OK;
        }
    }

    return IMU_ERR_I2C;
}

static IMU_Status_t imu_read_regs_at(uint8_t addr7, uint8_t reg,
                                     uint8_t *buf, uint16_t len)
{
    uint8_t i;
    uint16_t addr8 = (uint16_t)((uint16_t)addr7 << 1);

    for (i = 0U; i < IMU_I2C_RETRY; i++)
    {
        if (HAL_I2C_Mem_Read(&IMU_I2C_HANDLE,
                             addr8,
                             (uint16_t)reg,
                             I2C_MEMADD_SIZE_8BIT,
                             buf,
                             len,
                             IMU_I2C_TIMEOUT) == HAL_OK)
        {
            return IMU_OK;
        }
    }

    return IMU_ERR_I2C;
}

/* 单 IMU 旧接口：固定用 0x6B（本板 SA0=VCC） */
static IMU_Status_t imu_write_reg(uint8_t reg, uint8_t val)
{
    return imu_write_reg_at(0x6BU, reg, val);
}

static IMU_Status_t imu_read_regs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    return imu_read_regs_at(0x6BU, reg, buf, len);
}

/* 把返回值检查写成宏，避免每步都写 if (... != IMU_OK) return ...; */
#define IMU_CHECK(expr)                                          \
    do {                                                         \
        IMU_Status_t _imu_st = (expr);                           \
        if (_imu_st != IMU_OK) { return _imu_st; }               \
    } while (0)

/*==============================================================================
 *                            对外接口：配置
 *============================================================================*/

/**
 * @brief  默认配置：120 Hz、±4 g、±500 dps、加速度/陀螺都用高性能模式
 * @note   120 Hz 对姿态解算足够，±4 g/±500 dps 既能覆盖挥手动作又不会太粗
 */
void IMU_DefaultConfig(IMU_Config_t *cfg)
{
    if (cfg == 0)
    {
        return;
    }

    cfg->acc_odr  = (uint8_t)IMU_ODR_120;
    cfg->gyr_odr  = (uint8_t)IMU_ODR_120;
    cfg->acc_fs   = (uint8_t)IMU_ACC_FS_4G;
    cfg->gyr_fs   = (uint8_t)IMU_GYR_FS_500;
    cfg->acc_mode = (uint8_t)IMU_ACC_MODE_HP;
    cfg->gyr_mode = (uint8_t)IMU_GYR_MODE_HP;
}

/**
 * @brief  初始化 LSM6DSV
 */
IMU_Status_t IMU_Init(const IMU_Config_t *cfg)
{
    uint8_t id = 0U;
    uint8_t reg;

    /* ---------------- 1. 参数检查 ---------------- */
    if (cfg == 0)
    {
        return IMU_ERR_PARAM;
    }
    if ((cfg->acc_fs > 3U) || (cfg->gyr_fs > 5U))
    {
        return IMU_ERR_PARAM;
    }
    if ((cfg->acc_odr > 12U) || (cfg->gyr_odr > 12U))
    {
        return IMU_ERR_PARAM;
    }
    if (cfg->gyr_odr == 1U)
    {
        /* 0x01 是陀螺的保留编码，没有 1.875 Hz 这一档 */
        return IMU_ERR_PARAM;
    }

    /* ---------------- 2. 等上电稳定，并复位一次 I2C 外设 ----------------
     * STM32F1 的 HAL I2C 上电后偶尔会带着 BUSY 标志进入第一次传输，
     * 表现为"第一次读全失败，紧接着再读就正常"。
     * 这里先 DeInit/Init 一次，把外设状态机清干净再通信。 */
    HAL_Delay(20);

    HAL_I2C_DeInit(&IMU_I2C_HANDLE);
    HAL_I2C_Init(&IMU_I2C_HANDLE);

    /* ---------------- 3. 确认芯片在线（最多重试 5 次） ---------------- */
    {
        uint8_t  i;
        IMU_Status_t st = IMU_ERR_I2C;

        for (i = 0U; i < 5U; i++)
        {
            st = IMU_WhoAmI(&id);
            if ((st == IMU_OK) && (id == IMU_WHO_AM_I_VALUE))
            {
                break;
            }
            HAL_Delay(10);
        }

        if (st != IMU_OK)
        {
            return st;                  /* I2C 完全不通 */
        }
    }

    if (id != IMU_WHO_AM_I_VALUE)
    {
        /* 读得到但值不对：型号不对或地址冲突
           完全读不到：CS 没接高、没上拉、地址错、芯片没供电 */
        return IMU_ERR_ID;
    }

    /* ---------------- 4. 软复位，回到已知状态 ---------------- */
    IMU_CHECK(IMU_SoftReset());
    HAL_Delay(15);

    /* ---------------- 5. BDU + IF_INC ----------------
     * BDU=1    : 读完高字节之前输出寄存器不更新，防止读到一半被新采样覆盖
     * IF_INC=1 : 多字节连续读时地址自增（0x20~0x2D 一次读完的前提） */
    IMU_CHECK(imu_write_reg(IMU_REG_CTRL3, IMU_CTRL3_BDU | IMU_CTRL3_IF_INC));

    /* ---------------- 6. 先配量程，再配 ODR ----------------
     * 顺序很重要：先定量程再启动，避免刚启动时用错误的量程采到脏数据 */

    /* CTRL6: [6:4]=LPF1_G_BW（保持 000 默认带宽），[3:0]=FS_G */
    reg = (uint8_t)(s_gyr_fs_code[cfg->gyr_fs] & 0x0FU);
    IMU_CHECK(imu_write_reg(IMU_REG_CTRL6, reg));

    /* CTRL8: [5:3]=HP_LPF2_XL_BW（保持 000 默认），[2]=XL_DualC_EN（0 关闭双通道），
     *        [1:0]=FS_XL */
    reg = (uint8_t)(cfg->acc_fs & 0x03U);
    IMU_CHECK(imu_write_reg(IMU_REG_CTRL8, reg));

    /* CTRL1: [6:4]=OP_MODE_XL，[3:0]=ODR_XL。bit7 必须为 0 */
    reg = (uint8_t)(((cfg->acc_mode & 0x07U) << 4) | (cfg->acc_odr & 0x0FU));
    IMU_CHECK(imu_write_reg(IMU_REG_CTRL1, reg));

    /* CTRL2: [6:4]=OP_MODE_G，[3:0]=ODR_G。bit7 必须为 0 */
    reg = (uint8_t)(((cfg->gyr_mode & 0x07U) << 4) | (cfg->gyr_odr & 0x0FU));
    IMU_CHECK(imu_write_reg(IMU_REG_CTRL2, reg));

    /* ---------------- 7. 保存配置，清掉旧零偏 ---------------- */
    s_cfg = *cfg;
    s_gyro_bias[0] = 0.0f;
    s_gyro_bias[1] = 0.0f;
    s_gyro_bias[2] = 0.0f;
    s_inited = 1U;

    /* ---------------- 8. 等陀螺建立 ----------------
     * 手册：陀螺 turn-on time 典型 30 ms，这段时间的输出不可信 */
    HAL_Delay(30);

    return IMU_OK;
}

/**
 * @brief  读 WHO_AM_I
 */
IMU_Status_t IMU_WhoAmI(uint8_t *id)
{
    if (id == 0)
    {
        return IMU_ERR_PARAM;
    }

    return imu_read_regs(IMU_REG_WHO_AM_I, id, 1U);
}

/**
 * @brief  读指定 7 位地址的 WHO_AM_I
 */
IMU_Status_t IMU_WhoAmIAt(uint8_t addr7, uint8_t *id)
{
    if (id == 0)
    {
        return IMU_ERR_PARAM;
    }

    return imu_read_regs_at(addr7, IMU_REG_WHO_AM_I, id, 1U);
}

/**
 * @brief  在指定地址上初始化一颗 LSM6DSV（不重新初始化 I2C 外设）
 * @note   用于同一组 I2C 上挂两颗 IMU：0x6A 和 0x6B。
 *         只配置传感器，不修改全局 s_cfg，因此不影响单 IMU 旧接口。
 */
IMU_Status_t IMU_InitAt(uint8_t addr7, const IMU_Config_t *cfg)
{
    uint8_t id = 0U;
    uint8_t reg;
    uint8_t i;
    IMU_Status_t st = IMU_ERR_I2C;

    if (cfg == 0)
    {
        return IMU_ERR_PARAM;
    }
    if ((cfg->acc_fs > 3U) || (cfg->gyr_fs > 5U))
    {
        return IMU_ERR_PARAM;
    }
    if ((cfg->acc_odr > 12U) || (cfg->gyr_odr > 12U))
    {
        return IMU_ERR_PARAM;
    }
    if (cfg->gyr_odr == 1U)
    {
        return IMU_ERR_PARAM;
    }

    /* 确认地址上有正确的芯片 */
    for (i = 0U; i < 5U; i++)
    {
        st = IMU_WhoAmIAt(addr7, &id);
        if ((st == IMU_OK) && (id == IMU_WHO_AM_I_VALUE))
        {
            break;
        }
        HAL_Delay(10);
    }
    if (st != IMU_OK)
    {
        return st;
    }
    if (id != IMU_WHO_AM_I_VALUE)
    {
        return IMU_ERR_ID;
    }

    /* 软复位 */
    if (imu_write_reg_at(addr7, IMU_REG_CTRL3, IMU_CTRL3_SW_RESET) != IMU_OK)
    {
        return IMU_ERR_I2C;
    }
    HAL_Delay(15);

    /* BDU + IF_INC */
    if (imu_write_reg_at(addr7, IMU_REG_CTRL3,
                         IMU_CTRL3_BDU | IMU_CTRL3_IF_INC) != IMU_OK)
    {
        return IMU_ERR_I2C;
    }

    /* 量程 + ODR */
    reg = (uint8_t)(s_gyr_fs_code[cfg->gyr_fs] & 0x0FU);
    if (imu_write_reg_at(addr7, IMU_REG_CTRL6, reg) != IMU_OK)
    {
        return IMU_ERR_I2C;
    }

    reg = (uint8_t)(cfg->acc_fs & 0x03U);
    if (imu_write_reg_at(addr7, IMU_REG_CTRL8, reg) != IMU_OK)
    {
        return IMU_ERR_I2C;
    }

    reg = (uint8_t)(((cfg->acc_mode & 0x07U) << 4) | (cfg->acc_odr & 0x0FU));
    if (imu_write_reg_at(addr7, IMU_REG_CTRL1, reg) != IMU_OK)
    {
        return IMU_ERR_I2C;
    }

    reg = (uint8_t)(((cfg->gyr_mode & 0x07U) << 4) | (cfg->gyr_odr & 0x0FU));
    if (imu_write_reg_at(addr7, IMU_REG_CTRL2, reg) != IMU_OK)
    {
        return IMU_ERR_I2C;
    }

    HAL_Delay(30);
    return IMU_OK;
}

/**
 * @brief  读指定地址的原始数据
 */
IMU_Status_t IMU_ReadRawAt(uint8_t addr7, IMU_Raw3_t *acc,
                           IMU_Raw3_t *gyr, int16_t *temp_raw)
{
    uint8_t b[14];
    IMU_Status_t st;

    st = imu_read_regs_at(addr7, IMU_REG_OUT_TEMP_L, b, 14U);
    if (st != IMU_OK)
    {
        return st;
    }

    if (temp_raw != 0)
    {
        *temp_raw = (int16_t)(((uint16_t)b[1] << 8) | (uint16_t)b[0]);
    }

    if (gyr != 0)
    {
        gyr->x = (int16_t)(((uint16_t)b[3] << 8) | (uint16_t)b[2]);
        gyr->y = (int16_t)(((uint16_t)b[5] << 8) | (uint16_t)b[4]);
        gyr->z = (int16_t)(((uint16_t)b[7] << 8) | (uint16_t)b[6]);
    }

    if (acc != 0)
    {
        acc->x = (int16_t)(((uint16_t)b[9] << 8) | (uint16_t)b[8]);
        acc->y = (int16_t)(((uint16_t)b[11] << 8) | (uint16_t)b[10]);
        acc->z = (int16_t)(((uint16_t)b[13] << 8) | (uint16_t)b[12]);
    }

    return IMU_OK;
}

/**
 * @brief  等指定地址的 IMU 数据就绪
 */
IMU_Status_t IMU_WaitDataReadyAt(uint8_t addr7, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t status = 0U;
    IMU_Status_t st;

    for (;;)
    {
        st = imu_read_regs_at(addr7, IMU_REG_STATUS, &status, 1U);
        if (st != IMU_OK)
        {
            return st;
        }

        if ((status & (IMU_STATUS_XLDA | IMU_STATUS_GDA)) ==
            (IMU_STATUS_XLDA | IMU_STATUS_GDA))
        {
            return IMU_OK;
        }

        if ((HAL_GetTick() - t0) > timeout_ms)
        {
            return IMU_ERR_TIMEOUT;
        }

        HAL_Delay(1);
    }
}
IMU_Status_t IMU_ProbeAddr(uint8_t addr7)
{
    if (HAL_I2C_IsDeviceReady(&IMU_I2C_HANDLE,
                              (uint16_t)((uint16_t)addr7 << 1),
                              2U,
                              20U) == HAL_OK)
    {
        return IMU_OK;
    }

    return IMU_ERR_I2C;
}

/**
 * @brief  软复位
 * @note   SW_RESET 是自清零位；复位后所有控制寄存器回默认值，
 *         所以调用之后必须重新 IMU_Init()。PIN_CTRL / IF_CFG 不受影响。
 */
IMU_Status_t IMU_SoftReset(void)
{
    IMU_Status_t st;

    st = imu_write_reg(IMU_REG_CTRL3, IMU_CTRL3_SW_RESET);
    if (st != IMU_OK)
    {
        return st;
    }

    s_inited = 0U;

    return IMU_OK;
}

/**
 * @brief  加速度 + 陀螺全部掉电
 * @note   之后要重新 IMU_Init() 才能再取数据
 */
IMU_Status_t IMU_PowerDown(void)
{
    IMU_Status_t st;

    /* CTRL1 / CTRL2 的 ODR 字段写 0000 就是 power-down */
    st = imu_write_reg(IMU_REG_CTRL1, 0x00U);
    if (st != IMU_OK)
    {
        return st;
    }

    st = imu_write_reg(IMU_REG_CTRL2, 0x00U);
    if (st != IMU_OK)
    {
        return st;
    }

    s_inited = 0U;

    return IMU_OK;
}

/*==============================================================================
 *                            对外接口：读数
 *============================================================================*/

/**
 * @brief  读原始数据
 * @note   0x20~0x2D 共 14 字节：
 *            b[0..1]   温度      L,H
 *            b[2..7]   陀螺 GX,GY,GZ（每个 L,H）
 *            b[8..13]  加速度 AX,AY,AZ（每个 L,H）
 *         所有量都是小端（低字节在前）、有符号 16 位补码。
 */
IMU_Status_t IMU_ReadRaw(IMU_Raw3_t *acc, IMU_Raw3_t *gyr, int16_t *temp_raw)
{
    uint8_t b[14];
    IMU_Status_t st;

    st = imu_read_regs(IMU_REG_OUT_TEMP_L, b, 14U);
    if (st != IMU_OK)
    {
        return st;
    }

    /* 先拼成 uint16 再转 int16，避免直接移位时符号位出问题 */
    if (temp_raw != 0)
    {
        *temp_raw = (int16_t)(((uint16_t)b[1] << 8) | (uint16_t)b[0]);
    }

    if (gyr != 0)
    {
        gyr->x = (int16_t)(((uint16_t)b[3]  << 8) | (uint16_t)b[2]);
        gyr->y = (int16_t)(((uint16_t)b[5]  << 8) | (uint16_t)b[4]);
        gyr->z = (int16_t)(((uint16_t)b[7]  << 8) | (uint16_t)b[6]);
    }

    if (acc != 0)
    {
        acc->x = (int16_t)(((uint16_t)b[9]  << 8) | (uint16_t)b[8]);
        acc->y = (int16_t)(((uint16_t)b[11] << 8) | (uint16_t)b[10]);
        acc->z = (int16_t)(((uint16_t)b[13] << 8) | (uint16_t)b[12]);
    }

    return IMU_OK;
}

/**
 * @brief  读一次完整数据并换算成物理量
 */
IMU_Status_t IMU_Read(IMU_Data_t *out)
{
    IMU_Raw3_t acc;
    IMU_Raw3_t gyr;
    int16_t t_raw = 0;
    IMU_Status_t st;

    if (out == 0)
    {
        return IMU_ERR_PARAM;
    }
    if (s_inited == 0U)
    {
        return IMU_ERR_NOT_INIT;
    }

    st = IMU_ReadRaw(&acc, &gyr, &t_raw);
    if (st != IMU_OK)
    {
        return st;
    }

    /* 原始值原样带回，方便自己做滤波或看饱和情况 */
    out->acc_raw = acc;
    out->gyr_raw = gyr;

    /* 加速度：mg = LSB × 灵敏度 */
    out->acc_mg.x = (float)acc.x * s_acc_sens_mg[s_cfg.acc_fs];
    out->acc_mg.y = (float)acc.y * s_acc_sens_mg[s_cfg.acc_fs];
    out->acc_mg.z = (float)acc.z * s_acc_sens_mg[s_cfg.acc_fs];

    /* 陀螺：dps = LSB × 灵敏度(mdps) / 1000 − 零偏 */
    out->gyr_dps.x = (float)gyr.x * s_gyr_sens_mdps[s_cfg.gyr_fs] / 1000.0f - s_gyro_bias[0];
    out->gyr_dps.y = (float)gyr.y * s_gyr_sens_mdps[s_cfg.gyr_fs] / 1000.0f - s_gyro_bias[1];
    out->gyr_dps.z = (float)gyr.z * s_gyr_sens_mdps[s_cfg.gyr_fs] / 1000.0f - s_gyro_bias[2];

    /* 温度：25℃ 对应 0，分辨率 1/256 ℃ */
    out->temp_c = 25.0f + ((float)t_raw / 256.0f);

    return IMU_OK;
}

/**
 * @brief  等一帧新数据
 * @note   轮询 STATUS_REG 的 XLDA/GDA 位；适合 ODR ≤ 200 Hz 的场合。
 *         更高 ODR 建议用 FIFO 或 INT1 中断，避免主循环被轮询拖慢。
 */
IMU_Status_t IMU_WaitDataReady(uint32_t timeout_ms)
{
    uint32_t t0;
    uint8_t  status = 0U;
    IMU_Status_t st;

    t0 = HAL_GetTick();

    for (;;)
    {
        st = imu_read_regs(IMU_REG_STATUS, &status, 1U);
        if (st != IMU_OK)
        {
            return st;
        }

        if ((status & (IMU_STATUS_XLDA | IMU_STATUS_GDA)) ==
            (IMU_STATUS_XLDA | IMU_STATUS_GDA))
        {
            return IMU_OK;
        }

        if ((HAL_GetTick() - t0) > timeout_ms)
        {
            return IMU_ERR_TIMEOUT;
        }

        HAL_Delay(1);
    }
}

/**
 * @brief  陀螺零偏校准
 * @note   原理：静止时陀螺理论输出为 0，实测的平均值就是零偏。
 *         采样间隔 5 ms，200 次约 1 秒。校准期间不能晃动板子。
 */
IMU_Status_t IMU_CalibrateGyro(uint16_t samples)
{
    int32_t  sum[3];
    IMU_Raw3_t acc;
    IMU_Raw3_t gyr;
    uint16_t i;
    float    lsb_dps;
    IMU_Status_t st;

    if (s_inited == 0U)
    {
        return IMU_ERR_NOT_INIT;
    }

    if (samples == 0U)
    {
        samples = 200U;
    }
    if (samples > 1000U)
    {
        /* 上限 1000 次，防止 int32 累加溢出 */
        samples = 1000U;
    }

    sum[0] = 0;
    sum[1] = 0;
    sum[2] = 0;

    for (i = 0U; i < samples; i++)
    {
        st = IMU_ReadRaw(&acc, &gyr, 0);
        if (st != IMU_OK)
        {
            return st;
        }

        sum[0] += (int32_t)gyr.x;
        sum[1] += (int32_t)gyr.y;
        sum[2] += (int32_t)gyr.z;

        HAL_Delay(5);
    }

    /* 把平均 LSB 换算成 dps */
    lsb_dps = s_gyr_sens_mdps[s_cfg.gyr_fs] / 1000.0f;

    s_gyro_bias[0] = ((float)sum[0] / (float)samples) * lsb_dps;
    s_gyro_bias[1] = ((float)sum[1] / (float)samples) * lsb_dps;
    s_gyro_bias[2] = ((float)sum[2] / (float)samples) * lsb_dps;

    return IMU_OK;
}

/**
 * @brief  取当前零偏（dps）
 */
void IMU_GetGyroBias(float *bx, float *by, float *bz)
{
    if (bx != 0)
    {
        *bx = s_gyro_bias[0];
    }
    if (by != 0)
    {
        *by = s_gyro_bias[1];
    }
    if (bz != 0)
    {
        *bz = s_gyro_bias[2];
    }
}

/*==============================================================================
 *                            对外接口：辅助
 *============================================================================*/

/**
 * @brief  把数据就绪信号接到 INT1
 * @note   引脚默认推挽、高有效（IF_CFG 的 H_LACTIVE=0、PP_OD=0）。
 *         接 MCU 时用上升沿触发即可。
 */
IMU_Status_t IMU_EnableDrdyInt1(uint8_t en)
{
    uint8_t val;

    val = (en != 0U) ? (uint8_t)(IMU_INT1_DRDY_XL | IMU_INT1_DRDY_G) : 0x00U;

    return imu_write_reg(IMU_REG_INT1_CTRL, val);
}

/**
 * @brief  读状态寄存器
 */
IMU_Status_t IMU_ReadStatus(uint8_t *status)
{
    if (status == 0)
    {
        return IMU_ERR_PARAM;
    }

    return imu_read_regs(IMU_REG_STATUS, status, 1U);
}

/**
 * @brief  写寄存器（调试/扩展用）
 */
IMU_Status_t IMU_WriteReg(uint8_t reg, uint8_t val)
{
    return imu_write_reg(reg, val);
}

/**
 * @brief  读寄存器（调试/扩展用）
 */
IMU_Status_t IMU_ReadReg(uint8_t reg, uint8_t *val)
{
    if (val == 0)
    {
        return IMU_ERR_PARAM;
    }

    return imu_read_regs(reg, val, 1U);
}

/**
 * @brief  当前加速度灵敏度，mg/LSB
 */
float IMU_GetAccLsbMg(void)
{
    if (s_inited == 0U)
    {
        return 0.0f;
    }

    return s_acc_sens_mg[s_cfg.acc_fs];
}

/**
 * @brief  当前陀螺灵敏度，dps/LSB
 */
float IMU_GetGyrLsbDps(void)
{
    if (s_inited == 0U)
    {
        return 0.0f;
    }

    return s_gyr_sens_mdps[s_cfg.gyr_fs] / 1000.0f;
}

/*==============================================================================
 *                七、CPR 按压监测（位移深度 / 频率 / 次数）
 *============================================================================*/

/*
 * 测量原理（为什么不再做二次积分）：
 *
 *   按压是准周期的上下运动，位移 d(t) 与加速度 a(t) 满足 a = d''。
 *   对一个周期为 T 的近似正弦运动，有：
 *
 *       d_pp = a_pp / ω² ,   ω = 2π / T
 *
 *   只需要测出一个周期内竖直加速度的 RMS 幅值 a_rms 和周期 T，
 *   就能直接算出位移峰峰值，完全不需要积分：
 *       d_pp = 2√2 · a_rms / ω²
 *   这里用 RMS 而不是峰峰值，是因为峰峰值对波形里的折角/冲击极其敏感
 *   （一个尖峰就能让结果翻倍），RMS 只看能量，抗冲击能力强得多。
 *
 *   这样做的好处：
 *     - 不会漂移：积分器最怕的零偏、转动、冲击，在这里只影响当前这一个
 *       周期，下一周期自动恢复；
 *     - 对低频晃动不敏感：峰峰值只看波形起伏，直流偏置不参与计算；
 *     - 不需要"姿态保护/复位"这类容易误触发的逻辑。
 *
 *   代价：深度和波形形状有关（下压快、回弹慢的波形，峰峰值偏大），
 *   所以结果要乘一个标定增益。默认 1.0，用一次标准深度按压标定即可。
 */

/* 二阶 IIR（RBJ cookbook，巴特沃斯 Q=0.7071） */
typedef struct
{
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float z1;
    float z2;
} CPR_Biquad_t;

static CPR_Config_t s_cpr_cfg;          /* 当前配置 */
static CPR_Biquad_t s_cpr_hp1;          /* 高通第 1 级（两级级联 = 4 阶） */
static CPR_Biquad_t s_cpr_hp2;          /* 高通第 2 级 */
static CPR_Biquad_t s_cpr_lp;           /* 低通 */

static float   s_cpr_g[3];              /* 重力方向估计（单位向量） */
static uint8_t s_cpr_g_ok;              /* 重力是否已初始化 */

static float   s_cpr_av_sq;             /* 本周期 av² 累加 */
static uint32_t s_cpr_n;                /* 本周期采样点数 */
static float   s_cpr_gmax;              /* 本周期最大合角速度，dps */
static float   s_cpr_d_hist[3];         /* 最近 3 次深度，用于中值滤波 */
static uint8_t s_cpr_d_idx;             /* 深度历史写指针 */
static uint8_t s_cpr_d_cnt;             /* 深度历史有效个数 */

static float   s_cpr_t;                 /* 累计运行时间 s */
static float   s_cpr_t_cross;           /* 上一次上升过零时刻 */
static uint8_t s_cpr_have_cross;        /* 是否已经有参考过零点 */
static uint8_t s_cpr_positive;          /* 当前是否在正半周 */

static float   s_cpr_rate;              /* 平滑后的按压频率 */
static float   s_cpr_depth;             /* 最近一次深度 */
static float   s_cpr_depth_avg;         /* 平滑后的深度（推荐显示这个） */
static float   s_cpr_t_event;           /* 上一次有效按压时间 */
static uint32_t s_cpr_count;            /* 累计按压次数 */

static float   s_cpr_hyst = 60.0f;      /* 过零迟滞（自适应），mg */
static float   s_cpr_period_avg = 0.5f; /* 最近的平均按压周期，s */
static uint8_t s_cpr_idle = 1U;         /* 1 = 处于空闲（无按压）状态 */
static float   s_cpr_rms_avg;           /* 最近按压的加速度 RMS 均值，mg */
static uint16_t s_cpr_cross_n;          /* 检测到的上升过零次数 */
static uint16_t s_cpr_rej_period;       /* 周期超范围丢弃次数 */
static uint16_t s_cpr_rej_depth;        /* 深度超范围丢弃次数 */
static uint16_t s_cpr_rej_gyro;         /* 转动过大丢弃次数 */

static float   s_cpr_gain = 1.0f;       /* 深度标定增益 */
static uint8_t s_cpr_inited;            /* 是否已初始化 */

/**
 * @brief  初始化一个二阶滤波器
 * @param  f         滤波器状态
 * @param  fs        采样率 Hz
 * @param  fc        截止频率 Hz
 * @param  highpass  1=高通，0=低通
 */
static void cpr_biquad_init(CPR_Biquad_t *f, float fs, float fc, uint8_t highpass)
{
    float w0;
    float cw;
    float sw;
    float alpha;
    float a0;

    if (fc > (fs * 0.45f))
    {
        fc = fs * 0.45f;
    }
    if (fc < 0.05f)
    {
        fc = 0.05f;
    }

    w0    = 6.2831853f * fc / fs;
    cw    = cosf(w0);
    sw    = sinf(w0);
    alpha = sw / 1.4142136f;            /* 2*Q，Q = 0.7071 */
    a0    = 1.0f + alpha;

    if (highpass != 0U)
    {
        f->b0 = (1.0f + cw) * 0.5f / a0;
        f->b1 = -(1.0f + cw) / a0;
        f->b2 = f->b0;
    }
    else
    {
        f->b0 = (1.0f - cw) * 0.5f / a0;
        f->b1 = (1.0f - cw) / a0;
        f->b2 = f->b0;
    }

    f->a1 = -2.0f * cw / a0;
    f->a2 = (1.0f - alpha) / a0;
    f->z1 = 0.0f;
    f->z2 = 0.0f;
}

/**
 * @brief  执行一次二阶滤波（转置直接 II 型）
 */
static float cpr_biquad_run(CPR_Biquad_t *f, float x)
{
    float y;

    y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->a1 * y + f->z2;
    f->z2 = f->b2 * x - f->a2 * y;

    return y;
}

/**
 * @brief  默认配置
 */
static void cpr_default_config(CPR_Config_t *c)
{
    c->fs            = 120.0f;
    c->hp_hz         = 1.0f;
    c->lp_hz         = 8.0f;
    c->cross_hyst_mg = 30.0f;
    c->warmup_s      = 2.0f;
    c->min_depth_mm  = 10.0f;
    c->max_depth_mm  = 150.0f;
    c->gravity_tau_s = 1.0f;
}

/**
 * @brief  初始化 CPR 算法
 */
void CPR_Init(const CPR_Config_t *cfg)
{
    if (cfg != 0)
    {
        s_cpr_cfg = *cfg;
    }
    else
    {
        cpr_default_config(&s_cpr_cfg);
    }

    if (s_cpr_cfg.fs < 20.0f)
    {
        s_cpr_cfg.fs = 120.0f;
    }
    if (s_cpr_cfg.gravity_tau_s < 0.1f)
    {
        s_cpr_cfg.gravity_tau_s = 1.0f;
    }

    cpr_biquad_init(&s_cpr_hp1, s_cpr_cfg.fs, s_cpr_cfg.hp_hz, 1U);
    cpr_biquad_init(&s_cpr_hp2, s_cpr_cfg.fs, s_cpr_cfg.hp_hz, 1U);
    cpr_biquad_init(&s_cpr_lp,  s_cpr_cfg.fs, s_cpr_cfg.lp_hz,  0U);

    CPR_Reset();
    s_cpr_inited = 1U;
}

/**
 * @brief  清空算法状态
 */
void CPR_Reset(void)
{
    s_cpr_hp1.z1 = 0.0f;
    s_cpr_hp1.z2 = 0.0f;
    s_cpr_hp2.z1 = 0.0f;
    s_cpr_hp2.z2 = 0.0f;
    s_cpr_lp.z1  = 0.0f;
    s_cpr_lp.z2  = 0.0f;

    s_cpr_g[0] = 0.0f;
    s_cpr_g[1] = 0.0f;
    s_cpr_g[2] = 0.0f;
    s_cpr_g_ok = 0U;

    s_cpr_av_sq = 0.0f;
    s_cpr_n     = 0U;
    s_cpr_gmax  = 0.0f;

    s_cpr_d_hist[0] = 0.0f;
    s_cpr_d_hist[1] = 0.0f;
    s_cpr_d_hist[2] = 0.0f;
    s_cpr_d_idx     = 0U;
    s_cpr_d_cnt     = 0U;

    s_cpr_t          = 0.0f;
    s_cpr_t_cross    = 0.0f;
    s_cpr_have_cross = 0U;
    s_cpr_positive   = 0U;

    s_cpr_rate      = 0.0f;
    s_cpr_depth     = 0.0f;
    s_cpr_depth_avg = 0.0f;
    s_cpr_t_event   = 0.0f;
    s_cpr_count     = 0U;

    s_cpr_hyst       = 60.0f;
    s_cpr_period_avg = 0.5f;
    s_cpr_idle       = 1U;
    s_cpr_rms_avg    = 0.0f;
    s_cpr_cross_n   = 0U;
    s_cpr_rej_period = 0U;
    s_cpr_rej_depth = 0U;
    s_cpr_rej_gyro  = 0U;
}

/**
 * @brief  设置深度标定增益
 */
void CPR_SetDepthGain(float gain)
{
    if ((gain > 0.2f) && (gain < 5.0f))
    {
        s_cpr_gain = gain;
    }
}

/**
 * @brief  送一帧数据，检测一次按压并计算深度
 * @retval 1 = 完成一次按压
 */
uint8_t CPR_Update(const IMU_Data_t *imu, float dt, CPR_Result_t *out)
{
    float ax;
    float ay;
    float az;
    float amag;
    float gmag;
    float gn;
    float ux;
    float uy;
    float uz;
    float av;
    float alpha;
    float a_rms;
    float period;
    float half;
    float w;
    float depth;
    float r;
    uint8_t event = 0U;

    if (out == 0)
    {
        return 0U;
    }

    out->disp_mm     = 0.0f;
    out->vel_mm_s    = 0.0f;
    out->depth_mm    = 0.0f;
    out->depth_avg_mm = 0.0f;
    out->rate_cpm    = 0.0f;
    out->count       = 0U;
    out->t_ms        = 0U;
    out->interval_ms = 0U;
    out->valid       = 0U;
    out->ready       = 0U;
    out->acc_v_mg    = 0.0f;
    out->acc_mag_mg  = 0.0f;
    out->gyr_mag_dps = 0.0f;
    out->stat        = 0U;
    out->cross_n     = s_cpr_cross_n;
    out->rej_period  = s_cpr_rej_period;
    out->rej_depth   = s_cpr_rej_depth;
    out->rej_gyro    = s_cpr_rej_gyro;

    if (imu == 0)
    {
        return 0U;
    }
    if (dt <= 0.0f)
    {
        return 0U;
    }
    if (dt > 0.2f)
    {
        dt = 0.2f;
    }
    if (s_cpr_inited == 0U)
    {
        CPR_Init(0);
    }

    s_cpr_t += dt;

    ax = imu->acc_mg.x;
    ay = imu->acc_mg.y;
    az = imu->acc_mg.z;

    amag = sqrtf(ax * ax + ay * ay + az * az);
    gmag = sqrtf(imu->gyr_dps.x * imu->gyr_dps.x +
                imu->gyr_dps.y * imu->gyr_dps.y +
                imu->gyr_dps.z * imu->gyr_dps.z);

    out->acc_mag_mg  = amag;
    out->gyr_mag_dps = gmag;
    out->count       = s_cpr_count;
    out->depth_mm    = s_cpr_depth;
    out->depth_avg_mm = s_cpr_depth_avg;
    out->rate_cpm    = s_cpr_rate;
    out->ready       = (s_cpr_t >= s_cpr_cfg.warmup_s) ? 1U : 0U;

    if (amag < 100.0f)
    {
        return 0U;                      /* 完全失重，数据不可信 */
    }

    /*------------------------------------------------------------------
     * 1. 重力方向（慢速低通）
     *----------------------------------------------------------------*/
    if (s_cpr_g_ok == 0U)
    {
        s_cpr_g[0] = ax / amag;
        s_cpr_g[1] = ay / amag;
        s_cpr_g[2] = az / amag;
        s_cpr_g_ok = 1U;
    }
    else
    {
        alpha = dt / (s_cpr_cfg.gravity_tau_s + dt);
        s_cpr_g[0] += (ax / amag - s_cpr_g[0]) * alpha;
        s_cpr_g[1] += (ay / amag - s_cpr_g[1]) * alpha;
        s_cpr_g[2] += (az / amag - s_cpr_g[2]) * alpha;

        gn = sqrtf(s_cpr_g[0] * s_cpr_g[0] +
                   s_cpr_g[1] * s_cpr_g[1] +
                   s_cpr_g[2] * s_cpr_g[2]);
        if (gn < 0.1f)
        {
            gn = 1.0f;
        }
        s_cpr_g[0] /= gn;
        s_cpr_g[1] /= gn;
        s_cpr_g[2] /= gn;
    }

    ux = s_cpr_g[0];
    uy = s_cpr_g[1];
    uz = s_cpr_g[2];

    /*------------------------------------------------------------------
     * 2. 竖直加速度，去掉 1 g
     *----------------------------------------------------------------*/
    av = ax * ux + ay * uy + az * uz - 1000.0f;

    /*------------------------------------------------------------------
     * 3. 带通：0.8 Hz 四阶高通 + 20 Hz 低通
     *    高通压掉手的慢移和重力投影误差，低通压掉传感器噪声
     *----------------------------------------------------------------*/
    av = cpr_biquad_run(&s_cpr_hp1, av);
    av = cpr_biquad_run(&s_cpr_hp2, av);
    av = cpr_biquad_run(&s_cpr_lp, av);

    out->acc_v_mg = av;

    if (s_cpr_t < s_cpr_cfg.warmup_s)
    {
        return 0U;                      /* 预热期，滤波器还没稳定 */
    }

    /* 超过 3 s 没有新按压：频率清零，深度平滑也重新开始。
     * 否则停手一段时间后，avg 还停留在上一次的旧值，看起来对不上 */
    if ((s_cpr_t - s_cpr_t_event) > 3.0f)
    {
        /* 只在“刚进入空闲”时复位一次。如果每帧都清，过零永远攒不成
         * 一个完整周期，就会出现“按了完全没反应”（之前踩过这个坑） */
        if (s_cpr_idle == 0U)
        {
            s_cpr_idle      = 1U;
            s_cpr_rate      = 0.0f;
            s_cpr_depth     = 0.0f;
            s_cpr_depth_avg = 0.0f;
            s_cpr_d_cnt     = 0U;
            s_cpr_d_idx     = 0U;
            s_cpr_d_hist[0] = 0.0f;
            s_cpr_d_hist[1] = 0.0f;
            s_cpr_d_hist[2] = 0.0f;

            s_cpr_have_cross = 0U;
            s_cpr_av_sq      = 0.0f;
            s_cpr_n          = 0U;
            s_cpr_gmax       = 0.0f;
            s_cpr_positive   = 0U;
        }
    }

    /*------------------------------------------------------------------
     * 4. 一个周期内的能量和最大角速度
     *    用 av² 累加算 RMS，而不是记最大最小值：
     *    峰峰值对波形里的"折角/冲击"极其敏感（一个尖峰就能翻倍），
     *    RMS 只看整体能量，抗冲击能力强得多。
     *----------------------------------------------------------------*/
    s_cpr_av_sq += av * av;
    s_cpr_n++;

    if (gmag > s_cpr_gmax)
    {
        s_cpr_gmax = gmag;
    }

    /*------------------------------------------------------------------
     * 5. 半周期检测：一个"下压 + 回弹"记一次按压
     *
     *    av 由正变负 = 开始下压；由负变正 = 下压结束。
     *    一次按压就是一个负半周，所以用"负半周时长 × 2"估计周期。
     *    这样偶发的单次按压也能立刻算出深度和频率，
     *    不需要等下一次按压来测周期（旧做法的最大毛病）。
     *----------------------------------------------------------------*/
    if (s_cpr_positive == 0U)
    {
        if (av > s_cpr_hyst)
        {
            half = s_cpr_t - s_cpr_t_cross;

            /* 周期必须落在当前节奏附近：比平均周期快 25% 以上的，
             * 判为回弹小起伏（它的周期短、深度必然小） */
            if ((s_cpr_have_cross != 0U) &&
                (half >= 0.12f) && (half <= 0.50f) &&
                ((2.0f * half) >= (0.75f * s_cpr_period_avg)))
            {
                period = 2.0f * half;

                if (s_cpr_n > 0U)
                {
                    a_rms = sqrtf(s_cpr_av_sq / (float)s_cpr_n);
                }
                else
                {
                    a_rms = 0.0f;
                }

                /* 自适应迟滞：本半周 RMS 的 30%，限制 40~100 mg */
                s_cpr_hyst = 0.30f * a_rms;
                if (s_cpr_hyst < 40.0f)
                {
                    s_cpr_hyst = 40.0f;
                }
                if (s_cpr_hyst > 100.0f)
                {
                    s_cpr_hyst = 100.0f;
                }

                /* 明显小于近期平均的，是回弹小起伏，不单独计数 */
                if ((a_rms > 10.0f) &&
                    ((s_cpr_rms_avg <= 20.0f) ||
                     (a_rms >= 0.5f * s_cpr_rms_avg)))
                {
                    w = 6.2831853f / period;
                    depth = s_cpr_gain *
                            (2.8284271f * a_rms * 9.80665f) / (w * w);

                    if ((depth >= s_cpr_cfg.min_depth_mm) &&
                        (depth <= s_cpr_cfg.max_depth_mm))
                    {
                        float med;

                        s_cpr_rms_avg = (s_cpr_rms_avg <= 0.0f)
                                        ? a_rms
                                        : (0.8f * s_cpr_rms_avg + 0.2f * a_rms);

                        s_cpr_depth   = depth;
                        s_cpr_count++;
                        s_cpr_t_event = s_cpr_t;

                        /* 中值滤波：连续 3 次取中间值，剔除单次异常 */
                        s_cpr_d_hist[s_cpr_d_idx] = depth;
                        s_cpr_d_idx = (uint8_t)((s_cpr_d_idx + 1U) % 3U);
                        if (s_cpr_d_cnt < 3U)
                        {
                            s_cpr_d_cnt++;
                        }

                        med = depth;
                        if (s_cpr_d_cnt >= 3U)
                        {
                            float h0 = s_cpr_d_hist[0];
                            float h1 = s_cpr_d_hist[1];
                            float h2 = s_cpr_d_hist[2];

                            if (((h0 >= h1) && (h0 <= h2)) ||
                                ((h0 >= h2) && (h0 <= h1)))
                            {
                                med = h0;
                            }
                            else if (((h1 >= h0) && (h1 <= h2)) ||
                                     ((h1 >= h2) && (h1 <= h0)))
                            {
                                med = h1;
                            }
                            else
                            {
                                med = h2;
                            }
                        }

                        if (s_cpr_depth_avg <= 0.0f)
                        {
                            s_cpr_depth_avg = med;
                        }
                        else
                        {
                            s_cpr_depth_avg = 0.6f * s_cpr_depth_avg + 0.4f * med;
                        }

                        r = 60.0f / period;
                        if (s_cpr_rate <= 0.0f)
                        {
                            s_cpr_rate = r;
                        }
                        else
                        {
                            s_cpr_rate = 0.8f * s_cpr_rate + 0.2f * r;
                        }

                        s_cpr_idle       = 0U;
                        s_cpr_period_avg = 0.8f * s_cpr_period_avg + 0.2f * period;

                        out->t_ms        = HAL_GetTick();
                        out->interval_ms = (uint32_t)(period * 1000.0f + 0.5f);

                        event = 1U;
                    }
                    else
                    {
                        s_cpr_rej_depth++;
                    }
                }
                else
                {
                    s_cpr_rej_period++;
                }
            }
            else if (s_cpr_have_cross != 0U)
            {
                s_cpr_rej_period++;         /* 半周过短/过长，丢弃 */
            }

            s_cpr_positive   = 1U;
            s_cpr_have_cross = 0U;          /* 等下一次下压 */
        }
    }
    else
    {
        if (av < -s_cpr_hyst)
        {
            /* 开始一次新的下压：从这里开始累计能量 */
            s_cpr_positive   = 0U;
            s_cpr_have_cross = 1U;
            s_cpr_t_cross    = s_cpr_t;
            s_cpr_av_sq      = av * av;
            s_cpr_n          = 1U;
            s_cpr_gmax       = gmag;
        }
    }

    /*------------------------------------------------------------------
     * 6. 输出
     *----------------------------------------------------------------*/
    out->depth_mm = s_cpr_depth;
    out->depth_avg_mm = s_cpr_depth_avg;
    out->rate_cpm = s_cpr_rate;
    out->count    = s_cpr_count;
    out->valid    = ((s_cpr_depth >= s_cpr_cfg.min_depth_mm) &&
                     (s_cpr_depth <= s_cpr_cfg.max_depth_mm)) ? 1U : 0U;

    return event;
}
