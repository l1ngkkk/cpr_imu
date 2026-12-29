/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "imu_process.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 调试开关：正式使用时都设为 0，串口只保留每次按压的 # 行。
 * 需要看波形或状态时再改回 1。 */
#define CPR_DEBUG_STATUS   0   /* 1 = 每秒打印 av / depth / rate / [diag] */
#define CPR_DEBUG_WAVE     0   /* 1 = 30 Hz 打印 W 行波形 */

/*------------------------------------------------------------------------------
 * 采集协议（和 serial_logger.py 对应）
 *
 *   下位机通过 USART2 实体串口（PA2=TX, PA3=RX, 115200）和上位机通信，
 *   经 USB-TTL 接电脑 COM 口；USB CDC 不再用于采集。
 *   只读取一颗 IMU（0x6B 优先，找不到再试 0x6A），输出 8 列原始数据。
 *
 *   上位机打开串口后先等 "# READY"，再发单字节命令：
 *       'S' 或 '1'  -> 开始
 *       'X' 或 '0'  -> 中止（采集过程中有效）
 *       'T<秒>\n'   -> 设置本次采集时长（1~600 s，默认 40 s）
 *
 *   下位机收到 S：回 "# ACK" -> 立即回 "# BEGIN" -> 连续发数据
 *                 -> 回 "# EOF ..." -> 回到空闲，每 0.5 s 打一行 "# READY"
 *
 *   准备倒计时（语音提示 + 5 s）由上位机负责，板端不再等待：
 *   上位机播完"开始按压"后才发 S，数据随即开始。
 *
 *   数据行：t_ms,ax,ay,az,gx,gy,gz,temp
 *----------------------------------------------------------------------------*/
#define CAPTURE_DELAY_MS   0U      /* 板端倒计时已取消，由上位机语音流程控制 */
#define CAPTURE_SECONDS    40U     /* 默认采集时长；上位机可用 T<秒> 覆盖 */
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static uint8_t g_imu_addr[2];      /* 检测到的 IMU 7 位地址 */
static uint8_t g_imu_count;        /* 1 或 2 */

/* USER CODE END PV */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief  I2C 总线扫描：打印 0x08~0x77 之间所有有应答的 7 位地址
 * @note   用来判断“芯片到底在不在总线上、地址是 0x6A 还是 0x6B”
 */
static void imu_i2c_scan(void)
{
    uint8_t addr;
    uint8_t found = 0;

    printf("I2C scan (7-bit):");

    for (addr = 0x08; addr <= 0x77; addr++)
    {
        if (IMU_ProbeAddr(addr) == IMU_OK)
        {
            printf(" 0x%02X", addr);
            found = 1;
        }
    }

    if (found == 0)
    {
        printf(" <no device>");
    }

    printf("\r\n");
}

/**
 * @brief  微秒级粗延时（总线恢复用，72 MHz 下近似）
 */
static void imu_delay_us(uint32_t us)
{
    volatile uint32_t n = us * 20U;
    while (n-- != 0U)
    {
        __NOP();
    }
}

/**
 * @brief  I2C 总线级恢复：SCL/SDA 切 GPIO，补 9 个时钟释放被从机拉死的 SDA，
 *         再补一个 STOP，最后交还给 I2C 外设
 * @note   从机在读传输中途被打断时可能一直拉着 SDA，仅 DeInit/Init 救不回来
 */
static void imu_i2c_bus_clear(void)
{
    GPIO_InitTypeDef g = {0};
    uint8_t i;

    g.Pin = GPIO_PIN_6 | GPIO_PIN_7;      /* PB6=SCL, PB7=SDA */
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);

    for (i = 0U; i < 9U; i++)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        imu_delay_us(5);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        imu_delay_us(5);
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET)
        {
            break;                        /* SDA 已释放 */
        }
    }

    /* STOP: SDA 拉低 -> SCL 拉高 -> SDA 拉高 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);
    imu_delay_us(5);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    imu_delay_us(5);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
    imu_delay_us(5);
}

/**
 * @brief  重新初始化 I2C 外设
 * @note   STM32F1 的 I2C 遇总线错误(BERR/ARLO)后 BUSY 标志会锁死，
 *         必须 DeInit + Init 复位状态机；先做总线级恢复释放 SDA。
 *         运行时丢 IMU 与上电都走这里，保证两条路径恢复能力一致。
 */
static void imu_i2c_recover(void)
{
    imu_i2c_bus_clear();
    HAL_I2C_DeInit(&hi2c1);
    HAL_I2C_Init(&hi2c1);
}

/**
 * @brief  等上位机发开始命令，同时每 0.5 秒打印一次 "# READY"
 * @note   READY 既是心跳，也是“可以发命令”的提示：上位机打开 USB 串口后
 *         先等 READY 再发 'S'，就不会因为板子还在初始化而丢命令。
 */
static void wait_for_start(void)
{
    uint32_t last = HAL_GetTick();

    for (;;)
    {
        if (Comm_GetCmd(100U) == COMM_CMD_START)
        {
            return;
        }

        if ((HAL_GetTick() - last) >= 500U)
        {
            printf("# READY\r\n");
            last = HAL_GetTick();
        }
    }
}

/**
 * @brief  开始采集前的板端等待（现已设为 0，倒计时由上位机语音流程负责）
 * @retval 1 = 可以开始；0 = 期间收到停止命令
 * @note   保留此函数以便将来恢复板端倒计时；每 20 ms 查一次串口。
 */
static uint8_t capture_countdown(void)
{
#if (CAPTURE_DELAY_MS > 0U)
    uint32_t t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < CAPTURE_DELAY_MS)
    {
        if (Comm_GetCmd(20U) == COMM_CMD_STOP)
        {
            return 0U;
        }
    }
#else
    /* 板端无倒计时：只查一次有没有停止命令 */
    if (Comm_GetCmd(20U) == COMM_CMD_STOP)
    {
        return 0U;
    }
#endif

    return 1U;
}

/**
 * @brief  初始化单颗 IMU：先试 0x6B（SA0 接 VCC），找不到再试 0x6A（SA0 接 GND）
 * @retval 1 = 找到并初始化成功；0 = 没有设备
 * @note   只使用第一颗检测到的 IMU，不再同时读两颗。
 */
static uint8_t imu_detect(IMU_Config_t *cfg)
{
    static const uint8_t addrs[2] = { 0x6BU, 0x6AU };
    uint8_t i;
    IMU_Status_t st;

    g_imu_count = 0U;

    for (i = 0U; i < 2U; i++)
    {
        if (IMU_ProbeAddr(addrs[i]) != IMU_OK)
        {
            continue;
        }

        st = IMU_InitAt(addrs[i], cfg);
        if (st == IMU_OK)
        {
            g_imu_addr[0] = addrs[i];
            g_imu_count = 1U;
            printf("# IMU at 0x%02X init OK\r\n", (unsigned)addrs[i]);
            return 1U;
        }

        printf("# IMU at 0x%02X init FAIL (%d)\r\n",
               (unsigned)addrs[i], (int)st);
    }

    printf("# no IMU found\r\n");
    return 0U;
}

/**
 * @brief  连续采集单颗 IMU 原始数据，从 USB CDC 输出 CSV
 * @param  seconds 采集时长（秒）
 * @retval 实际发出的样本数
 * @note   120 Hz，每行约 30 字节，USB 全速 CDC 完全够用。
 *         输出 8 列：t_ms,ax,ay,az,gx,gy,gz,temp
 */
static uint32_t log_raw_data(uint32_t seconds)
{
    IMU_Raw3_t acc;
    IMU_Raw3_t gyr;
    int16_t temp;
    uint8_t ok;
    uint32_t fail = 0U;
    uint8_t buf[128];
    uint32_t t0;
    uint32_t t;
    uint32_t n = 0U;
    uint32_t k = 0U;
    uint32_t next_mark = 10000U;
    uint8_t  aborted = 0U;
    IMU_Status_t imu_st;
    IMU_Config_t imu_cfg;

    IMU_DefaultConfig(&imu_cfg);

    if (g_imu_count == 0U)
    {
        printf("# NO IMU, nothing to log\r\n");
        printf("# EOF elapsed=0 samples=0 aborted\r\n");
        return 0U;
    }

    printf("# LSM6DSV raw log (single IMU)\r\n");
    printf("# ODR=120Hz  FS_XL=+-4g  FS_G=+-500dps\r\n");
    printf("# ax,ay,az: 0.122 mg/LSB    gx,gy,gz: 17.5 mdps/LSB\r\n");
    printf("# imu_addr=0x%02X\r\n", (unsigned)g_imu_addr[0]);
    printf("# t_ms,ax,ay,az,gx,gy,gz,temp\r\n");

    t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < (seconds * 1000U))
    {
        /* 每 8 帧（约 66 ms）查一次串口：既保证“停止”能被及时响应，
         * 又不会因为频繁调用 HAL_UART_Receive 把采样率拖下来 */
        k++;
        if ((k % 8U) == 0U)
        {
            if (Comm_GetCmd(0U) == COMM_CMD_STOP)
            {
                aborted = 1U;
                break;
            }
        }

        t = HAL_GetTick() - t0;

        ok = 0U;
        imu_st = IMU_WaitDataReadyAt(g_imu_addr[0], 20U);
        if (imu_st == IMU_OK)
        {
            imu_st = IMU_ReadRawAt(g_imu_addr[0], &acc, &gyr, &temp);
        }

        if (imu_st == IMU_OK)
        {
            ok = 1U;
            fail = 0U;
        }
        else
        {
            fail++;

            /* 连续约 0.07 s 读不到：总线级恢复 + 重初始化（最多 3 轮） */
            if (fail >= 8U)
            {
                uint8_t try_n;
                printf("# IMU lost, recover...\r\n");
                for (try_n = 0U; try_n < 3U; try_n++)
                {
                    imu_i2c_recover();
                    HAL_Delay(5);
                    if (IMU_InitAt(g_imu_addr[0], &imu_cfg) == IMU_OK)
                    {
                        printf("# IMU reinit OK\r\n");
                        break;
                    }
                    printf("# IMU reinit FAIL (try %d)\r\n", (int)(try_n + 1U));
                }
                fail = 0U;
            }
        }

        {
            int len = sprintf((char *)buf,
                              "%lu,%d,%d,%d,%d,%d,%d,%d\r\n",
                              (unsigned long)t,
                              ok ? (int)acc.x : -1,
                              ok ? (int)acc.y : -1,
                              ok ? (int)acc.z : -1,
                              ok ? (int)gyr.x : -1,
                              ok ? (int)gyr.y : -1,
                              ok ? (int)gyr.z : -1,
                              ok ? (int)temp : -1);

            Comm_Send(buf, (uint16_t)len);
            n++;
        }

        if ((HAL_GetTick() - t0) >= next_mark)
        {
            int mlen = sprintf((char *)buf, "# %lu s, %lu samples\r\n",
                               (unsigned long)(next_mark / 1000U),
                               (unsigned long)n);

            /* 不要在这里用 printf：printf 会走 C 库 + fputc + USB，
             * 在 120 Hz 数据流中间容易和 USB 中断抢状态。直接组包发。 */
            Comm_Send(buf, (uint16_t)mlen);
            next_mark += 10000U;
        }
    }

    {
        int mlen = sprintf((char *)buf, "# EOF elapsed=%lu samples=%lu%s\r\n",
                           (unsigned long)((HAL_GetTick() - t0) / 1000U),
                           (unsigned long)n,
                           (aborted != 0U) ? " aborted" : "");

        Comm_Send(buf, (uint16_t)mlen);
    }

    return n;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  IMU_Config_t imu_cfg;

  printf("\r\nLSM6DSV raw capture start\r\n");

  IMU_DefaultConfig(&imu_cfg);          /* 120 Hz / +-4 g / +-500 dps */
  imu_cfg.acc_odr = IMU_ODR_120;
  imu_cfg.gyr_odr = IMU_ODR_120;

  /* 先把 I2C 外设复位干净，再初始化单颗 IMU（0x6B 优先，其次 0x6A） */
  imu_i2c_recover();
  HAL_Delay(20);

  g_imu_count = imu_detect(&imu_cfg);
  printf("# IMU detected: %d\r\n", (int)g_imu_count);
  if (g_imu_count == 0U)
  {
      printf("# NO IMU FOUND (check SA0: GND=0x6A, VCC=0x6B)\r\n");
      imu_i2c_scan();
  }

  /* 初始化完成后不再自动采集，等上位机发 'S'。
   * 一次完整流程（准备倒计时在上位机侧）：
   *   # READY -> 上位机发 S -> # ACK -> # BEGIN
   *   -> 数据 -> # EOF -> # READY（等待下一次）
   */
  printf("# READY\r\n");

  for (;;)
  {
      wait_for_start();

      printf("# ACK\r\n");

      if (capture_countdown() == 0U)
      {
          printf("# ABORT countdown\r\n");
          printf("# READY\r\n");
          continue;
      }

      printf("# BEGIN\r\n");
      (void)log_raw_data(Comm_GetCaptureSeconds());

      printf("# READY\r\n");
  }
  /* USER CODE END 2 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
