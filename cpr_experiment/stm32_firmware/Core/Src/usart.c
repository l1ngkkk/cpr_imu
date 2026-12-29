/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   USART2 实体串口：采集协议单通道（命令接收 + 数据/printf 发送）
  * @note    PA2 = TX, PA3 = RX, 115200 8N1。取代 USB CDC 虚拟串口。
  *          协议与上位机 serial_logger.py 对应：
  *            '# READY' 空闲心跳；'S' 开始；'X' 中止；'T<秒>\n' 设时长。
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"
#include <stdio.h>
#include <string.h>

/* USER CODE BEGIN 0 */

/* 收到的命令环形队列：RX 中断里写，Comm_GetCmd 在主循环读 */
static volatile uint8_t s_cmd_q[CDC_CMD_QUEUE_SIZE];
static volatile uint8_t s_cmd_head = 0U;
static volatile uint8_t s_cmd_tail = 0U;

/* 采集时长：默认 40 s；上位机可以发 "T60\n" 改成 60 s */
static uint32_t s_capture_seconds = 40U;
static uint8_t  s_dur_active = 0U;
static uint32_t s_dur_value = 0U;

/* 单字节中断接收缓冲 */
static uint8_t s_rx_byte = 0U;

/* USER CODE END 0 */

UART_HandleTypeDef huart2;

/* USART2 init function */
void MX_USART2_UART_Init(void)
{
  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* 启动单字节中断接收（回调里重新武装） */
  HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);

  /* USER CODE END USART2_Init 2 */
}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspInit 0 */

  /* USER CODE END USART2_MspInit 0 */
    /* USART2 clock enable */
    __HAL_RCC_USART2_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART2 interrupt Init */
    HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspInit 1 */

  /* USER CODE END USART2_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{
  if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspDeInit 0 */

  /* USER CODE END USART2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART2_CLK_DISABLE();

    /**USART2 GPIO Configuration
    PA2     ------> USART2_TX
    PA3     ------> USART2_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_2|GPIO_PIN_3);

    /* USART2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspDeInit 1 */

  /* USER CODE END USART2_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/*==============================================================================
 *                  命令接收（RX 中断）与采集协议接口
 *============================================================================*/

/**
  * @brief  串口接收完成回调：把命令相关字节入队，再武装下一次单字节接收
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uint8_t c = s_rx_byte;
    uint8_t next;

    /* 只收命令相关字节：S/X/T + 数字 + 换行（解析 T60\n 需要） */
    if ((c == 'S') || (c == 's') ||
        (c == 'X') || (c == 'x') ||
        (c == 'T') || (c == 't') ||
        ((c >= '0') && (c <= '9')) ||
        (c == '\n') || (c == '\r'))
    {
      next = (uint8_t)((s_cmd_head + 1U) % CDC_CMD_QUEUE_SIZE);
      if (next != s_cmd_tail)
      {
        s_cmd_q[s_cmd_head] = c;
        s_cmd_head = next;
      }
    }

    HAL_UART_Receive_IT(&huart2, &s_rx_byte, 1U);
  }
}

void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}

/**
  * @brief  从命令队列取一个字节
  * @retval 1 = 取到，0 = 队列为空
  */
static uint8_t uart_get_cmd_byte(uint8_t *c)
{
  if ((c == 0) || (s_cmd_tail == s_cmd_head))
  {
    return 0U;
  }
  *c = s_cmd_q[s_cmd_tail];
  s_cmd_tail = (uint8_t)((s_cmd_tail + 1U) % CDC_CMD_QUEUE_SIZE);
  return 1U;
}

/**
  * @brief  把命令字符翻译成 COMM_CMD_xxx
  */
static uint8_t comm_map_cmd(uint8_t c)
{
  if ((c == 'S') || (c == 's') || (c == '1'))
  {
    return COMM_CMD_START;
  }
  if ((c == 'X') || (c == 'x') || (c == '0'))
  {
    return COMM_CMD_STOP;
  }
  return COMM_CMD_NONE;
}

/**
  * @brief  处理一个命令字节（含 T<秒>\n 时长设置）
  */
static uint8_t comm_parse_byte(uint8_t c)
{
  if ((c == 'T') || (c == 't'))
  {
    s_dur_active = 1U;
    s_dur_value  = 0U;
    return COMM_CMD_NONE;
  }

  if (s_dur_active != 0U)
  {
    if ((c >= '0') && (c <= '9'))
    {
      s_dur_value = (s_dur_value * 10U) + (uint32_t)(c - '0');
      if (s_dur_value > 600U)
      {
        s_dur_value = 600U;
      }
      return COMM_CMD_NONE;
    }

    if ((c == '\n') || (c == '\r'))
    {
      if (s_dur_value >= 1U)
      {
        s_capture_seconds = s_dur_value;
      }
      s_dur_active = 0U;
      return COMM_CMD_DURATION;
    }

    s_dur_active = 0U;
  }

  return comm_map_cmd(c);
}

uint32_t Comm_GetCaptureSeconds(void)
{
  return s_capture_seconds;
}

/**
  * @brief  USART2 阻塞发送
  * @note   115200 下 30 字节约 2.6 ms，120 Hz 采样周期 8.3 ms 内可容纳；
  *         超时 20 ms 兜底，避免总线异常时拖死采样循环。
  */
void Comm_Send(const uint8_t *buf, uint16_t len)
{
  if ((buf == 0) || (len == 0U))
  {
    return;
  }
  (void)HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 20U);
}

/**
  * @brief  从串口命令队列取一个采集命令
  * @param  timeout_ms  最长等待时间；0 表示只查一次
  */
uint8_t Comm_GetCmd(uint32_t timeout_ms)
{
  uint8_t c;
  uint8_t cmd;
  uint32_t t0 = HAL_GetTick();

  for (;;)
  {
    if (uart_get_cmd_byte(&c) != 0U)
    {
      cmd = comm_parse_byte(c);
      if (cmd != COMM_CMD_NONE)
      {
        return cmd;
      }
    }

    if (timeout_ms == 0U)
    {
      return COMM_CMD_NONE;
    }

    if ((HAL_GetTick() - t0) >= timeout_ms)
    {
      return COMM_CMD_NONE;
    }

    HAL_Delay(1U);
  }
}

/*==============================================================================
 *                   printf 重定向到 USART2
 *============================================================================*/
#pragma import(__use_no_semihosting)

struct __FILE
{
  int handle;
};

FILE __stdout;

void _sys_exit(int x)
{
  x = x;
}

void _ttywrch(int ch)
{
  ch = ch;
}

/**
  * @brief  printf 的底层字符输出：按行缓存，遇 '\n' 整行发，避免每字符一包
  */
int fputc(int ch, FILE *f)
{
  static uint8_t line[160];
  static uint16_t n = 0U;

  (void)f;

  if (n < (uint16_t)sizeof(line))
  {
    line[n++] = (uint8_t)ch;
  }

  if ((ch == '\n') || (n >= (uint16_t)sizeof(line)))
  {
    Comm_Send(line, n);
    n = 0U;
  }

  return ch;
}

/* USER CODE END 1 */
