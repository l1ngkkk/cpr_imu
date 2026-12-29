/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   USART2 实体串口（采集协议单通道：printf / 命令 / 数据都走这里）
  * @note    PA2 = TX, PA3 = RX, 115200 8N1；经 USB-TTL 接电脑 COM 口。
  *          取代原 USB CDC 虚拟串口版本。
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart2;

/* USER CODE BEGIN Private defines */

/* 采集命令（USART2 单通道） */
#define COMM_CMD_NONE      0U
#define COMM_CMD_START     1U
#define COMM_CMD_STOP      2U
#define COMM_CMD_DURATION  3U

/* 命令环形队列大小（2 的幂方便取模） */
#define CDC_CMD_QUEUE_SIZE 64U

/* USER CODE END Private defines */

void MX_USART2_UART_Init(void);

/* USER CODE BEGIN Prototypes */

/* 采集程序的实体串口单通道接口 */
void Comm_Send(const uint8_t *buf, uint16_t len);
uint8_t Comm_GetCmd(uint32_t timeout_ms);
uint32_t Comm_GetCaptureSeconds(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */
