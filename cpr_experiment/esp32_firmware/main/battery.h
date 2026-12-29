#pragma once
#include <stdint.h>

/* 电池电压采样：ADC_VBAT -> GPIO6 (ADC1_CH5)，见原理图 esp上位机 */
#define BAT_ADC_GPIO   6
#define BAT_R_TOP_K    91.0f    /* VBAT -> ADC 上臂 */
#define BAT_R_BOT_K    30.0f    /* ADC -> GND 下臂 */
#define BAT_DIV_RATIO  ((BAT_R_TOP_K + BAT_R_BOT_K) / BAT_R_BOT_K)

void  battery_init(void);
float battery_read_pin_voltage(void);   /* ADC 引脚电压 V（多次平均，未滤波） */
float battery_read_voltage(void);       /* 换算后的 VBAT 电压 V（EMA 滤波） */
float battery_last_pin_voltage(void);   /* 最近一次 battery_read_voltage 用的引脚电压 */
int   battery_percent(float vbat);      /* 1S 锂电估算电量 0..100；vbat<0 返回 -1 */
