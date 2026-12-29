#pragma once
#include <stdint.h>

/* ST7735 128x160 SPI 屏接线（ESP32-S3 空闲 GPIO） */
#define PIN_LCD_SCL   12   /* SPI CLK */
#define PIN_LCD_SDA   11   /* SPI MOSI */
#define PIN_LCD_CS    10
#define PIN_LCD_DC     9
#define PIN_LCD_RES    8
#define PIN_LCD_BLK    7   /* 背光，高电平点亮 */

/* 横屏 160x128（MV 交换行列） */
#define LCD_W 160
#define LCD_H 128
#define LCD_COLSTART 0
#define LCD_ROWSTART 0
#define LCD_MADCTL_LANDSCAPE_A 0xA0u   /* MY|MV：横屏正向 */
#define LCD_MADCTL_LANDSCAPE_B 0x60u   /* MX|MV：横屏旋转 180°（若上下颠倒用 rot 切换） */

void display_init(void);
void display_show_idle(void);
void display_show_beat(float depth_mm, int pass, float rate_cpm, int beat_count);
/* 全采集完成 + 板载解算完成后显示最终结果（替代最后一拍实时值） */
void display_show_result(int beats, float freq_cpm, float depth_mm,
                         float pass_pct, float recoil_pct, float wt_kg);
void display_set_battery(float volts, int pct);   /* volts<0 / pct<0 显示 -- */
void display_set_mae(float mae_mm, int valid);    /* 逐拍 MAE（需平台参考）；valid=0 显示 -- */
void display_toggle_rotation(void);               /* 横屏 180° 翻转并存入 NVS */
uint8_t display_get_madctl(void);
