#pragma once
/* 把 printf 重定向到 串口+BLE 双发 */
int out_printf(const char *fmt, ...);
#define printf out_printf
