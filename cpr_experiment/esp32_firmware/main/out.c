#include <stdio.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ble_nus.h"

int out_printf(const char *fmt, ...)
{
    static int out_cnt;
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        fputs(buf, stdout);
        ble_nus_send(buf, n);
        /* 串口输出大段数据（#RAWB/#CURVEB）时持续阻塞在 UART TX；每 32 行让出 1 tick，
         * 避免饿死 IDLE0 触发 task watchdog（会打断输出、污染数据行）。 */
        if ((++out_cnt & 31) == 0) vTaskDelay(1);
    }
    return n;
}
