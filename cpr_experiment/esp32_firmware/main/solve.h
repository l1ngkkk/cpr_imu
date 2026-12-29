#pragma once
#include <stdint.h>

#define SOLVE_MAX_SAMPLES 8192   /* ~68s @120Hz；大缓冲放 PSRAM */

/* 后期解算：输入整段原始帧，输出每拍 #SOLVED 行 + #SESSION 汇总（printf 到控制台/ BLE） */
void solve_run(const uint32_t *t_ms, const int16_t raw[][7], int n, float fs, float wt_kg);
