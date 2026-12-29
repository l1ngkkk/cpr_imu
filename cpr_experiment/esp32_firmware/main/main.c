/*
 * imu_cpr_esp32 —— ESP32-S3 接收 STM32 原始 IMU 流并实时解算每拍幅度
 *
 * 接线：STM32 USART2(PA2/PA3) <-> ESP32-S3 UART0 (GPIO43=TX, GPIO44=RX), 115200
 * 调试输出：USB-Serial-JTAG（原生 USB 口），每拍打印 #BEAT 行
 * 控制台命令（USB-Serial-JTAG 输入）：
 *   sim   无 IMU 时注入合成按压信号自检解算链
 *   stat  打印计数
 *   help  帮助
 *
 * 解算链（与主机 cprlib 同口径，流式因果版）：
 *   重力方向 EMA(tau=1s) 投影 - 1g -> 0.5Hz 漏积分两次 -> 速度过零切拍
 *   -> 0.1s 平滑位移的整拍 max-min = 行程 -> ×K_phy(rate) -> +3.23mm = 深度
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "display.h"
#include "battery.h"
#include "solve.h"
#include "ble_nus.h"
#include "out.h"
#include "nvs_flash.h"
#include "mbedtls/base64.h"
#include "freertos/queue.h"
#include "sample_raw.h"

#define IMU_UART      UART_NUM_1
#define IMU_TX_PIN    17
#define IMU_RX_PIN    18
#define IMU_BAUD      115200

#define ACC_LSB       0.122f     /* mg/LSB, ±4g */
#define G             9.80665f   /* mg -> mm/s^2 */
#define X0            3.23f      /* 人群静息下沉常数 mm */
#define LEAK_W0       (2.0f * (float)M_PI * 0.5f)
#define EMA_TAU       1.0f
#define SMOOTH_S      0.10f
#define MIN_GAP_S     0.15f
#define RING          256

typedef struct {
    float u[3];
    float v, d;
    float bias;                 /* av 慢变基线（姿态滞后偏置），漏积分前扣除 */
    float dt_ema;                 /* ms */
    float fs;
    float ring[RING];             /* 原始 d 历史，供滑动平均 */
    float sum;
    int   W;
    uint32_t idx;
    int   prev_sign;
    int   last_kind;              /* 1 top, 2 bot */
    uint32_t last_ev_idx;
    uint32_t i0, i1;
    int   have_top, have_bot;
    float seg_max, seg_min;
    float last_t;
    int   have_t;
    uint32_t n_samples, n_beats, n_drop, n_rej;
} solver_t;

static solver_t S;
static int raw_echo = 0;          /* 实时原始行仅调试用；训练集在 EOF 后打包发送 */
static float g_wt = 80.0f;        /* 体重输入 kg（模型第 27 维） */

EXT_RAM_BSS_ATTR static uint32_t s_buf_t[SOLVE_MAX_SAMPLES];
EXT_RAM_BSS_ATTR static int16_t  s_buf_raw[SOLVE_MAX_SAMPLES][7];
static int s_buf_n;

static void run_sim(void);

/* EOF 后把原始帧紧凑打包（每帧 16B: uint16 t_ms + 7×int16；base64 每行 10 帧 ≈223B，单次 BLE 通知） */
static void send_raw_b64(void)
{
    int total = s_buf_n;
    uint8_t pack[160];
    char b64[256];
    printf("#RAW_START n=%d\n", total);
    for (int idx = 0; idx < total; ) {
        int cnt = (total - idx >= 10) ? 10 : (total - idx);
        uint8_t *p = pack;
        for (int k = 0; k < cnt; k++) {
            int i = idx + k;
            uint16_t tt = (uint16_t)(s_buf_t[i] & 0xFFFF);
            memcpy(p, &tt, 2); p += 2;
            for (int c = 0; c < 7; c++) {
                int16_t v = s_buf_raw[i][c];
                memcpy(p, &v, 2); p += 2;
            }
        }
        size_t olen = 0;
        if (mbedtls_base64_encode((unsigned char *)b64, sizeof(b64), &olen,
                                  pack, (size_t)cnt * 16) != 0) break;
        b64[olen] = 0;
        while (ble_nus_connected() && ble_nus_tx_free() < (int)olen + 64)
            vTaskDelay(pdMS_TO_TICKS(10));
        printf("#RAWB %s\n", b64);
        idx += cnt;
    }
    printf("#RAW_END %d\n", total);
}

static void solver_reset(void)
{
    memset(&S, 0, sizeof(S));
    S.dt_ema = 8.33f;
    S.fs = 120.0f;
    S.W = 12;
    S.u[2] = 1.0f;
    S.prev_sign = 1;
    display_show_idle();       /* 新一次采集开始：清掉上次结果页，回到 WAITING */
}

static void emit_beat(uint32_t i2)
{
    float T = (float)(i2 - S.i0) / S.fs;
    float stroke = S.seg_max - S.seg_min;
    S.n_beats++;
    if (T < 0.25f || T > 1.5f || stroke < 5.0f) {
        S.n_rej++;
        return;
    }
    float rate = 60.0f / T;
    float f = rate / 60.0f;
    float K = 1.0f + 1.0f / (4.0f * f * f);
    float depth = K * stroke + X0;
    printf("#BEAT idx=%lu t=%.2f stroke=%.2f depth=%.2f rate=%.1f\n",
           (unsigned long)i2, (double)(i2 / S.fs),
           (double)stroke, (double)depth, (double)rate);
    printf("#D %.2f %.2f\n", (double)(i2 / S.fs), (double)depth);
    display_show_beat(depth, (depth >= 50.5f && depth <= 59.5f), rate, (int)S.n_beats);
}

/* 单帧原始数据入口（t_ms + 六轴 LSB + temp；-1 帧丢弃） */
static void ingest_frame(long t_ms, const long raw[7])
{
    S.n_samples++;
    for (int i = 0; i < 6; i++) {
        if (raw[i] == -1) { S.n_drop++; return; }
    }
    if (s_buf_n < SOLVE_MAX_SAMPLES) {
        s_buf_t[s_buf_n] = (uint32_t)t_ms;
        for (int i = 0; i < 7; i++) s_buf_raw[s_buf_n][i] = (int16_t)raw[i];
        s_buf_n++;
    }
    float dt_ms = S.have_t ? (float)(t_ms - S.last_t) : 8.33f;
    S.last_t = (float)t_ms;
    S.have_t = 1;
    if (dt_ms <= 0.0f || dt_ms > 100.0f) dt_ms = 8.33f;
    S.dt_ema = 0.95f * S.dt_ema + 0.05f * dt_ms;
    S.fs = 1000.0f / S.dt_ema;
    float dt = 1.0f / S.fs;
    S.W = (int)(SMOOTH_S * S.fs);
    if (S.W < 3) S.W = 3;
    if (S.W > RING) S.W = RING;

    float acc[3] = { raw[0] * ACC_LSB, raw[1] * ACC_LSB, raw[2] * ACC_LSB };
    float m = sqrtf(acc[0]*acc[0] + acc[1]*acc[1] + acc[2]*acc[2]);
    if (m > 1.0f) {
        float a = dt / (EMA_TAU + dt);
        for (int i = 0; i < 3; i++) S.u[i] += a * (acc[i] / m - S.u[i]);
        float nu = sqrtf(S.u[0]*S.u[0] + S.u[1]*S.u[1] + S.u[2]*S.u[2]);
        if (nu > 0) for (int i = 0; i < 3; i++) S.u[i] /= nu;
    }
    float av = acc[0]*S.u[0] + acc[1]*S.u[1] + acc[2]*S.u[2] - 1000.0f;

    /* 扣除 av 慢变基线：手持/大倾斜时重力 EMA 滞后产生负偏置，
     * 会把 v 整体压到零以下导致过零切拍失效；τ=0.5s 基线扣除可恢复过零。
     * 贴胸姿态稳定时基线≈0，此步近似 no-op。 */
    float ab = dt / (0.5f + dt);
    S.bias += ab * (av - S.bias);
    float av_ac = av - S.bias;

    if ((S.n_samples % 120) == 0) {
        printf("#DBG n=%lu fs=%.1f av=%.1f vac=%.1f v=%.1f d=%.1f top=%d bot=%d\n",
               (unsigned long)S.n_samples, (double)S.fs, (double)av,
               (double)av_ac, (double)S.v, (double)S.d, S.have_top, S.have_bot);
    }

    S.v += (av_ac * G - LEAK_W0 * S.v) * dt;
    S.d += (S.v - LEAK_W0 * S.d) * dt;

    /* 0.1s 滑动平均位移 */
    uint32_t idx = S.idx++;
    float old = (idx >= (uint32_t)S.W) ? S.ring[(idx - S.W) % RING] : 0.0f;
    S.ring[idx % RING] = S.d;
    S.sum += S.d - old;
    float sm = S.sum / (float)(idx + 1 < (uint32_t)S.W ? idx + 1 : S.W);

    if (S.have_top) {
        if (sm > S.seg_max) S.seg_max = sm;
        if (sm < S.seg_min) S.seg_min = sm;
    }

    /* 速度过零事件（0.15s 不应期） */
    int sign = (S.v >= 0) ? 1 : -1;
    int kind = 0;
    if (S.prev_sign < 0 && sign > 0) kind = 1;        /* top */
    else if (S.prev_sign > 0 && sign < 0) kind = 2;   /* bot */
    S.prev_sign = sign;
    if (kind && (idx - S.last_ev_idx) >= (uint32_t)(MIN_GAP_S * S.fs)) {
        S.last_ev_idx = idx;
        if (kind == 1) {
            if (S.have_top && S.have_bot) emit_beat(idx);
            S.i0 = idx; S.have_top = 1; S.have_bot = 0;
            S.seg_max = sm; S.seg_min = sm;
        } else if (S.have_top && !S.have_bot) {
            S.i1 = idx; S.have_bot = 1;
        }
        S.last_kind = kind;
    }
}

/* 一行文本入口：'#' 协议行 / 8 列 CSV / 调试命令(sim|stat|help) */
static void ingest_line(const char *line)
{
    if (strcmp(line, "rawon") == 0) { raw_echo = 1; printf("# raw echo ON\n"); return; }
    if (strcmp(line, "rawoff") == 0) { raw_echo = 0; printf("# raw echo OFF\n"); return; }
    if (strcmp(line, "sim") == 0) { run_sim(); return; }
    if (strcmp(line, "stat") == 0) {
        printf("# STAT samples=%lu beats=%lu drop=%lu rej=%lu fs=%.1f\n",
               (unsigned long)S.n_samples, (unsigned long)S.n_beats,
               (unsigned long)S.n_drop, (unsigned long)S.n_rej, (double)S.fs);
        return;
    }
    if (strcmp(line, "help") == 0) {
        printf("# commands: sim | stat | start [sec] | stop | help\n");
        return;
    }
    if (strncmp(line, "wt ", 3) == 0) { g_wt = atof(line + 3); printf("# wt set %.0f\n", g_wt); return; }
    if (line[0] == '#') {
        if (strncmp(line, "# BEGIN", 7) == 0) {
            solver_reset();
            s_buf_n = 0;
            printf("# solver reset (BEGIN)\n");
        } else if (strncmp(line, "# EOF", 5) == 0) {
            printf("# EOF summary samples=%lu beats=%lu drop=%lu rej=%lu\n",
                   (unsigned long)S.n_samples, (unsigned long)S.n_beats,
                   (unsigned long)S.n_drop, (unsigned long)S.n_rej);
            float fsg = (s_buf_n > 1 && s_buf_t[s_buf_n-1] > s_buf_t[0])
                        ? (float)(s_buf_n - 1) * 1000.0f / (float)(s_buf_t[s_buf_n-1] - s_buf_t[0])
                        : S.fs;
            solve_run(s_buf_t, s_buf_raw, s_buf_n, fsg, g_wt);
            send_raw_b64();
        }
        return;
    }
    long v[8];
    int n = 0;
    const char *p = line;
    while (n < 8) {
        char *end;
        long x = strtol(p, &end, 10);
        if (end == p) return;
        v[n++] = x;
        p = end;
        while (*p == ',' || *p == ' ') p++;
        if (*p == 0 && n < 8) return;
    }
    ingest_frame(v[0], v + 1);
}

static void uart_rx_task(void *arg)
{
    uint8_t buf[256];
    char line[512];
    int ln = 0;
    uart_driver_install(IMU_UART, 2048, 0, 0, NULL, 0);
    uart_config_t cfg = {
        .baud_rate = IMU_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(IMU_UART, &cfg);
    uart_set_pin(IMU_UART, IMU_TX_PIN, IMU_RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    printf("# IMU UART%d ready pins tx=%d rx=%d baud=%d\n",
           IMU_UART, IMU_TX_PIN, IMU_RX_PIN, IMU_BAUD);
    for (;;) {
        int n = uart_read_bytes(IMU_UART, buf, sizeof(buf), pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\n' || c == '\r') {
                if (ln > 0) {
                    line[ln] = 0;
                    if (raw_echo) printf("#RAW %s\n", line);
                    ingest_line(line);
                    ln = 0;
                }
            } else if (ln < (int)sizeof(line) - 1) {
                line[ln++] = c;
            }
        }
    }
}

/* 合成自检：~6s、110cpm、~50mm 行程的竖直按压信号 */
static void run_sim(void)
{
    solver_reset();
    s_buf_n = 0;
    printf("# SIM start (6s, ~110cpm, ~50mm)\n");
    const float f = 110.0f / 60.0f;
    for (int k = 0; k < 720; k++) {
        float t = k * 8.333f;
        float ph = 2.0f * (float)M_PI * f * t / 1000.0f;
        float az_mg = 1000.0f - 338.0f * sinf(ph);
        long raw[7] = {
            0, 0, (long)(az_mg / ACC_LSB), 0, 0, 0, 700
        };
        ingest_frame((long)t, raw);
    }
    printf("# SIM done samples=%lu beats=%lu rej=%lu\n",
           (unsigned long)S.n_samples, (unsigned long)S.n_beats,
           (unsigned long)S.n_rej);
    solve_run(s_buf_t, s_buf_raw, s_buf_n, S.fs, g_wt);   /* 自检后期解算 */
    send_raw_b64();
}

/* 命令处理：UART0 控制台与 BLE RX 共用 */
static void handle_cmd(const char *line)
{
    if (!line || !line[0]) return;
    if (strcmp(line, "sim") == 0) { run_sim(); return; }
    if (strcmp(line, "testraw") == 0) {
        int n = SAMPLE_N;
        if (n > SOLVE_MAX_SAMPLES) n = SOLVE_MAX_SAMPLES;
        for (int i = 0; i < n; i++) {
            s_buf_t[i] = SAMPLE_T[i];
            for (int c = 0; c < 7; c++) s_buf_raw[i][c] = SAMPLE_RAW[i][c];
        }
        s_buf_n = n;
        float fsg = (float)(n - 1) * 1000.0f / (float)(s_buf_t[n-1] - s_buf_t[0]);
        printf("# TESTRAW n=%d fs=%.3f\n", n, fsg);
        solve_run(s_buf_t, s_buf_raw, n, fsg, 80.0f);
        send_raw_b64();
        return;
    }
    if (strncmp(line, "wt", 2) == 0 && (line[2] == 0 || line[2] == ' ')) {
        if (line[2] == ' ') g_wt = atof(line + 3);
        printf("# wt=%.0f kg\n", g_wt);
        return;
    }
    if (strcmp(line, "rawon") == 0) { raw_echo = 1; printf("# raw echo ON\n"); return; }
    if (strcmp(line, "rawoff") == 0) { raw_echo = 0; printf("# raw echo OFF\n"); return; }
    if (strncmp(line, "start", 5) == 0) {
        int sec = 40;
        if (line[5] == ' ') sec = atoi(line + 6);
        if (sec < 1 || sec > 600) sec = 40;
        char cmd[24];
        int n = snprintf(cmd, sizeof(cmd), "T%d\n", sec);
        uart_write_bytes(IMU_UART, cmd, n);
        uart_write_bytes(IMU_UART, "S", 1);
        printf("# sent T%d + S to STM32\n", sec);
        return;
    }
    if (strcmp(line, "stop") == 0) {
        uart_write_bytes(IMU_UART, "X", 1);
        printf("# sent X to STM32\n");
        return;
    }
    if (strcmp(line, "stat") == 0) {
        printf("# STAT samples=%lu beats=%lu drop=%lu rej=%lu fs=%.1f\n",
               (unsigned long)S.n_samples, (unsigned long)S.n_beats,
               (unsigned long)S.n_drop, (unsigned long)S.n_rej, (double)S.fs);
        return;
    }
    if (strcmp(line, "pintest") == 0) {
        const int pins[6] = { PIN_LCD_SCL, PIN_LCD_SDA, PIN_LCD_CS,
                              PIN_LCD_DC, PIN_LCD_RES, PIN_LCD_BLK };
        const char *names[6] = { "SCL", "SDA", "CS", "DC", "RES", "BLK" };
        printf("# pintest: each pin high 1s / low 1s, probe screen side\n");
        for (int round = 0; round < 2; round++) {
            for (int i = 0; i < 6; i++) {
                printf("# PIN %s (GPIO%d) = HIGH\n", names[i], pins[i]);
                gpio_set_level(pins[i], 1);
                vTaskDelay(pdMS_TO_TICKS(1000));
                printf("# PIN %s (GPIO%d) = LOW\n", names[i], pins[i]);
                gpio_set_level(pins[i], 0);
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
        }
        printf("# pintest done\n");
        return;
    }
    if (strcmp(line, "bat") == 0) {
        float v = battery_read_voltage();
        float pin = battery_last_pin_voltage();
        printf("# BAT pin=%.3fV vbat=%.2fV pct=%d%% (gpio=%d Rtop=%.0fk Rbot=%.0fk)\n",
               (double)pin, (double)v, battery_percent(v),
               BAT_ADC_GPIO, (double)BAT_R_TOP_K, (double)BAT_R_BOT_K);
        return;
    }
    if (strcmp(line, "rot") == 0) {
        display_toggle_rotation();
        printf("# LCD madctl=0x%02X (rot 0xA0<->0x60)\n", display_get_madctl());
        return;
    }
    if (strncmp(line, "mae", 3) == 0 && (line[3] == 0 || line[3] == ' ')) {
        const char *arg = (line[3] == ' ') ? line + 4 : "";
        while (*arg == ' ') arg++;
        if (arg[0] == 0 || strncmp(arg, "off", 3) == 0 || arg[0] == '-') {
            display_set_mae(0.0f, 0);
            printf("# MAE --\n");
        } else {
            float v = atof(arg);
            display_set_mae(v, 1);
            printf("# MAE %.2f mm\n", (double)v);
        }
        return;
    }
    if (strcmp(line, "help") == 0) {
        printf("# commands: sim | wt N | rawon | rawoff | start [sec] | stop | stat | bat | rot | mae X | pintest | help\n");
        return;
    }
    printf("# unknown cmd: %s\n", line);
}

static void console_task(void *arg)
{
    char line[128];
    printf("# console ready (UART0): sim | wt N | start [sec] | stop | bat | rot | help\n");
    for (;;) {
        if (!fgets(line, sizeof(line), stdin)) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        line[strcspn(line, "\r\n")] = 0;
        handle_cmd(line);
    }
}

static QueueHandle_t s_cmdq;

/* BLE 命令回调：只入队，防止在 NimBLE 主机任务里跑解算/阻塞等待导致死锁 */
static void ble_cmd_cb(const char *line)
{
    if (!s_cmdq || !line) return;
    char b[128];
    strncpy(b, line, 127); b[127] = 0;
    xQueueSend(s_cmdq, b, 0);
}

static void cmd_task(void *arg)
{
    char b[128];
    for (;;) {
        if (xQueueReceive(s_cmdq, b, portMAX_DELAY) == pdTRUE) handle_cmd(b);
    }
}

static void bat_task(void *arg)
{
    for (;;) {
        float v = battery_read_voltage();
        display_set_battery(v, battery_percent(v));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    esp_log_level_set("NimBLE", ESP_LOG_WARN);
    esp_log_level_set("BLE_INIT", ESP_LOG_WARN);
    esp_log_level_set("phy_init", ESP_LOG_WARN);
    solver_reset();
    nvs_flash_init();                 /* display_init 要读 NVS 中的横屏方向 */
    display_init();
    vTaskDelay(pdMS_TO_TICKS(1000));   /* 红屏自检停留 1s 便于观察 */
    battery_init();
    {
        float bv = battery_read_voltage();
        display_set_battery(bv, battery_percent(bv));
    }
    display_show_idle();
    s_cmdq = xQueueCreate(8, 128);
    ble_nus_init();
    ble_nus_set_rx_cb(ble_cmd_cb);
    xTaskCreate(cmd_task, "cmd", 6144, NULL, 5, NULL);
    xTaskCreate(bat_task, "bat", 4096, NULL, 3, NULL);
    printf("\n# imu_cpr_esp32 boot: debug=UART0(43/44), IMU=UART1(tx17/rx18), LCD=ST7735 160x128 landscape + BAT, BLE=NUS\n");
    xTaskCreate(uart_rx_task, "uart_rx", 8192, NULL, 5, NULL);
    xTaskCreate(console_task, "console", 6144, NULL, 4, NULL);
}
