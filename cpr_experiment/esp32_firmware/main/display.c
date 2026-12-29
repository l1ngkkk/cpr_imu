/* ST7735 横屏 160x128 SPI 驱动 + 按压 UI + 右上角电池显示 */
#include <stdio.h>
#include <string.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "display.h"
#include "out.h"

#define LCD_SPI_HOST   SPI2_HOST
#define LCD_SPI_CLK    (10 * 1000 * 1000)

static spi_device_handle_t s_spi;
EXT_RAM_BSS_ATTR static uint16_t s_fb[LCD_W * LCD_H];
static SemaphoreHandle_t s_mux;
static uint8_t s_madctl = LCD_MADCTL_LANDSCAPE_A;

#define C_BLACK   0x0000
#define C_WHITE   0xFFFF
#define C_GREEN   0x07E0
#define C_RED     0xF800
#define C_GRAY    0x8410
#define C_DKGRAY  0x4208
#define C_CYAN    0x07FF
#define C_YELLOW  0xFFE0

#define TOP_H     24

/* 屏幕状态（电池定时刷新时用于局部重绘） */
static int   s_mode;            /* 0=未显示 1=idle 2=beat 3=result */
static float s_depth, s_rate;
static int   s_pass, s_beat_count;
static int   s_res_beats;
static float s_res_freq, s_res_depth, s_res_pass, s_res_recoil, s_res_wt;
static float s_mae;
static int   s_has_mae;         /* 1=本次已收到平台对比的逐拍 MAE */
static float s_bat_v = -1.0f;
static int   s_bat_pct = -1;

static void lcd_cmd(uint8_t c)
{
    gpio_set_level(PIN_LCD_DC, 0);
    spi_transaction_t t = { .length = 8, .tx_buffer = &c };
    spi_device_polling_transmit(s_spi, &t);
}

static void lcd_data(const uint8_t *d, int n)
{
    gpio_set_level(PIN_LCD_DC, 1);
    spi_transaction_t t = { .length = (size_t)n * 8, .tx_buffer = d };
    spi_device_polling_transmit(s_spi, &t);
}

static void lcd_data8(uint8_t d) { lcd_data(&d, 1); }

static void lcd_window(int x0, int y0, int x1, int y1)
{
    x0 += LCD_COLSTART; x1 += LCD_COLSTART;
    y0 += LCD_ROWSTART; y1 += LCD_ROWSTART;
    lcd_cmd(0x2A);
    uint8_t ca[4] = { x0 >> 8, x0 & 0xFF, x1 >> 8, x1 & 0xFF };
    lcd_data(ca, 4);
    lcd_cmd(0x2B);
    uint8_t ra[4] = { y0 >> 8, y0 & 0xFF, y1 >> 8, y1 & 0xFF };
    lcd_data(ra, 4);
    lcd_cmd(0x2C);
}

static void lcd_flush(void)
{
    gpio_set_level(PIN_LCD_CS, 0);
    lcd_window(0, 0, LCD_W - 1, LCD_H - 1);
    gpio_set_level(PIN_LCD_DC, 1);
    const int chunk = 4096;
    const uint8_t *p = (const uint8_t *)s_fb;
    int total = LCD_W * LCD_H * 2;
    for (int off = 0; off < total; off += chunk) {
        int n = total - off;
        if (n > chunk) n = chunk;
        spi_transaction_t t = { .length = (size_t)n * 8, .tx_buffer = p + off };
        spi_device_polling_transmit(s_spi, &t);
    }
    gpio_set_level(PIN_LCD_CS, 1);
}

/* 局部刷新（电池区域），按行发送，避免整屏闪烁 */
static void lcd_flush_rect(int x0, int y0, int x1, int y1)
{
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 >= LCD_W) x1 = LCD_W - 1;
    if (y1 >= LCD_H) y1 = LCD_H - 1;
    gpio_set_level(PIN_LCD_CS, 0);
    lcd_window(x0, y0, x1, y1);
    gpio_set_level(PIN_LCD_DC, 1);
    for (int y = y0; y <= y1; y++) {
        const uint8_t *p = (const uint8_t *)&s_fb[y * LCD_W + x0];
        spi_transaction_t t = { .length = (size_t)(x1 - x0 + 1) * 2 * 8, .tx_buffer = p };
        spi_device_polling_transmit(s_spi, &t);
    }
    gpio_set_level(PIN_LCD_CS, 1);
}

static void lcd_apply_madctl(uint8_t m)
{
    gpio_set_level(PIN_LCD_CS, 0);
    lcd_cmd(0x36);
    lcd_data8(m);
    gpio_set_level(PIN_LCD_CS, 1);
    s_madctl = m;
}

void display_init(void)
{
    s_mux = xSemaphoreCreateMutex();

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_LCD_CS) | (1ULL << PIN_LCD_DC) |
                        (1ULL << PIN_LCD_RES) | (1ULL << PIN_LCD_BLK),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);
    gpio_set_level(PIN_LCD_CS, 1);
    gpio_set_level(PIN_LCD_BLK, 0);

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_LCD_SDA,
        .miso_io_num = -1,
        .sclk_io_num = PIN_LCD_SCL,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_W * LCD_H * 2 + 8,
    };
    esp_err_t err = spi_bus_initialize(LCD_SPI_HOST, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) printf("# LCD bus init err=%d\n", err);
    spi_device_interface_config_t dev = {
        .clock_speed_hz = LCD_SPI_CLK,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    err = spi_bus_add_device(LCD_SPI_HOST, &dev, &s_spi);
    if (err != ESP_OK) printf("# LCD add dev err=%d\n", err);

    /* 读取 NVS 中保存的横屏方向（rot 命令可翻转 180°） */
    uint8_t m = LCD_MADCTL_LANDSCAPE_A;
    nvs_handle_t h;
    if (nvs_open("cpr_lcd", NVS_READONLY, &h) == ESP_OK) {
        uint8_t v = 0;
        if (nvs_get_u8(h, "madctl", &v) == ESP_OK &&
            (v == LCD_MADCTL_LANDSCAPE_A || v == LCD_MADCTL_LANDSCAPE_B))
            m = v;
        nvs_close(h);
    }
    s_madctl = m;

    gpio_set_level(PIN_LCD_RES, 0);
    esp_rom_delay_us(20000);
    gpio_set_level(PIN_LCD_RES, 1);
    esp_rom_delay_us(120000);

    gpio_set_level(PIN_LCD_CS, 0);
    lcd_cmd(0x01); esp_rom_delay_us(150000);   /* SWRESET */
    lcd_cmd(0x11); esp_rom_delay_us(500000);   /* SLPOUT */
    lcd_cmd(0x3A); lcd_data8(0x05);            /* COLMOD 16bit */
    lcd_cmd(0x36); lcd_data8(s_madctl);        /* MADCTL: 横屏 */
    lcd_cmd(0xB1); { uint8_t p[3]={0x01,0x2C,0x2D}; lcd_data(p,3); }
    lcd_cmd(0xB2); { uint8_t p[3]={0x01,0x2C,0x2D}; lcd_data(p,3); }
    lcd_cmd(0xB3); { uint8_t p[6]={0x01,0x2C,0x2D,0x01,0x2C,0x2D}; lcd_data(p,6); }
    lcd_cmd(0xB4); lcd_data8(0x07);
    lcd_cmd(0xC0); { uint8_t p[3]={0xA2,0x02,0x84}; lcd_data(p,3); }
    lcd_cmd(0xC1); lcd_data8(0xC5);
    lcd_cmd(0xC2); { uint8_t p[2]={0x0A,0x00}; lcd_data(p,2); }
    lcd_cmd(0xC3); { uint8_t p[2]={0x8A,0x2A}; lcd_data(p,2); }
    lcd_cmd(0xC4); { uint8_t p[2]={0x8A,0xEE}; lcd_data(p,2); }
    lcd_cmd(0xC5); lcd_data8(0x0E);
    lcd_cmd(0xE0); { uint8_t g[16]={0x02,0x1C,0x07,0x12,0x37,0x32,0x29,0x2D,
                                    0x29,0x25,0x2B,0x39,0x00,0x01,0x03,0x10}; lcd_data(g,16); }
    lcd_cmd(0xE1); { uint8_t g[16]={0x03,0x1D,0x07,0x06,0x2E,0x2C,0x29,0x2D,
                                    0x2E,0x2E,0x37,0x3F,0x00,0x00,0x02,0x10}; lcd_data(g,16); }
    lcd_cmd(0x21);                 /* INVON */
    lcd_cmd(0x13);                 /* NORON */
    lcd_cmd(0x29);                 /* DISPON */
    esp_rom_delay_us(20000);
    gpio_set_level(PIN_LCD_CS, 1);

    for (int i = 0; i < LCD_W * LCD_H; i++) s_fb[i] = C_RED;  /* 开机红屏自检 */
    lcd_flush();
    gpio_set_level(PIN_LCD_BLK, 1);
    printf("# LCD %dx%d landscape madctl=0x%02X\n", LCD_W, LCD_H, s_madctl);
}

/* ---------------- 5x7 字模 ---------------- */
static const uint8_t *font5x7(char c)
{
    static const uint8_t sp[5] = {0,0,0,0,0};
    static const uint8_t dig[10][5] = {
        {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},
        {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
        {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
        {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
        {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},
    };
    static const uint8_t up[26][5] = {
        {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
        {0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
        {0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
        {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},
        {0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},
        {0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
        {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},
        {0x3E,0x41,0x41,0x41,0x3E},{0x7F,0x09,0x09,0x09,0x06},
        {0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
        {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},
        {0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},
        {0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
        {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},
    };
    static const uint8_t dot[5] = {0x00,0x60,0x60,0x00,0x00};
    static const uint8_t dash[5] = {0x08,0x08,0x08,0x08,0x08};
    static const uint8_t pct[5] = {0x23,0x13,0x08,0x64,0x62};
    if (c >= '0' && c <= '9') return dig[c - '0'];
    if (c >= 'A' && c <= 'Z') return up[c - 'A'];
    if (c >= 'a' && c <= 'z') return up[c - 'a'];
    if (c == '.') return dot;
    if (c == '-') return dash;
    if (c == '%') return pct;
    return sp;
}

static void px(int x, int y, uint16_t c)
{
    if (x >= 0 && x < LCD_W && y >= 0 && y < LCD_H) s_fb[y * LCD_W + x] = c;
}

static void fill_rect(int x, int y, int w, int h, uint16_t c)
{
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++) px(i, j, c);
}

static void draw_char(int x, int y, char c, int scale, uint16_t col)
{
    const uint8_t *g = font5x7(c);
    for (int cx = 0; cx < 5; cx++)
        for (int ry = 0; ry < 7; ry++)
            if (g[cx] & (1 << ry))
                fill_rect(x + cx * scale, y + ry * scale, scale, scale, col);
}

static void draw_str(int x, int y, const char *s, int scale, uint16_t col)
{
    while (*s) {
        draw_char(x, y, *s++, scale, col);
        x += 6 * scale;
    }
}

/* ---------------- 右上角电量控件 ---------------- */
static void draw_battery_widget(void)
{
    /* 区域 x=100..159, y=0..22：小电池图标 + 旁边百分比 + 下面电压 */
    fill_rect(100, 0, 60, TOP_H - 1, C_BLACK);
    int pct = s_bat_pct;
    float v = s_bat_v;
    uint16_t col = C_GRAY;
    if (pct >= 0) col = (pct >= 50) ? C_GREEN : (pct >= 20 ? C_YELLOW : C_RED);

    const int bx = 104, by = 4;
    fill_rect(bx, by, 20, 1, col);            /* 电池外框 20x10 */
    fill_rect(bx, by + 9, 20, 1, col);
    fill_rect(bx, by, 1, 10, col);
    fill_rect(bx + 19, by, 1, 10, col);
    fill_rect(bx + 20, by + 2, 3, 6, col);    /* 正极凸起 */
    if (pct > 0) {
        int w = (16 * (pct > 100 ? 100 : pct) + 50) / 100;
        if (w < 1) w = 1;
        fill_rect(bx + 2, by + 2, w, 6, col);
    }

    char buf[16];
    if (pct < 0) snprintf(buf, sizeof(buf), "--%%");
    else snprintf(buf, sizeof(buf), "%d%%", pct);
    draw_str(129, 5, buf, 1, col);

    if (v < 0) snprintf(buf, sizeof(buf), "--.--V");
    else snprintf(buf, sizeof(buf), "%.2fV", v);
    int wv = (int)strlen(buf) * 6 - 1;
    draw_str(LCD_W - 1 - wv, 15, buf, 1, C_WHITE);
}

static void draw_topbar(const char *title)
{
    draw_str(4, 8, title, 1, C_CYAN);
    draw_battery_widget();
    fill_rect(0, TOP_H - 1, LCD_W, 1, C_DKGRAY);
}

/* ---------------- 屏幕渲染 ---------------- */
static void render_idle(void)
{
    memset(s_fb, 0, sizeof(s_fb));
    draw_topbar("CPR MONITOR");
    draw_str(10, 46, "WAITING", 2, C_GRAY);
    draw_str(10, 74, "PRESS START", 1, C_GRAY);
    draw_str(10, 100, "TARGET 50.5-59.5 MM", 1, C_GRAY);
}

static void render_beat(void)
{
    char line[32];
    memset(s_fb, 0, sizeof(s_fb));
    draw_topbar("CPR BEAT");
    draw_str(4, 29, "DEPTH MM", 1, C_GRAY);
    snprintf(line, sizeof(line), "%.1f", s_depth);
    int sc = (strlen(line) <= 4) ? 4 : 3;
    draw_str(4, 38, line, sc, C_WHITE);
    if (s_pass) draw_str(108, 45, "PASS", 2, C_GREEN);
    else        draw_str(108, 45, "FAIL", 2, C_RED);
    draw_str(4, 74, "BAND 50.5-59.5", 1, C_GRAY);

    draw_str(4, 90, "RATE", 1, C_GRAY);
    snprintf(line, sizeof(line), "%.0f", s_rate);
    draw_str(4, 100, line, 2, C_WHITE);
    draw_str(4 + (int)strlen(line) * 12 + 4, 106, "CPM", 1, C_WHITE);

    draw_str(86, 90, "BEAT", 1, C_GRAY);
    snprintf(line, sizeof(line), "%d", s_beat_count);
    draw_str(86, 100, line, 2, C_CYAN);
}

static void draw_mae_line(void)
{
    char line[40];
    fill_rect(0, 106, LCD_W, 22, C_BLACK);
    if (s_has_mae) snprintf(line, sizeof(line), "WT %.0fKG  MAE %.1fMM", s_res_wt, s_mae);
    else           snprintf(line, sizeof(line), "WT %.0fKG  MAE --", s_res_wt);
    draw_str(4, 112, line, 1, C_GRAY);
}

static void render_result(void)
{
    char line[40];
    memset(s_fb, 0, sizeof(s_fb));
    draw_topbar("CPR RESULT");

    /* 左：平均深度（大号）；右：频率 + 拍数 */
    draw_str(4, 28, "AVG DEPTH", 1, C_GRAY);
    snprintf(line, sizeof(line), "%.1f", s_res_depth);
    int sc = (strlen(line) <= 4) ? 4 : 3;
    draw_str(4, 39, line, sc, C_WHITE);

    draw_str(100, 28, "RATE CPM", 1, C_GRAY);
    snprintf(line, sizeof(line), "%.1f", s_res_freq);
    draw_str(100, 40, line, 2, C_WHITE);
    snprintf(line, sizeof(line), "BEATS %d", s_res_beats);
    draw_str(100, 60, line, 1, C_CYAN);

    fill_rect(4, 70, LCD_W - 8, 1, C_DKGRAY);

    /* 深度合格率 / 回弹合格率 */
    draw_str(4, 76, "PASS", 1, C_GRAY);
    draw_str(86, 76, "RECOIL", 1, C_GRAY);
    uint16_t pc = (s_res_pass >= 80.0f) ? C_GREEN : C_RED;
    uint16_t rc = (s_res_recoil >= 80.0f) ? C_GREEN : C_RED;
    snprintf(line, sizeof(line), "%.1f%%", s_res_pass);
    draw_str(4, 88, line, 2, pc);
    snprintf(line, sizeof(line), "%.1f%%", s_res_recoil);
    draw_str(86, 88, line, 2, rc);

    draw_mae_line();
}

void display_show_idle(void)
{
    if (!s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_mode = 1;
    render_idle();
    lcd_flush();
    xSemaphoreGive(s_mux);
}

void display_show_result(int beats, float freq_cpm, float depth_mm,
                         float pass_pct, float recoil_pct, float wt_kg)
{
    if (!s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_mode = 3;
    s_res_beats = beats; s_res_freq = freq_cpm; s_res_depth = depth_mm;
    s_res_pass = pass_pct; s_res_recoil = recoil_pct; s_res_wt = wt_kg;
    s_has_mae = 0; s_mae = 0.0f;     /* 新一次解算先显示 MAE --，待上位机算完下发 */
    render_result();
    lcd_flush();
    xSemaphoreGive(s_mux);
}

void display_set_mae(float mae_mm, int valid)
{
    if (!s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_mae = mae_mm;
    s_has_mae = valid ? 1 : 0;
    if (s_mode == 3) {
        draw_mae_line();
        lcd_flush_rect(0, 106, LCD_W - 1, LCD_H - 1);
    }
    xSemaphoreGive(s_mux);
}

void display_show_beat(float depth_mm, int pass, float rate_cpm, int beat_count)
{
    if (!s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_mode = 2;
    s_depth = depth_mm; s_pass = pass; s_rate = rate_cpm; s_beat_count = beat_count;
    render_beat();
    lcd_flush();
    xSemaphoreGive(s_mux);
}

void display_set_battery(float volts, int pct)
{
    if (!s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_bat_v = volts;
    s_bat_pct = pct;
    if (s_mode) {
        draw_battery_widget();
        lcd_flush_rect(100, 0, LCD_W - 1, TOP_H - 1);
    }
    xSemaphoreGive(s_mux);
}

void display_toggle_rotation(void)
{
    if (!s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    uint8_t m = (s_madctl == LCD_MADCTL_LANDSCAPE_A) ? LCD_MADCTL_LANDSCAPE_B
                                                      : LCD_MADCTL_LANDSCAPE_A;
    lcd_apply_madctl(m);
    nvs_handle_t h;
    if (nvs_open("cpr_lcd", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "madctl", m);
        nvs_commit(h);
        nvs_close(h);
    }
    if (s_mode == 1) { render_idle(); lcd_flush(); }
    else if (s_mode == 2) { render_beat(); lcd_flush(); }
    else if (s_mode == 3) { render_result(); lcd_flush(); }
    xSemaphoreGive(s_mux);
}

uint8_t display_get_madctl(void)
{
    return s_madctl;
}
