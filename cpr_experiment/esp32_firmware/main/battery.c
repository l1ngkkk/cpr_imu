/* 电池电压采样：ESP32-S3 ADC1_CH5 (GPIO6) + 12dB 衰减 + 出厂校准 */
#include <stdio.h>
#include <stdbool.h>
#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "battery.h"

#define BAT_ADC_CH ADC_CHANNEL_5   /* GPIO6 = ADC1_CH5 */

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static bool s_inited, s_cali_ok;
static float s_vbat_filt = -1.0f;
static float s_pin_last = -1.0f;

void battery_init(void)
{
    if (s_inited) return;
    s_inited = true;
    adc_oneshot_unit_init_cfg_t u = { .unit_id = ADC_UNIT_1 };
    esp_err_t err = adc_oneshot_new_unit(&u, &s_adc);
    if (err != ESP_OK) {
        printf("# BAT adc unit init err=%d\n", (int)err);
        s_adc = NULL;
        return;
    }
    adc_oneshot_chan_cfg_t c = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    err = adc_oneshot_config_channel(s_adc, BAT_ADC_CH, &c);
    if (err != ESP_OK) printf("# BAT adc chan err=%d\n", (int)err);

    adc_cali_curve_fitting_config_t cf = {
        .unit_id = ADC_UNIT_1,
        .chan = BAT_ADC_CH,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cf, &s_cali) == ESP_OK) {
        s_cali_ok = true;
    } else {
        s_cali_ok = false;
        s_cali = NULL;
        printf("# BAT adc cali unavailable, use raw scale\n");
    }
}

static float read_pin_mv(void)
{
    if (!s_adc) return -1.0f;
    int sum = 0, cnt = 0;
    for (int i = 0; i < 64; i++) {
        int raw = 0;
        if (adc_oneshot_read(s_adc, BAT_ADC_CH, &raw) != ESP_OK) continue;
        int mv = 0;
        if (s_cali_ok && adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK) {
            sum += mv;
        } else {
            sum += raw * 3100 / 4095;     /* 12dB 衰减近似满量程 3.1V */
        }
        cnt++;
    }
    return cnt ? (float)sum / (float)cnt : -1.0f;
}

float battery_read_pin_voltage(void)
{
    float mv = read_pin_mv();
    return mv < 0 ? -1.0f : mv / 1000.0f;
}

float battery_read_voltage(void)
{
    float pin = battery_read_pin_voltage();
    s_pin_last = pin;
    if (pin < 0) return -1.0f;
    if (pin < 0.05f) {               /* 基本为 0：无电池/未接 */
        s_vbat_filt = -1.0f;
        return -1.0f;
    }
    float v = pin * BAT_DIV_RATIO;
    if (s_vbat_filt < 0) s_vbat_filt = v;
    else s_vbat_filt += 0.25f * (v - s_vbat_filt);
    return s_vbat_filt;
}

float battery_last_pin_voltage(void)
{
    return s_pin_last;
}

int battery_percent(float vbat)
{
    if (vbat < 0) return -1;
    /* 1S 锂电典型放电曲线（静置/轻载估算） */
    static const float vs[] = { 4.20f, 4.10f, 4.00f, 3.90f, 3.80f, 3.70f,
                                3.60f, 3.50f, 3.40f, 3.30f, 3.10f };
    static const int   ps[] = { 100, 90, 80, 67, 55, 42, 30, 20, 11, 4, 0 };
    const int n = (int)(sizeof(vs) / sizeof(vs[0]));
    if (vbat >= vs[0]) return 100;
    for (int i = 1; i < n; i++) {
        if (vbat >= vs[i]) {
            float a = (vbat - vs[i]) / (vs[i - 1] - vs[i]);
            return ps[i] + (int)(a * (ps[i - 1] - ps[i]) + 0.5f);
        }
    }
    return 0;
}
