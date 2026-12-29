/* NimBLE Nordic UART Service (NUS)：与串口同协议的双向透传 */
#include <stdio.h>
#include <string.h>
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ble_nus.h"
#include "out.h"

/* NUS UUIDs */
static const ble_uuid128_t svc_uuid =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e);
static const ble_uuid128_t rx_uuid =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e);
static const ble_uuid128_t tx_uuid =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e);

static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_tx_handle;
static bool s_notify_en;
static bool s_adv_ok;
static char s_devname[24] = "IMU-CPR";
static ble_rx_cb_t s_rx_cb;
static char s_rxline[256];
static int s_rxn;

void ble_nus_set_rx_cb(ble_rx_cb_t cb) { s_rx_cb = cb; }
int ble_nus_connected(void) { return s_conn != BLE_HS_CONN_HANDLE_NONE; }

static int rx_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        char buf[256];
        if (len > sizeof(buf)-1) len = sizeof(buf)-1;
        ble_hs_mbuf_to_flat(ctxt->om, buf, len, NULL);
        for (int i = 0; i < len; i++) {
            char c = buf[i];
            if (c == '\n' || c == '\r') {
                if (s_rxn > 0) { s_rxline[s_rxn] = 0; printf("# BLE rx: %s\n", s_rxline); if (s_rx_cb) s_rx_cb(s_rxline); s_rxn = 0; }
            } else if (s_rxn < (int)sizeof(s_rxline)-1) s_rxline[s_rxn++] = c;
        }
    }
    return 0;
}

static int tx_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    return 0;
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = &rx_uuid.u, .access_cb = rx_access, .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP },
            { .uuid = &tx_uuid.u, .access_cb = tx_access, .flags = BLE_GATT_CHR_F_NOTIFY, .val_handle = &s_tx_handle },
            { 0 },
        },
    },
    { 0 },
};

/* 发送队列：out_printf 只入队，tx 任务逐行 notify（失败重试不丢行） */
#define TXRING 8192
static char txring[TXRING];
static int tx_h, tx_t;
static portMUX_TYPE tx_mux = portMUX_INITIALIZER_UNLOCKED;

int ble_nus_tx_free(void)
{
    int h = tx_h, t = tx_t;
    int used = (h - t + TXRING) % TXRING;
    return TXRING - used;
}

void ble_nus_send(const char *data, int len)
{
    if (len <= 0) return;
    if (s_conn == BLE_HS_CONN_HANDLE_NONE || !s_notify_en) return;   /* 未连接不囤积 */
    if (len > TXRING - 16) len = TXRING - 16;
    /* 等队列有足够空间再整行入队，避免截断换行造成行粘连 */
    int waited = 0;
    while (ble_nus_tx_free() < len + 2) {
        if (waited > 3000) return;      /* ~30s 兜底放弃 */
        vTaskDelay(pdMS_TO_TICKS(10));
        waited++;
    }
    portENTER_CRITICAL(&tx_mux);
    for (int i = 0; i < len; i++) {
        txring[tx_h] = data[i];
        tx_h = (tx_h + 1) % TXRING;
    }
    portEXIT_CRITICAL(&tx_mux);
}

static int tx_peek_line(char *out, int max)
{
    int n = 0;
    portENTER_CRITICAL(&tx_mux);
    int i = tx_t;
    while (i != tx_h && n < max - 1) {
        char c = txring[i];
        out[n++] = c;
        i = (i + 1) % TXRING;
        if (c == '\n') break;
    }
    portEXIT_CRITICAL(&tx_mux);
    return n;
}

static void tx_consume(int n)
{
    portENTER_CRITICAL(&tx_mux);
    for (int k = 0; k < n; k++) tx_t = (tx_t + 1) % TXRING;
    portEXIT_CRITICAL(&tx_mux);
}

static void ble_tx_task(void *arg)
{
    char line[280];
    for (;;) {
        if (s_conn == BLE_HS_CONN_HANDLE_NONE || !s_notify_en) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        int n = tx_peek_line(line, sizeof(line));
        if (n <= 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        struct os_mbuf *om = ble_hs_mbuf_from_flat(line, n);
        if (!om) { vTaskDelay(pdMS_TO_TICKS(10)); continue; }
        int rc = ble_gattc_notify_custom(s_conn, s_tx_handle, om);
        if (rc == 0) {
            tx_consume(n);
            vTaskDelay(pdMS_TO_TICKS(4));   /* 节流 ~250 行/s，足够 raw 117 行/s */
        } else {
            vTaskDelay(pdMS_TO_TICKS(15));  /* 失败不消费，下轮重试 */
        }
    }
}

static int gap_event(struct ble_gap_event *event, void *arg);

static void advertise(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)s_devname;
    fields.name_len = strlen(s_devname);
    fields.name_is_complete = 1;
    ble_gap_adv_set_fields(&fields);
    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    int rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    s_adv_ok = (rc == 0);
    if (rc != 0 && rc != BLE_HS_EALREADY) printf("# BLE adv_start rc=%d\n", rc);
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn = event->connect.conn_handle;
            s_adv_ok = false;
            printf("# BLE connected\n");
        } else {
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        s_conn = BLE_HS_CONN_HANDLE_NONE; s_notify_en = false; s_adv_ok = false;
        printf("# BLE disconnected\n");
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_tx_handle)
            s_notify_en = event->subscribe.cur_notify;
        printf("# BLE notify=%d\n", (int)s_notify_en);
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        s_adv_ok = false;
        break;
    default: break;
    }
    return 0;
}

/* 广播守护：未连接且没在广播就每 300ms 尝试重新广播（断连后自动恢复） */
static void adv_task(void *arg)
{
    for (;;) {
        if (s_conn == BLE_HS_CONN_HANDLE_NONE && !s_adv_ok) advertise();
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

static void on_sync(void)
{
    /* 用蓝牙 MAC 低 3 字节生成唯一名字：IMU-CPR-XXXXXX，便于多设备时区分 */
    uint8_t a[6] = {0};
    int t = 0;
    if (ble_hs_id_copy_addr(BLE_ADDR_PUBLIC, a, &t) == 0) {
        snprintf(s_devname, sizeof(s_devname), "IMU-CPR-%02X%02X%02X", a[2], a[1], a[0]);
    }
    ble_svc_gap_device_name_set(s_devname);
    printf("# BLE name=%s\n", s_devname);
    advertise();
}

static void host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_nus_init(void)
{
    nimble_port_init();
    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_gatts_count_cfg(gatt_svcs);
    ble_gatts_add_svcs(gatt_svcs);
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.gatts_register_cb = NULL;
    nimble_port_freertos_init(host_task);
    xTaskCreate(adv_task, "ble_adv", 3072, NULL, 3, NULL);
    xTaskCreate(ble_tx_task, "ble_tx", 4096, NULL, 4, NULL);
}
