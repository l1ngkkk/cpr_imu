#pragma once
void ble_nus_init(void);
void ble_nus_send(const char *data, int len);
int  ble_nus_tx_free(void);
int  ble_nus_connected(void);
typedef void (*ble_rx_cb_t)(const char *line);
void ble_nus_set_rx_cb(ble_rx_cb_t cb);
