#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// 初始化 WS2812 驱动并启动后台状态灯任务。
esp_err_t ws2812_status_init(void);
// 设置 BLE 连接状态，切换空闲灯效表现。
void ws2812_status_set_ble_connected(bool connected);
// 触发一次短暂蓝灯闪烁，表示收到 BLE 数据。
void ws2812_status_flash_rx(void);
// 触发一次短暂绿灯闪烁，表示发送或通知 BLE 数据。
void ws2812_status_flash_tx(void);

#ifdef __cplusplus
}
#endif
