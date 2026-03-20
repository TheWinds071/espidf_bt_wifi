#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t ws2812_status_init(void);
void ws2812_status_set_ble_connected(bool connected);
void ws2812_status_flash_rx(void);
void ws2812_status_flash_tx(void);

#ifdef __cplusplus
}
#endif
