#include "esp_err.h"
#include "esp_log.h"
#include "ws2812_status.h"

esp_err_t ble_echo_start(void);

static const char *TAG = "app_main";

void app_main(void)
{
    esp_err_t led_err = ws2812_status_init();
    if (led_err != ESP_OK) {
        ESP_LOGE(TAG, "WS2812 init failed: %s", esp_err_to_name(led_err));
    }

    esp_err_t err = ble_echo_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BLE echo start failed: %s", esp_err_to_name(err));
    }
}
