#include "esp_err.h"
#include "esp_log.h"
#include "serial_echo.h"
#include "ws2812_status.h"

// BLE 服务启动入口定义在 bt.c 中。
esp_err_t ble_echo_start(void);
esp_err_t ble_echo_send(const uint8_t *data, size_t len);

static const char *TAG = "app_main";

void app_main(void)
{
    // 先初始化状态灯，这样后续即使有错误也能通过硬件状态观察到。
    esp_err_t led_err = ws2812_status_init();
    if (led_err != ESP_OK) {
        ESP_LOGE(TAG, "WS2812 init failed: %s", esp_err_to_name(led_err));
    }

    // 在 BLE 开始收数据前先把外部串口准备好。
    esp_err_t serial_err = serial_echo_init(ble_echo_send);
    if (serial_err != ESP_OK) {
        ESP_LOGE(TAG, "Serial init failed: %s", esp_err_to_name(serial_err));
    }

    // 本地外设都准备完成后，再启动 BLE 回显服务。
    esp_err_t err = ble_echo_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "BLE echo start failed: %s", esp_err_to_name(err));
    }
}
