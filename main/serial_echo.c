#include "serial_echo.h"

#include <stdbool.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"

#define SERIAL_ECHO_UART_NUM UART_NUM_1
#define SERIAL_ECHO_TX_PIN GPIO_NUM_1
#define SERIAL_ECHO_RX_PIN GPIO_NUM_0
#define SERIAL_ECHO_BAUD_RATE 115200

static const char *TAG = "serial_echo";
// 标记 UART 驱动和引脚映射是否已经初始化完成。
static bool s_serial_ready;

esp_err_t serial_echo_init(void)
{
    // 将 UART1 映射到指定引脚，后续可把 BLE 收到的数据转发到外部串口。
    const uart_config_t uart_config = {
        .baud_rate = SERIAL_ECHO_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(SERIAL_ECHO_UART_NUM, 256, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }

    // 驱动安装完成后再配置串口格式参数。
    err = uart_param_config(SERIAL_ECHO_UART_NUM, &uart_config);
    if (err != ESP_OK) {
        return err;
    }

    // 将 UART1 的 TX/RX 绑定到 GPIO1/GPIO0，流控引脚保持未使用。
    err = uart_set_pin(SERIAL_ECHO_UART_NUM,
                       SERIAL_ECHO_TX_PIN,
                       SERIAL_ECHO_RX_PIN,
                       UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return err;
    }

    s_serial_ready = true;
    ESP_LOGI(TAG, "UART1 ready: TX=GPIO%d RX=GPIO%d baud=%d",
             SERIAL_ECHO_TX_PIN, SERIAL_ECHO_RX_PIN, SERIAL_ECHO_BAUD_RATE);
    return ESP_OK;
}

esp_err_t serial_echo_write(const uint8_t *data, size_t len)
{
    // 初始化未完成时拒绝发送，调用方可据此输出明确告警。
    if (!s_serial_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    // 空数据直接忽略，避免向串口发送无意义内容。
    if (data == NULL || len == 0) {
        return ESP_OK;
    }

    // 直接发送已经拼好的 "[ECHO]:<payload>" 缓冲区。
    int written = uart_write_bytes(SERIAL_ECHO_UART_NUM, data, len);
    if (written < 0 || (size_t)written != len) {
        return ESP_FAIL;
    }

    // 补上换行，便于串口终端逐行查看输出。
    return uart_write_bytes(SERIAL_ECHO_UART_NUM, "\r\n", 2) == 2 ? ESP_OK : ESP_FAIL;
}
