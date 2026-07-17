#include "serial_echo.h"

#include <stdbool.h>
#include <soc/clk_tree_defs.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define SERIAL_ECHO_UART_NUM UART_NUM_1
#define SERIAL_ECHO_TX_PIN GPIO_NUM_1
#define SERIAL_ECHO_RX_PIN GPIO_NUM_0
#define SERIAL_ECHO_BAUD_RATE 115200
#define SERIAL_ECHO_RX_BUFFER_SIZE 512
#define SERIAL_ECHO_RX_CHUNK_SIZE 180
#define SERIAL_ECHO_EVENT_QUEUE_SIZE 10
#define SERIAL_ECHO_RX_TASK_STACK_SIZE 3072

static const char *TAG = "serial_echo";
// 标记 UART 驱动和引脚映射是否已经初始化完成。
static bool s_serial_ready;
static serial_echo_rx_callback_t s_rx_callback;
static QueueHandle_t s_uart_event_queue;

static void serial_echo_process_rx(size_t event_len)
{
    uint8_t data[SERIAL_ECHO_RX_CHUNK_SIZE + 1];
    size_t remaining = event_len;

    while (remaining > 0) {
        size_t chunk_len = remaining > SERIAL_ECHO_RX_CHUNK_SIZE
                               ? SERIAL_ECHO_RX_CHUNK_SIZE
                               : remaining;
        int len = uart_read_bytes(SERIAL_ECHO_UART_NUM, data, chunk_len,
                                  pdMS_TO_TICKS(100));
        if (len <= 0) {
            ESP_LOGW(TAG, "UART RX event read incomplete: remaining=%u",
                     (unsigned)remaining);
            return;
        }

        // UART 数据本身不带字符串终止符，补零后再按文本完整打印。
        data[len] = '\0';
        ESP_LOGI(TAG, "RX from GPIO%d len=%d str=\"%s\"",
                 SERIAL_ECHO_RX_PIN, len, (const char *)data);

        esp_err_t err = s_rx_callback(data, (size_t)len);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "BLE forwarding failed: %s", esp_err_to_name(err));
        }
        remaining -= (size_t)len;
    }
}

static void serial_echo_rx_task(void *arg)
{
    uart_event_t event;

    ESP_LOGI(TAG, "UART RX task started");

    while (true) {
        if (xQueueReceive(s_uart_event_queue, &event, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        switch (event.type) {
        case UART_DATA:
            if (event.size > 0 && s_rx_callback != NULL) {
                serial_echo_process_rx(event.size);
            }
            break;
        case UART_FIFO_OVF:
            ESP_LOGE(TAG, "UART RX FIFO overflow");
            uart_flush_input(SERIAL_ECHO_UART_NUM);
            xQueueReset(s_uart_event_queue);
            break;
        case UART_BUFFER_FULL:
            ESP_LOGE(TAG, "UART RX ring buffer full");
            uart_flush_input(SERIAL_ECHO_UART_NUM);
            xQueueReset(s_uart_event_queue);
            break;
        case UART_BREAK:
            ESP_LOGW(TAG, "UART RX break detected");
            break;
        case UART_PARITY_ERR:
            ESP_LOGE(TAG, "UART RX parity error");
            break;
        case UART_FRAME_ERR:
            ESP_LOGE(TAG, "UART RX frame error; check baud rate and 8N1 format");
            break;
        default:
            ESP_LOGW(TAG, "UART event type=%d", event.type);
            break;
        }
    }
}

esp_err_t serial_echo_init(serial_echo_rx_callback_t rx_callback)
{
    if (rx_callback == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    // 将 UART1 映射到指定引脚，用于 BLE 与外部串口的双向透传。
    const uart_config_t uart_config = {
        .baud_rate = SERIAL_ECHO_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(SERIAL_ECHO_UART_NUM,
                                        SERIAL_ECHO_RX_BUFFER_SIZE, 0,
                                        SERIAL_ECHO_EVENT_QUEUE_SIZE,
                                        &s_uart_event_queue, 0);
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
        uart_driver_delete(SERIAL_ECHO_UART_NUM);
        return err;
    }

    s_rx_callback = rx_callback;
    s_serial_ready = true;
    if (xTaskCreate(serial_echo_rx_task, "uart_rx", SERIAL_ECHO_RX_TASK_STACK_SIZE,
                    NULL, 5, NULL) != pdPASS) {
        s_serial_ready = false;
        s_rx_callback = NULL;
        uart_driver_delete(SERIAL_ECHO_UART_NUM);
        s_uart_event_queue = NULL;
        return ESP_ERR_NO_MEM;
    }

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

    // 直接发送 BLE 收到的原始字节。
    int written = uart_write_bytes(SERIAL_ECHO_UART_NUM, data, len);
    if (written < 0 || (size_t)written != len) {
        return ESP_FAIL;
    }

    return ESP_OK;
}
