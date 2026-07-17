#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

typedef esp_err_t (*serial_echo_rx_callback_t)(const uint8_t *data, size_t len);

// 初始化 UART1（TX=GPIO1，RX=GPIO0），并启动串口接收任务。
esp_err_t serial_echo_init(serial_echo_rx_callback_t rx_callback);
// 将原始字节透明发送到 GPIO1，不添加前缀或换行。
esp_err_t serial_echo_write(const uint8_t *data, size_t len);
