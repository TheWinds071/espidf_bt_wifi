#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

// 初始化 UART1，并绑定到用户指定的引脚用于对外输出回显数据。
esp_err_t serial_echo_init(void);
// 向外部串口发送一行格式化后的回显数据。
esp_err_t serial_echo_write(const uint8_t *data, size_t len);
