/*
 * SPDX-FileCopyrightText: 2021-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdint.h>
#include "driver/rmt_encoder.h"

#ifdef __cplusplus
extern "C" {
#endif

// 自定义 WS2812 RMT 编码器的配置参数。
typedef struct {
    // RMT 符号时钟，用于把 WS2812 脉宽换算成 tick 数。
    uint32_t resolution;
} led_strip_encoder_config_t;

// 创建一个把 GRB 字节流编码为 WS2812 RMT 符号流的编码器。
esp_err_t rmt_new_led_strip_encoder(const led_strip_encoder_config_t *config, rmt_encoder_handle_t *ret_encoder);

#ifdef __cplusplus
}
#endif
