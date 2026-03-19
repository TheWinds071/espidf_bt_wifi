#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_log.h"
#include "led_strip_encoder.h"
#include "ws2812_status.h"

#define WS2812_GPIO_NUM 7
#define WS2812_RMT_RESOLUTION_HZ 10000000
#define WS2812_TASK_STACK_SIZE 3072
#define WS2812_TASK_PRIORITY 4
#define WS2812_FLASH_MS 80
#define WS2812_BREATH_STEP_MS 25

static const char *TAG = "ws2812";
static rmt_channel_handle_t s_led_chan;
static rmt_encoder_handle_t s_led_encoder;
static TaskHandle_t s_led_task;
static volatile bool s_ble_connected;
static volatile TickType_t s_flash_until_tick;

static esp_err_t ws2812_apply_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    uint8_t pixel_grb[3] = { green, red, blue };
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };

    esp_err_t err = rmt_transmit(s_led_chan, s_led_encoder, pixel_grb, sizeof(pixel_grb), &tx_config);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "rmt_transmit failed: %s", esp_err_to_name(err));
        return err;
    }

    err = rmt_tx_wait_all_done(s_led_chan, pdMS_TO_TICKS(100));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "rmt_tx_wait_all_done failed: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

static void ws2812_task(void *arg)
{
    int phase = 0;

    while (1) {
        TickType_t now = xTaskGetTickCount();
        if (now < s_flash_until_tick) {
            ws2812_apply_rgb(72, 72, 72);
            vTaskDelay(pdMS_TO_TICKS(WS2812_BREATH_STEP_MS));
            continue;
        }

        if (s_ble_connected) {
            ws2812_apply_rgb(0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(WS2812_BREATH_STEP_MS));
            continue;
        }

        int level = phase < 40 ? phase : (80 - phase);
        uint8_t brightness = (uint8_t)(2 + level * 2);
        ws2812_apply_rgb(brightness / 8, brightness / 4, brightness);
        phase = (phase + 1) % 80;
        vTaskDelay(pdMS_TO_TICKS(WS2812_BREATH_STEP_MS));
    }
}

esp_err_t ws2812_status_init(void)
{
    if (s_led_task != NULL) {
        return ESP_OK;
    }

    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = WS2812_GPIO_NUM,
        .mem_block_symbols = 64,
        .resolution_hz = WS2812_RMT_RESOLUTION_HZ,
        .trans_queue_depth = 4,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_chan_config, &s_led_chan), TAG, "create RMT channel failed");

    led_strip_encoder_config_t encoder_config = {
        .resolution = WS2812_RMT_RESOLUTION_HZ,
    };
    ESP_RETURN_ON_ERROR(rmt_new_led_strip_encoder(&encoder_config, &s_led_encoder), TAG, "create led encoder failed");
    ESP_RETURN_ON_ERROR(rmt_enable(s_led_chan), TAG, "enable RMT channel failed");

    s_ble_connected = false;
    s_flash_until_tick = 0;

    ws2812_apply_rgb(0, 0, 0);

    BaseType_t ok = xTaskCreate(ws2812_task, "ws2812_task", WS2812_TASK_STACK_SIZE, NULL, WS2812_TASK_PRIORITY, &s_led_task);
    if (ok != pdPASS) {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "WS2812 status LED ready on GPIO%d", WS2812_GPIO_NUM);
    return ESP_OK;
}

void ws2812_status_set_ble_connected(bool connected)
{
    s_ble_connected = connected;
}

void ws2812_status_flash_tx(void)
{
    s_flash_until_tick = xTaskGetTickCount() + pdMS_TO_TICKS(WS2812_FLASH_MS);
}
