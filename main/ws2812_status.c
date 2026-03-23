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
#define WS2812_EVENT_FLASH_MS 100
#define WS2812_EVENT_GAP_MS 50
#define WS2812_BREATH_STEP_MS 25
#define WS2812_BREATH_PHASE_MAX 80
#define WS2812_DISCONNECTED_RED_MIN 1
#define WS2812_DISCONNECTED_RED_MAX 12
#define WS2812_RX_BLUE_BRIGHTNESS 10
#define WS2812_TX_GREEN_BRIGHTNESS 10

static const char *TAG = "ws2812";
// 通过 RMT 生成 WS2812 波形所需的通道和编码器对象。
static rmt_channel_handle_t s_led_chan;
static rmt_encoder_handle_t s_led_encoder;
// 独占控制状态灯动画状态机的后台任务。
static TaskHandle_t s_led_task;
// 由 BLE 回调更新、由 LED 任务消费的共享状态。
static volatile bool s_ble_connected;
static volatile TickType_t s_rx_flash_until_tick;
static volatile TickType_t s_tx_flash_from_tick;
static volatile TickType_t s_tx_flash_until_tick;

static esp_err_t ws2812_apply_rgb(uint8_t red, uint8_t green, uint8_t blue)
{
    // WS2812 使用的是 GRB 字节顺序，而不是常见的 RGB。
    uint8_t pixel_grb[3] = { green, red, blue };
    rmt_transmit_config_t tx_config = {
        .loop_count = 0,
    };

    // 发送单个像素的数据帧，并等待发送完成后再进行下一次刷新。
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
        // 接收事件优先级最高，优先显示短暂蓝灯闪烁。
        if (now < s_rx_flash_until_tick) {
            ws2812_apply_rgb(0, 0, WS2812_RX_BLUE_BRIGHTNESS);
            vTaskDelay(pdMS_TO_TICKS(WS2812_EVENT_FLASH_MS));
            continue;
        }

        // 如有必要，发送闪烁会稍微延后，避免与接收闪烁重叠。
        if (now >= s_tx_flash_from_tick && now < s_tx_flash_until_tick) {
            ws2812_apply_rgb(0, WS2812_TX_GREEN_BRIGHTNESS, 0);
            vTaskDelay(pdMS_TO_TICKS(WS2812_EVENT_FLASH_MS));
            continue;
        }

        // 连接成功后在无收发事件时保持熄灭。
        if (s_ble_connected) {
            ws2812_apply_rgb(0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(WS2812_BREATH_STEP_MS));
            continue;
        }

        // 未连接时做红色呼吸灯，表示设备空闲但仍在广播。
        int level = phase < (WS2812_BREATH_PHASE_MAX / 2) ? phase : (WS2812_BREATH_PHASE_MAX - phase);
        uint8_t red = (uint8_t)(WS2812_DISCONNECTED_RED_MIN +
                                (level * (WS2812_DISCONNECTED_RED_MAX - WS2812_DISCONNECTED_RED_MIN)) /
                                    (WS2812_BREATH_PHASE_MAX / 2));
        ws2812_apply_rgb(red, 0, 0);
        phase = (phase + 1) % WS2812_BREATH_PHASE_MAX;
        vTaskDelay(pdMS_TO_TICKS(WS2812_BREATH_STEP_MS));
    }
}

esp_err_t ws2812_status_init(void)
{
    // 允许重复调用初始化，避免重复创建任务和 RMT 资源。
    if (s_led_task != NULL) {
        return ESP_OK;
    }

    // 配置一个仅发送的 RMT 通道来驱动 WS2812 数据引脚。
    rmt_tx_channel_config_t tx_chan_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .gpio_num = WS2812_GPIO_NUM,
        .mem_block_symbols = 64,
        .resolution_hz = WS2812_RMT_RESOLUTION_HZ,
        .trans_queue_depth = 4,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_chan_config, &s_led_chan), TAG, "create RMT channel failed");

    // 使用自定义编码器把 GRB 字节转换成 WS2812 所需的时序符号。
    led_strip_encoder_config_t encoder_config = {
        .resolution = WS2812_RMT_RESOLUTION_HZ,
    };
    ESP_RETURN_ON_ERROR(rmt_new_led_strip_encoder(&encoder_config, &s_led_encoder), TAG, "create led encoder failed");
    ESP_RETURN_ON_ERROR(rmt_enable(s_led_chan), TAG, "enable RMT channel failed");

    // 在任务启动前先清空所有动画状态。
    s_ble_connected = false;
    s_rx_flash_until_tick = 0;
    s_tx_flash_from_tick = 0;
    s_tx_flash_until_tick = 0;

    // 启动时先强制灭灯一次，保证初始显示状态确定。
    ws2812_apply_rgb(0, 0, 0);

    // 将状态灯逻辑放到独立任务里运行，避免 BLE 回调过重。
    BaseType_t ok = xTaskCreate(ws2812_task, "ws2812_task", WS2812_TASK_STACK_SIZE, NULL, WS2812_TASK_PRIORITY, &s_led_task);
    if (ok != pdPASS) {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "WS2812 status LED ready on GPIO%d", WS2812_GPIO_NUM);
    return ESP_OK;
}

void ws2812_status_set_ble_connected(bool connected)
{
    // LED 任务通过该标志决定显示连接空闲态还是未连接呼吸态。
    s_ble_connected = connected;
}

void ws2812_status_flash_rx(void)
{
    // 从当前时刻起延长一次蓝灯闪烁窗口。
    TickType_t now = xTaskGetTickCount();
    s_rx_flash_until_tick = now + pdMS_TO_TICKS(WS2812_EVENT_FLASH_MS);
}

void ws2812_status_flash_tx(void)
{
    // 如果当前还在显示 RX 闪烁，则让 TX 在一个短间隔后再开始。
    TickType_t now = xTaskGetTickCount();
    TickType_t start_tick = now < s_rx_flash_until_tick
                                ? s_rx_flash_until_tick + pdMS_TO_TICKS(WS2812_EVENT_GAP_MS)
                                : now;
    s_tx_flash_from_tick = start_tick;
    s_tx_flash_until_tick = start_tick + pdMS_TO_TICKS(WS2812_EVENT_FLASH_MS);
}
