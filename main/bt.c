#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_att.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "freertos/FreeRTOS.h"
#include "serial_echo.h"
#include "ws2812_status.h"

#define BLE_ECHO_DEVICE_NAME "ESP32C3-BLE-UART"
#define BLE_ECHO_MAX_MSG_LEN 180

static const char *TAG = "ble_echo";
// NimBLE 为广播自动选择的地址类型。
static uint8_t s_addr_type;
// 用于通知发送的 GATT 特征值句柄。
static uint16_t s_echo_chr_val_handle;
// 当前缓存的回显数据，供读操作和通知复用。
static uint8_t s_echo_value[BLE_ECHO_MAX_MSG_LEN];
static uint16_t s_echo_value_len;
// 记录当前由哪个连接持有该特征的通知权限。
static uint16_t s_notify_conn_handle;
static bool s_notify_enabled;
static portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;

// 自定义主服务 UUID，供手机或上位机发现回显服务。
static const ble_uuid128_t s_echo_service_uuid =
    BLE_UUID128_INIT(0x71, 0x32, 0x59, 0x10, 0x43, 0x8a, 0x4a, 0x93,
                     0xb1, 0x7d, 0x15, 0x62, 0x78, 0x35, 0xc3, 0x01);
// 用于承载回显数据的读/写/通知特征。
static const ble_uuid128_t s_echo_char_uuid =
    BLE_UUID128_INIT(0x71, 0x32, 0x59, 0x10, 0x43, 0x8a, 0x4a, 0x93,
                     0xb1, 0x7d, 0x15, 0x62, 0x78, 0x35, 0xc3, 0x02);

void ble_store_config_init(void);

// 启动或重启该自定义回显服务的可连接广播。
static void ble_echo_advertise(void);

static void ble_echo_cache_set(const uint8_t *data, uint16_t len)
{
    portENTER_CRITICAL(&s_state_lock);
    memcpy(s_echo_value, data, len);
    s_echo_value_len = len;
    portEXIT_CRITICAL(&s_state_lock);
}

esp_err_t ble_echo_send(const uint8_t *data, size_t len)
{
    uint16_t conn_handle;
    bool notify_enabled;

    if (data == NULL || len == 0 || len > BLE_ECHO_MAX_MSG_LEN) {
        return len == 0 ? ESP_OK : ESP_ERR_INVALID_ARG;
    }

    portENTER_CRITICAL(&s_state_lock);
    conn_handle = s_notify_conn_handle;
    notify_enabled = s_notify_enabled;
    portEXIT_CRITICAL(&s_state_lock);

    if (!notify_enabled || conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ESP_LOGW(TAG,
                 "UART -> BLE skipped: connected=%d notify=%d conn=%u attr=%u",
                 conn_handle != BLE_HS_CONN_HANDLE_NONE,
                 notify_enabled,
                 conn_handle,
                 s_echo_chr_val_handle);
        return ESP_ERR_INVALID_STATE;
    }

    ble_echo_cache_set(data, (uint16_t)len);

    // ATT 通知的有效载荷为 MTU-3，对串口数据分片以兼容默认 MTU=23。
    uint16_t mtu = ble_att_mtu(conn_handle);
    size_t max_chunk_len = mtu > 3 ? mtu - 3 : 20;
    size_t offset = 0;

    while (offset < len) {
        size_t chunk_len = len - offset;
        if (chunk_len > max_chunk_len) {
            chunk_len = max_chunk_len;
        }

        struct os_mbuf *om = ble_hs_mbuf_from_flat(data + offset, (uint16_t)chunk_len);
        if (om == NULL) {
            return ESP_ERR_NO_MEM;
        }

        int rc = ble_gatts_notify_custom(conn_handle, s_echo_chr_val_handle, om);
        if (rc != 0) {
            ESP_LOGW(TAG, "UART notify failed: rc=%d conn=%u", rc, conn_handle);
            return ESP_FAIL;
        }
        offset += chunk_len;
    }

    ESP_LOGI(TAG, "TX to BLE conn=%u len=%u mtu=%u",
             conn_handle, (unsigned)len, mtu);
    ws2812_status_flash_tx();
    return ESP_OK;
}

static int ble_echo_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    int rc;

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR: {
        // 中心设备读取特征时，返回当前缓存的回显内容。
        uint8_t value[BLE_ECHO_MAX_MSG_LEN];
        uint16_t value_len;

        portENTER_CRITICAL(&s_state_lock);
        value_len = s_echo_value_len;
        memcpy(value, s_echo_value, value_len);
        portEXIT_CRITICAL(&s_state_lock);

        rc = os_mbuf_append(ctxt->om, value, value_len);
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        // 先把 BLE 写入数据展开到连续缓冲区，再透明转发到 GPIO1。
        uint16_t incoming_len = OS_MBUF_PKTLEN(ctxt->om);
        uint8_t incoming[BLE_ECHO_MAX_MSG_LEN];
        uint16_t flat_len = 0;

        // 超过本地缓存上限的写入直接拒绝，避免越界。
        if (incoming_len > BLE_ECHO_MAX_MSG_LEN) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        rc = ble_hs_mbuf_to_flat(ctxt->om, incoming, sizeof(incoming), &flat_len);
        if (rc != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }

        ble_echo_cache_set(incoming, flat_len);

        ESP_LOGI(TAG, "RX from BLE conn=%u len=%u", conn_handle, flat_len);
        // 保留原始十六进制日志，方便排查不可打印的 BLE 数据。
        ESP_LOG_BUFFER_HEXDUMP(TAG, incoming, flat_len, ESP_LOG_INFO);
        // 不附加前缀或换行，保持二进制数据原样输出。
        esp_err_t serial_err = serial_echo_write(incoming, flat_len);
        if (serial_err != ESP_OK) {
            ESP_LOGW(TAG, "serial write failed: %s", esp_err_to_name(serial_err));
        }

        // BLE -> UART 时闪烁接收状态灯。
        ws2812_status_flash_rx();
        return 0;
    }

    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

// 仅包含一个回显特征的 GATT 服务表。
static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_echo_service_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_echo_char_uuid.u,
                .access_cb = ble_echo_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_echo_chr_val_handle,
            },
            {0},
        },
    },
    {0},
};

static int ble_echo_gap_event(struct ble_gap_event *event, void *arg)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        // 连接建立后同步更新 LED 状态和通知归属连接。
        ESP_LOGI(TAG, "connect status=%d conn_handle=%u",
                 event->connect.status, event->connect.conn_handle);
        ws2812_status_set_ble_connected(event->connect.status == 0);
        portENTER_CRITICAL(&s_state_lock);
        if (event->connect.status == 0) {
            s_notify_conn_handle = event->connect.conn_handle;
        } else {
            s_notify_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            s_notify_enabled = false;
        }
        portEXIT_CRITICAL(&s_state_lock);
        if (event->connect.status != 0) {
            ble_echo_advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        // 断开连接后立刻回到广播状态。
        ESP_LOGI(TAG, "disconnect reason=%d", event->disconnect.reason);
        ws2812_status_set_ble_connected(false);
        portENTER_CRITICAL(&s_state_lock);
        s_notify_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_notify_enabled = false;
        portEXIT_CRITICAL(&s_state_lock);
        ble_echo_advertise();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        // 记录当前连接是否为该回显特征开启了通知。
        ESP_LOGI(TAG, "subscribe conn=%u attr=%u expected_attr=%u notify=%d",
                 event->subscribe.conn_handle,
                 event->subscribe.attr_handle,
                 s_echo_chr_val_handle,
                 event->subscribe.cur_notify);
        if (event->subscribe.attr_handle == s_echo_chr_val_handle) {
            portENTER_CRITICAL(&s_state_lock);
            s_notify_conn_handle = event->subscribe.conn_handle;
            s_notify_enabled = event->subscribe.cur_notify != 0;
            portEXIT_CRITICAL(&s_state_lock);
        } else {
            ESP_LOGW(TAG, "subscription ignored: unexpected attr=%u",
                     event->subscribe.attr_handle);
        }
        return 0;

    case BLE_GAP_EVENT_NOTIFY_TX:
        // status=0 表示通知已成功交给链路层发送。
        ESP_LOGI(TAG, "notify tx conn=%u attr=%u status=%d indication=%d",
                 event->notify_tx.conn_handle,
                 event->notify_tx.attr_handle,
                 event->notify_tx.status,
                 event->notify_tx.indication);
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        // 广播结束后自动重新开始，避免设备不可发现。
        ESP_LOGI(TAG, "advertising complete, restart");
        ble_echo_advertise();
        return 0;

    case BLE_GAP_EVENT_MTU:
        // MTU 变化这里只做日志记录，因为数据处理本身已经有长度上限保护。
        ESP_LOGI(TAG, "mtu update conn=%u mtu=%u",
                 event->mtu.conn_handle, event->mtu.value);
        return 0;

    default:
        return 0;
    }
}

static void ble_echo_advertise(void)
{
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    int rc;

    // 广播设备名和基础标志位，便于手机扫描并识别该设备。
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;
    fields.name = (uint8_t *)ble_svc_gap_device_name();
    fields.name_len = strlen(ble_svc_gap_device_name());
    fields.name_is_complete = 1;
    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_set_fields failed: %d", rc);
        return;
    }

    // 使用无定向可连接广播，让任意扫描端都可以连接。
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, ble_echo_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_start failed: %d", rc);
    }
}

static void ble_echo_on_reset(int reason)
{
    // 将控制器或主机复位原因打到日志里，便于排查链路问题。
    ESP_LOGE(TAG, "nimble reset, reason=%d", reason);
}

static void ble_echo_on_sync(void)
{
    uint8_t addr_val[6] = {0};
    int rc;

    // 在启动广播前确保已经拿到可用的蓝牙地址。
    rc = ble_hs_util_ensure_addr(0);
    assert(rc == 0);

    rc = ble_hs_id_infer_auto(0, &s_addr_type);
    assert(rc == 0);

    rc = ble_hs_id_copy_addr(s_addr_type, addr_val, NULL);
    assert(rc == 0);

    ESP_LOGI(TAG, "BLE address %02x:%02x:%02x:%02x:%02x:%02x",
             addr_val[5], addr_val[4], addr_val[3],
             addr_val[2], addr_val[1], addr_val[0]);

    ble_echo_advertise();
}

static void ble_echo_host_task(void *param)
{
    // NimBLE 主机协议栈运行在这个独立的 FreeRTOS 任务中。
    ESP_LOGI(TAG, "nimble host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_echo_start(void)
{
    esp_err_t err;
    int rc;

    // BLE 协议栈依赖 NVS 保存控制器和配对等相关数据。
    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    // 连接建立并订阅通知前，串口接收数据不会尝试发送。
    s_echo_value_len = 0;
    s_notify_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_notify_enabled = false;

    // 初始化 NimBLE 主机栈，并注册自定义 GAP/GATT 服务。
    nimble_port_init();

    ble_svc_gap_init();
    ble_svc_gatt_init();

    rc = ble_svc_gap_device_name_set(BLE_ECHO_DEVICE_NAME);
    if (rc != 0) {
        return ESP_FAIL;
    }

    rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) {
        return ESP_FAIL;
    }

    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) {
        return ESP_FAIL;
    }

    // 交给 NimBLE 任务继续运行，完成同步后会自动开始广播。
    ble_hs_cfg.reset_cb = ble_echo_on_reset;
    ble_hs_cfg.sync_cb = ble_echo_on_sync;

    ble_store_config_init();
    nimble_port_freertos_init(ble_echo_host_task);

    ESP_LOGI(TAG, "BLE echo service ready, name=%s", BLE_ECHO_DEVICE_NAME);
    return ESP_OK;
}
