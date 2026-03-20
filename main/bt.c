#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "ws2812_status.h"

#define BLE_ECHO_DEVICE_NAME "ESP32C3-BLE-ECHO"
#define BLE_ECHO_PREFIX "[ECHO]:"
#define BLE_ECHO_MAX_MSG_LEN 180
#define BLE_ECHO_MAX_VALUE_LEN (sizeof(BLE_ECHO_PREFIX) - 1 + BLE_ECHO_MAX_MSG_LEN)

static const char *TAG = "ble_echo";
static uint8_t s_addr_type;
static uint16_t s_echo_chr_val_handle;
static uint8_t s_echo_value[BLE_ECHO_MAX_VALUE_LEN];
static uint16_t s_echo_value_len;
static uint16_t s_notify_conn_handle;
static bool s_notify_enabled;

static const ble_uuid128_t s_echo_service_uuid =
    BLE_UUID128_INIT(0x71, 0x32, 0x59, 0x10, 0x43, 0x8a, 0x4a, 0x93,
                     0xb1, 0x7d, 0x15, 0x62, 0x78, 0x35, 0xc3, 0x01);
static const ble_uuid128_t s_echo_char_uuid =
    BLE_UUID128_INIT(0x71, 0x32, 0x59, 0x10, 0x43, 0x8a, 0x4a, 0x93,
                     0xb1, 0x7d, 0x15, 0x62, 0x78, 0x35, 0xc3, 0x02);

void ble_store_config_init(void);

static void ble_echo_advertise(void);

static int ble_echo_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    int rc;

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR:
        rc = os_mbuf_append(ctxt->om, s_echo_value, s_echo_value_len);
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;

    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        uint16_t incoming_len = OS_MBUF_PKTLEN(ctxt->om);
        uint8_t incoming[BLE_ECHO_MAX_MSG_LEN];
        uint16_t flat_len = 0;
        size_t prefix_len = strlen(BLE_ECHO_PREFIX);

        if (incoming_len > BLE_ECHO_MAX_MSG_LEN) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        rc = ble_hs_mbuf_to_flat(ctxt->om, incoming, sizeof(incoming), &flat_len);
        if (rc != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }

        memcpy(s_echo_value, BLE_ECHO_PREFIX, prefix_len);
        memcpy(s_echo_value + prefix_len, incoming, flat_len);
        s_echo_value_len = prefix_len + flat_len;

        ESP_LOGI(TAG, "RX from conn=%u len=%u, echo len=%u",
                 conn_handle, flat_len, s_echo_value_len);
        ESP_LOG_BUFFER_HEXDUMP(TAG, incoming, flat_len, ESP_LOG_INFO);

        ws2812_status_flash_rx();
        if (s_notify_enabled && s_notify_conn_handle == conn_handle) {
            rc = ble_gatts_notify(conn_handle, s_echo_chr_val_handle);
            if (rc == 0) {
                ws2812_status_flash_tx();
            } else {
                ESP_LOGW(TAG, "notify failed: rc=%d conn=%u", rc, conn_handle);
            }
        }
        return 0;
    }

    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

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
        ESP_LOGI(TAG, "connect status=%d conn_handle=%u",
                 event->connect.status, event->connect.conn_handle);
        ws2812_status_set_ble_connected(event->connect.status == 0);
        if (event->connect.status == 0) {
            s_notify_conn_handle = event->connect.conn_handle;
        } else {
            s_notify_conn_handle = 0;
            s_notify_enabled = false;
        }
        if (event->connect.status != 0) {
            ble_echo_advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnect reason=%d", event->disconnect.reason);
        ws2812_status_set_ble_connected(false);
        s_notify_conn_handle = 0;
        s_notify_enabled = false;
        ble_echo_advertise();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "subscribe conn=%u attr=%u notify=%d",
                 event->subscribe.conn_handle,
                 event->subscribe.attr_handle,
                 event->subscribe.cur_notify);
        if (event->subscribe.attr_handle == s_echo_chr_val_handle) {
            s_notify_conn_handle = event->subscribe.conn_handle;
            s_notify_enabled = event->subscribe.cur_notify != 0;
        }
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(TAG, "advertising complete, restart");
        ble_echo_advertise();
        return 0;

    case BLE_GAP_EVENT_MTU:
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
    ESP_LOGE(TAG, "nimble reset, reason=%d", reason);
}

static void ble_echo_on_sync(void)
{
    uint8_t addr_val[6] = {0};
    int rc;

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
    ESP_LOGI(TAG, "nimble host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

esp_err_t ble_echo_start(void)
{
    esp_err_t err;
    int rc;

    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    memcpy(s_echo_value, BLE_ECHO_PREFIX, sizeof(BLE_ECHO_PREFIX) - 1);
    s_echo_value_len = sizeof(BLE_ECHO_PREFIX) - 1;
    s_notify_conn_handle = 0;
    s_notify_enabled = false;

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

    ble_hs_cfg.reset_cb = ble_echo_on_reset;
    ble_hs_cfg.sync_cb = ble_echo_on_sync;

    ble_store_config_init();
    nimble_port_freertos_init(ble_echo_host_task);

    ESP_LOGI(TAG, "BLE echo service ready, name=%s", BLE_ECHO_DEVICE_NAME);
    return ESP_OK;
}
