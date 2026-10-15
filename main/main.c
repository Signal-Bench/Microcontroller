/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"

#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gatt_common_api.h"

#include "signalbench_stream_manager.h"
#include "sbb.h"
#include "sdkconfig.h"
#include "fpga_spi_live/signalbench_fpga_spi_frame.h"
#include "fpga_spi_live/signalbench_link_records.h"
#include "fpga_spi_live/signalbench_fpga_spi_live.h"
#include "signalbench_wire_format.h"
#include "signalbench_ble_control.h"   // BLE control channel (docs/BLE_CONTROL_PROTOCOL.md)

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
#define CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS 0
#endif

#define APP_ID_PLACEHOLDER 0
#define DATA_CHUNK_SIZE 244
// LE Data Length Extension: 251-byte LL payload = one 244-byte notification
// (+3 ATT +4 L2CAP) per LL packet instead of ~10 fragments.
#define BLE_DLE_TX_OCTETS 251
#define ADV_CONFIG_FLAG (1u << 0)
#define SCAN_RSP_CONFIG_FLAG (1u << 1)

static void esp_gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);
static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param);
static void start_advertising_if_ready(void);

static const char *CONN_TAG = "CONN_DEMO";
static const char device_name[] = "BenchTop";

// Custom 128-bit UUIDs for the BenchTop data service/characteristic
static const uint8_t BENCHTOP_SERVICE_UUID[16] = {
    0x5A, 0xD1, 0x2B, 0x9F, 0x7C, 0x42, 0x4A, 0x3D,
    0xB5, 0x1E, 0x88, 0x5F, 0x10, 0x00, 0x00, 0x00
};
static const uint8_t BENCHTOP_CHAR_UUID[16] = {
    0x5A, 0xD1, 0x2B, 0x9F, 0x7C, 0x42, 0x4A, 0x3D,
    0xB5, 0x1E, 0x88, 0x5F, 0x11, 0x00, 0x00, 0x00
};
// BLE control channel (docs/BLE_CONTROL_PROTOCOL.md): Command 0x0012 (phone -> board)
// and Reply 0x0013 (board -> phone), same 128-bit base as the data characteristic.
static const uint8_t BENCHTOP_CMD_CHAR_UUID[16] = {
    0x5A, 0xD1, 0x2B, 0x9F, 0x7C, 0x42, 0x4A, 0x3D,
    0xB5, 0x1E, 0x88, 0x5F, 0x12, 0x00, 0x00, 0x00
};
static const uint8_t BENCHTOP_REPLY_CHAR_UUID[16] = {
    0x5A, 0xD1, 0x2B, 0x9F, 0x7C, 0x42, 0x4A, 0x3D,
    0xB5, 0x1E, 0x88, 0x5F, 0x13, 0x00, 0x00, 0x00
};

static esp_ble_adv_params_t adv_params = {
    .adv_int_min = 0x20,  // 20ms
    .adv_int_max = 0x20,  // 20ms
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static uint8_t adv_raw_data[] = {
    0x02, ESP_BLE_AD_TYPE_FLAG, 0x06,
    0x11, ESP_BLE_AD_TYPE_128SRV_CMPL,
    0x5A, 0xD1, 0x2B, 0x9F, 0x7C, 0x42, 0x4A, 0x3D,
    0xB5, 0x1E, 0x88, 0x5F, 0x10, 0x00, 0x00, 0x00,
    0x09, ESP_BLE_AD_TYPE_NAME_CMPL, 'B', 'e', 'n', 'c', 'h', 'T', 'o', 'p',
};

static uint8_t scan_rsp_raw_data[] = {
    0x02, ESP_BLE_AD_TYPE_TX_PWR, 0x09,
};

enum {
    IDX_SVC,
    IDX_CHAR_DECL,
    IDX_CHAR_VAL,
    IDX_CHAR_CFG,
    // BLE control channel, appended so the data characteristic keeps its handles.
    IDX_CMD_DECL,
    IDX_CMD_VAL,
    IDX_REPLY_DECL,
    IDX_REPLY_VAL,
    IDX_REPLY_CFG,
    IDX_NB,
};

static uint16_t gatt_handle_table[IDX_NB];
static esp_gatt_if_t gatt_if_for_notify = ESP_GATT_IF_NONE;
static uint16_t conn_id_for_notify = 0;
static bool is_connected = false;
static bool notify_enabled = false;
static bool notify_congested = false;
// Reply (0x0013) CCCD state. Written in the BT task, read by ble_ctl_task.
static volatile bool reply_notify_enabled = false;
static bool adv_data_configured = false;
static uint8_t adv_config_done = 0;
static uint16_t gatt_mtu = 23;
// BLE failure history for the MCU/app error byte, cumulative since boot.
// Keep this atomic so the send callback can be used by any stream task.
//   ble_notify_err:  esp_ble_gatts_send_indicate() errors (frame handed over and
//                    rejected). A refusal for flow control (no L2CAP buffer,
//                    congested, not ready) is NOT counted: the caller keeps the
//                    frame and retries, and the FPGA keeps the unacked records.
static atomic_uint_fast32_t ble_notify_err;

static const uint16_t primary_service_uuid = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t character_declaration_uuid = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t character_client_config_uuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint8_t char_prop_read_notify = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static const uint8_t cccd_default[2] = {0x00, 0x00};
static const uint8_t char_prop_write_write_nr = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
static const uint8_t reply_cccd_default[2] = {0x00, 0x00};
#define CONTROL_ATTR_MAX_LEN 20   // protocol v1: one write / reply fits a 23-byte ATT MTU

static const esp_gatts_attr_db_t gatt_db[IDX_NB] = {
    [IDX_SVC] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&primary_service_uuid, ESP_GATT_PERM_READ,
         sizeof(BENCHTOP_SERVICE_UUID), sizeof(BENCHTOP_SERVICE_UUID), (uint8_t *)BENCHTOP_SERVICE_UUID}
    },

    [IDX_CHAR_DECL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&char_prop_read_notify}
    },

    [IDX_CHAR_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t *)BENCHTOP_CHAR_UUID, ESP_GATT_PERM_READ,
         DATA_CHUNK_SIZE, 0, NULL}
    },

    [IDX_CHAR_CFG] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
         sizeof(cccd_default), sizeof(cccd_default), (uint8_t *)cccd_default}
    },

    // BLE control channel: Command (Write, Write Without Response)
    [IDX_CMD_DECL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&char_prop_write_write_nr}
    },

    [IDX_CMD_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t *)BENCHTOP_CMD_CHAR_UUID, ESP_GATT_PERM_WRITE,
         CONTROL_ATTR_MAX_LEN, 0, NULL}
    },

    // BLE control channel: Reply (Read, Notify) + CCCD
    [IDX_REPLY_DECL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&char_prop_read_notify}
    },

    [IDX_REPLY_VAL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_128, (uint8_t *)BENCHTOP_REPLY_CHAR_UUID, ESP_GATT_PERM_READ,
         CONTROL_ATTR_MAX_LEN, 0, NULL}
    },

    [IDX_REPLY_CFG] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
         sizeof(reply_cccd_default), sizeof(reply_cccd_default), (uint8_t *)reply_cccd_default}
    },
};

bool sb_ble_stream_ready(void)
{
    if (!is_connected || !notify_enabled || gatt_if_for_notify == ESP_GATT_IF_NONE) {
        return false;
    }
#if CONFIG_SIGNALBENCH_SPI_LIVE_FPGA && CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
    // CAN records are packed to whatever the MTU allows; only refuse an MTU
    // that cannot carry one worst-case record (and so before the exchange).
    if (gatt_mtu < SB_CAN_FRAME_MIN_LEN + 3u) {
        return false;
    }
#elif CONFIG_SIGNALBENCH_SPI_LIVE_FPGA
    if (sb_stream_manager_get_active() == SB_BUS_SPI &&
        gatt_mtu < SB_SPI_FRAME_OVERHEAD + SB_FPGA_SPI_CHUNK_LEN + 3u) {
        return false;
    }
#endif
    return true;
}

// Largest frame sb_ble_send_data_stream() accepts now: ATT MTU - 3, capped.
static size_t sb_ble_max_payload(void)
{
    size_t max_payload = (gatt_mtu > 3) ? (size_t)(gatt_mtu - 3) : 20u;
    return (max_payload > DATA_CHUNK_SIZE) ? DATA_CHUNK_SIZE : max_payload;
}

static sb_wire_status_t sb_current_wire_status(void)
{
    sb_wire_status_t status = {.battery_pct = SB_WIRE_BATTERY_UNKNOWN};
    sbb_snapshot_t board;

    if (sbb_get_snapshot(&board) == ESP_OK) {
        if (board.gauge_valid && board.soc_pct <= 100u) {
            status.battery_pct = (uint8_t)board.soc_pct;
        } else {
            status.mcu_errors |= SB_MCU_ERROR_GAUGE;
        }
        if (!board.exp_valid || board.charger_fault) {
            status.mcu_errors |= SB_MCU_ERROR_BOARD;
        }
    } else {
        status.mcu_errors |= SB_MCU_ERROR_GAUGE | SB_MCU_ERROR_BOARD;
    }
    uint8_t link_mcu_errors = 0u;
    if (!sb_fpga_spi_live_get_error_indicators(&status.fpga_errors, &link_mcu_errors)) {
        status.fpga_errors = SB_FPGA_ERROR_UNKNOWN;
    }
    status.mcu_errors |= link_mcu_errors;
    if (atomic_load_explicit(&ble_notify_err, memory_order_relaxed) != 0u) {
        status.mcu_errors |= SB_MCU_ERROR_BLE;
    }
    return status;
}

bool sb_ble_send_data_stream(const uint8_t *data, size_t len)
{
    esp_err_t err;
    uint16_t max_payload;
    uint8_t packet[DATA_CHUNK_SIZE];

    if (data == NULL || len < SB_WIRE_HEADER_LEN || len > DATA_CHUNK_SIZE) {
        return false;
    }
    if (!sb_ble_stream_ready() || notify_congested) {
        return false;
    }
    // BLE control SET_MODE filter (sniffer-records build only; always passes in the raw
    // build). A filtered packet returns true so its producer treats it as delivered and
    // moves on; returning false would make it retry the same packet forever.
    if (!sb_ble_control_forward_allowed(data, len)) {
        return true;
    }

    max_payload = (gatt_mtu > 3) ? (gatt_mtu - 3) : 20;
    if (max_payload > DATA_CHUNK_SIZE) {
        max_payload = DATA_CHUNK_SIZE;
    }
    if (len > max_payload) {
        ESP_LOGW(CONN_TAG, "BLE payload %u exceeds MTU limit %u", (unsigned)len, (unsigned)max_payload);
        return false;
    }

    // Host flow control (as the IDF throughput example): refuse while L2CAP
    // has no free buffer for this link, so a refused frame stays with the
    // caller (and its FPGA data unacked) instead of piling up in the BTC queue.
    const uint16_t sendable = esp_ble_get_cur_sendable_packets_num(conn_id_for_notify);
    if (sendable == 0) {
        return false;
    }

    // Every transport gets the latest three status bytes at the BLE boundary.
    // Keep the caller's buffered frame intact for retries, and retain packet-specific errors.
    memcpy(packet, data, len);
    const sb_wire_status_t status = sb_current_wire_status();
    if (!sb_wire_apply_status(packet, len, &status)) {
        return false;
    }

    // need_confirm = false: a NOTIFICATION (no per-packet ATT confirmation),
    // matching the characteristic's NOTIFY property and CCCD value 0x0001.
    err = esp_ble_gatts_send_indicate(
        gatt_if_for_notify,
        conn_id_for_notify,
        gatt_handle_table[IDX_CHAR_VAL],
        (uint16_t)len,
        packet,
        false
    );
    if (err != ESP_OK) {
        (void)atomic_fetch_add_explicit(&ble_notify_err, 1u, memory_order_relaxed);
        return false;
    }
    return true;
}

// BLE control channel hooks (signalbench_ble_control.c, ble_ctl_task context).
static void sb_ble_control_wire_status(sb_wire_status_t *out)
{
    *out = sb_current_wire_status();
}

static esp_err_t sb_ble_send_control_reply(const uint8_t *data, size_t len)
{
    uint8_t reply[CONTROL_ATTR_MAX_LEN];
    const uint16_t handle = gatt_handle_table[IDX_REPLY_VAL];

    if (data == NULL || len == 0 || len > sizeof(reply) || handle == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(reply, data, len);
    // Keep the last reply as the characteristic value, so a plain Read also returns it.
    (void)esp_ble_gatts_set_attr_value(handle, (uint16_t)len, reply);
    if (!is_connected || !reply_notify_enabled || gatt_if_for_notify == ESP_GATT_IF_NONE) {
        return ESP_ERR_INVALID_STATE;
    }
    // No sendable-packets gate here (unlike the data path): in the records build the
    // priority-5 FPGA task takes every freed L2CAP slot first, so a priority-2 sender that
    // waits for sendable > 0 can starve and lose e.g. the POWER_OFF ack. Replies are
    // serialized (at most one <= 14-byte reply in flight), so queueing one in the BTC is safe.
    // need_confirm = false: a notification, like the data characteristic.
    const esp_err_t err = esp_ble_gatts_send_indicate(gatt_if_for_notify, conn_id_for_notify, handle,
                                                      (uint16_t)len, reply, false);
    return (err == ESP_OK) ? ESP_OK : ESP_ERR_NO_MEM;   // refused now (e.g. congested): retried
}

// Quiesce data streaming when the board is about to power off.
static void sb_ble_prepare_shutdown(void)
{
    sb_stream_manager_set_enable(false);
}

// The power-off did not happen (USB appeared / rail held): restart the stream.
static void sb_ble_resume_after_shutdown(void)
{
    sb_stream_manager_set_enable(true);
}

static void start_advertising_if_ready(void)
{
    esp_err_t err;

    if (adv_config_done != 0 || !adv_data_configured || is_connected) {
        return;
    }

    err = esp_ble_gap_start_advertising(&adv_params);
    if (err != ESP_OK) {
        ESP_LOGE(CONN_TAG, "start advertising failed: %s", esp_err_to_name(err));
    }
}

static void configure_console_for_raw_dump(void)
{
#if CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX || CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY || CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX
    setvbuf(stdout, NULL, _IONBF, 0);
#endif
#if CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX || CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY
    esp_log_level_set("*", ESP_LOG_NONE);
#endif
}

static void app_main_original_backup(void)
{
    esp_err_t ret;

    //initialize NVS
    ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK( ret );

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&bt_cfg);
    if (ret) {
        ESP_LOGE(CONN_TAG, "%s initialize controller failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret) {
        ESP_LOGE(CONN_TAG, "%s enable controller failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_bluedroid_init();
    if (ret) {
        ESP_LOGE(CONN_TAG, "%s init bluetooth failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_bluedroid_enable();
    if (ret) {
        ESP_LOGE(CONN_TAG, "%s enable bluetooth failed: %s", __func__, esp_err_to_name(ret));
        return;
    }

    ret = esp_ble_gap_register_callback(esp_gap_cb);
    if (ret) {
        ESP_LOGE(CONN_TAG, "%s gap register failed, error code = %x", __func__, ret);
        return;
    }

    ret = esp_ble_gatts_register_callback(gatts_event_handler);
    if (ret) {
        ESP_LOGE(CONN_TAG, "%s gatts register failed, error code = %x", __func__, ret);
        return;
    }

    ret = esp_ble_gatts_app_register(APP_ID_PLACEHOLDER);
    if (ret) {
        ESP_LOGE(CONN_TAG, "%s gatts app register failed, error code = %x", __func__, ret);
        return;
    }

    ret = esp_ble_gatt_set_local_mtu(500);
    if (ret) {
        ESP_LOGE(CONN_TAG, "set local  MTU failed, error code = %x", ret);
        return;
    }

    ret = esp_ble_gap_set_device_name(device_name);
    if (ret) {
        ESP_LOGE(CONN_TAG, "set device name failed, error code = %x", ret);
        return;
    }

    adv_config_done = ADV_CONFIG_FLAG | SCAN_RSP_CONFIG_FLAG;
    adv_data_configured = false;

    ret = esp_ble_gap_config_adv_data_raw(adv_raw_data, sizeof(adv_raw_data));
    if (ret) {
        ESP_LOGE(CONN_TAG, "config adv data failed, error code = %x", ret);
        adv_config_done &= (uint8_t)(~ADV_CONFIG_FLAG);
    }

    ret = esp_ble_gap_config_scan_rsp_data_raw(scan_rsp_raw_data, sizeof(scan_rsp_raw_data));
    if (ret) {
        ESP_LOGE(CONN_TAG, "config scan response data failed, error code = %x", ret);
        adv_config_done &= (uint8_t)(~SCAN_RSP_CONFIG_FLAG);
    }
    start_advertising_if_ready();

    sb_stream_output_t output = {
        .tx = sb_ble_send_data_stream,
        .is_ready = sb_ble_stream_ready,
        .max_len = sb_ble_max_payload,
    };
    sb_stream_manager_init(&output);
    (void)sb_stream_manager_select(SB_BUS_SPI);

    // Power hooks only. Battery/link-statistics test packets are retired;
    // battery percentage and errors travel in each data packet's prefix.
    const sbb_report_sink_t power_hooks = {
        .prepare_shutdown = sb_ble_prepare_shutdown,
        .resume = sb_ble_resume_after_shutdown,
    };
    sbb_set_report_sink(&power_hooks);

    // BLE control channel: command queue + ble_ctl_task (static memory).
    const sb_ble_control_io_t control_io = {
        .send_reply = sb_ble_send_control_reply,
        .get_wire_status = sb_ble_control_wire_status,
    };
    ret = sb_ble_control_init(&control_io);
    if (ret != ESP_OK) {
        ESP_LOGE(CONN_TAG, "BLE control channel init failed: %s", esp_err_to_name(ret));
    }
}

void app_main(void)
{
    (void)sbb_init();
    configure_console_for_raw_dump();
    app_main_original_backup();
}

static void esp_gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
        ESP_LOGI(CONN_TAG, "Advertising data set, status %d", param->adv_data_raw_cmpl.status);
        if (param->adv_data_raw_cmpl.status == ESP_BT_STATUS_SUCCESS) {
            adv_data_configured = true;
        } else {
            ESP_LOGE(CONN_TAG, "Advertising data config failed, status %d", param->adv_data_raw_cmpl.status);
        }
        adv_config_done &= (uint8_t)(~ADV_CONFIG_FLAG);
        start_advertising_if_ready();
        break;
    case ESP_GAP_BLE_SCAN_RSP_DATA_RAW_SET_COMPLETE_EVT:
        ESP_LOGI(CONN_TAG, "Scan response data set, status %d", param->scan_rsp_data_raw_cmpl.status);
        if (param->scan_rsp_data_raw_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGW(CONN_TAG, "Scan response data config failed, status %d", param->scan_rsp_data_raw_cmpl.status);
        }
        adv_config_done &= (uint8_t)(~SCAN_RSP_CONFIG_FLAG);
        start_advertising_if_ready();
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(CONN_TAG, "Advertising start failed, status %d", param->adv_start_cmpl.status);
            break;
        }
        ESP_LOGI(CONN_TAG, "Advertising start successfully");
        break;
    case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
        if (param->adv_stop_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(CONN_TAG, "Advertising stop failed, status %d", param->adv_stop_cmpl.status);
            break;
        }
        ESP_LOGI(CONN_TAG, "Advertising stop successfully");
        break;
    case ESP_GAP_BLE_SET_PKT_LENGTH_COMPLETE_EVT:
        ESP_LOGI(CONN_TAG, "Data length update, status %d, rx_len %u, tx_len %u",
                 param->pkt_data_length_cmpl.status,
                 (unsigned)param->pkt_data_length_cmpl.params.rx_len,
                 (unsigned)param->pkt_data_length_cmpl.params.tx_len);
        break;
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        ESP_LOGI(CONN_TAG, "Connection params update, status %d, conn_int %d, latency %d, timeout %d",
                    param->update_conn_params.status,
                    param->update_conn_params.conn_int,
                    param->update_conn_params.latency,
                    param->update_conn_params.timeout);
        break;
    default:
        break;
    }
}

//because we only have one profile table in this demo, there is only one set of gatts evemt handler
static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_REG_EVT:
        ESP_LOGI(CONN_TAG, "GATT server register, status %d, app_id %d", param->reg.status, param->reg.app_id);
        esp_ble_gatts_create_attr_tab(gatt_db, gatts_if, IDX_NB, 0);
        break;
    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
        if (param->add_attr_tab.status != ESP_GATT_OK) {
            ESP_LOGE(CONN_TAG, "Create attr table failed, status %d", param->add_attr_tab.status);
            break;
        }
        if (param->add_attr_tab.num_handle != IDX_NB) {
            ESP_LOGE(CONN_TAG, "Create attr table abnormally, num_handle (%d)", param->add_attr_tab.num_handle);
            break;
        }
        memcpy(gatt_handle_table, param->add_attr_tab.handles, sizeof(gatt_handle_table));
        esp_ble_gatts_start_service(gatt_handle_table[IDX_SVC]);
        break;
    case ESP_GATTS_CONNECT_EVT:
        esp_ble_conn_update_params_t conn_params = {0};
        memcpy(conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
        conn_params.latency = 0;
        conn_params.max_int = 0x20;
        conn_params.min_int = 0x10;
        conn_params.timeout = 400;
        ESP_LOGI(CONN_TAG, "Connected, conn_id %u, remote "ESP_BD_ADDR_STR"",
                param->connect.conn_id, ESP_BD_ADDR_HEX(param->connect.remote_bda));
        is_connected = true;
        notify_enabled = false;
        notify_congested = false;
        gatt_mtu = 23;
        conn_id_for_notify = param->connect.conn_id;
        gatt_if_for_notify = gatts_if;
        reply_notify_enabled = false;
        sb_ble_control_on_connect();   // SET_MODE filter back to 0xFF (all)
        esp_ble_gap_update_conn_params(&conn_params);
        if (esp_ble_gap_set_pkt_data_len(param->connect.remote_bda, BLE_DLE_TX_OCTETS) != ESP_OK) {
            ESP_LOGW(CONN_TAG, "data length extension request failed");
        }
        break;
    case ESP_GATTS_MTU_EVT:
        gatt_mtu = param->mtu.mtu;
        ESP_LOGI(CONN_TAG, "MTU updated: %u", gatt_mtu);
        break;
    case ESP_GATTS_CONGEST_EVT:
        notify_congested = param->congest.congested;
        break;
    case ESP_GATTS_WRITE_EVT:
        if (param->write.handle == gatt_handle_table[IDX_CHAR_CFG] && param->write.len == 2) {
            uint16_t cccd = param->write.value[1] << 8 | param->write.value[0];
            notify_enabled = (cccd == 0x0001);
            ESP_LOGI(CONN_TAG, "Notify %s", notify_enabled ? "enabled" : "disabled");
        } else if (param->write.handle == gatt_handle_table[IDX_CMD_VAL] && !param->write.is_prep) {
            // BLE control command: copied into a queue, executed by ble_ctl_task.
            sb_ble_control_on_write(param->write.value, param->write.len);
        } else if (param->write.handle == gatt_handle_table[IDX_REPLY_CFG] && param->write.len == 2) {
            uint16_t cccd = param->write.value[1] << 8 | param->write.value[0];
            reply_notify_enabled = (cccd == 0x0001);
            ESP_LOGI(CONN_TAG, "Control reply notify %s", reply_notify_enabled ? "enabled" : "disabled");
        }
        break;
    case ESP_GATTS_DISCONNECT_EVT:
        ESP_LOGI(CONN_TAG, "Disconnected, remote "ESP_BD_ADDR_STR", reason 0x%02x",
                ESP_BD_ADDR_HEX(param->disconnect.remote_bda), param->disconnect.reason);
        is_connected = false;
        notify_enabled = false;
        notify_congested = false;
        gatt_mtu = 23;
        gatt_if_for_notify = ESP_GATT_IF_NONE;
        reply_notify_enabled = false;
        sb_ble_control_on_disconnect();
        start_advertising_if_ready();
        break;
    default:
        break;
    }
}
