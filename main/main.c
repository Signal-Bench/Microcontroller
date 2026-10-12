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
#include "signalbench_battery_frame.h"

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
    IDX_NB,
};

static uint16_t gatt_handle_table[IDX_NB];
static esp_gatt_if_t gatt_if_for_notify = ESP_GATT_IF_NONE;
static uint16_t conn_id_for_notify = 0;
static bool is_connected = false;
static bool notify_enabled = false;
static bool notify_congested = false;
static bool adv_data_configured = false;
static uint8_t adv_config_done = 0;
static uint16_t gatt_mtu = 23;
// Largest L2CAP free-buffer count seen on this connection: when the current
// count is back at it, the host queue is empty (sb_ble_tx_flushed). Written by
// the sending tasks; a stale value only makes the flush wait end early, and
// that wait is bounded (1 s) by the caller.
static volatile uint16_t ble_sendable_max = 0;
static uint16_t battery_frame_seq = 0;   // Transport 0x10 has its own sequence space

// BLE counters for TLV 0xB2 (CONTRACT.md 7.2), cumulative since boot.
// sb_ble_send_data_stream() runs in two tasks (fpga_spi_live_task and sbb_task),
// so these are C11 atomics (RV32IMAC: single AMO instruction, no lock).
//   ble_notify_ok:   notifications the BLE stack accepted.
//   ble_notify_err:  esp_ble_gatts_send_indicate() errors (frame handed over and
//                    rejected). A refusal for flow control (no L2CAP buffer,
//                    congested, not ready) is NOT counted: the caller keeps the
//                    frame and retries, and the FPGA keeps the unacked records.
static atomic_uint_fast32_t ble_notify_ok;
static atomic_uint_fast32_t ble_notify_err;

static const uint16_t primary_service_uuid = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t character_declaration_uuid = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t character_client_config_uuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint8_t char_prop_read_notify = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static const uint8_t cccd_default[2] = {0x00, 0x00};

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

bool sb_ble_send_data_stream(const uint8_t *data, size_t len)
{
    esp_err_t err;
    uint16_t max_payload;

    if (data == NULL || len == 0 || len > DATA_CHUNK_SIZE) {
        return false;
    }
    if (!sb_ble_stream_ready() || notify_congested) {
        return false;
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
    if (sendable > ble_sendable_max) {
        ble_sendable_max = sendable;
    }
    if (sendable == 0) {
        return false;
    }

    // need_confirm = false: a NOTIFICATION (no per-packet ATT confirmation),
    // matching the characteristic's NOTIFY property and CCCD value 0x0001.
    err = esp_ble_gatts_send_indicate(
        gatt_if_for_notify,
        conn_id_for_notify,
        gatt_handle_table[IDX_CHAR_VAL],
        (uint16_t)len,
        (uint8_t *)data,
        false
    );
    if (err != ESP_OK) {
        (void)atomic_fetch_add_explicit(&ble_notify_err, 1u, memory_order_relaxed);
        return false;
    }
    (void)atomic_fetch_add_explicit(&ble_notify_ok, 1u, memory_order_relaxed);
    return true;
}

// TLV 0xB2 Link Stats: FPGA link counters (snapshot from the SPI task) + BLE counters.
// ble_failures_or_drops = notify API errors + records discarded on the ESP side.
static void sb_collect_link_stats(sb_link_stats_t *ls)
{
    if (!sb_fpga_spi_live_get_link_stats(ls)) {
        ls->spi_transactions = SB_LINK_STATS_NA;
        ls->link_frames_ok = SB_LINK_STATS_NA;
        ls->link_errors = SB_LINK_STATS_NA;
        ls->fpga_records_dropped = SB_LINK_STATS_NA;
        ls->ble_failures_or_drops = 0u;
    }
    ls->ble_frames_sent = (uint32_t)atomic_load_explicit(&ble_notify_ok, memory_order_relaxed);
    ls->ble_failures_or_drops += (uint32_t)atomic_load_explicit(&ble_notify_err, memory_order_relaxed);
}

// ---- Battery SB frame transport for signalbench_board (CONTRACT.md section 2) ----
// Called from sbb_task only.
// The frame carries TLV 0xB0 and TLV 0xB2 Link Stats (CONTRACT.md 7.2). If the
// negotiated MTU cannot hold both (ATT MTU < 58), 0xB0 goes alone rather than
// not at all; with the usual 247+ MTU that never happens.
static bool sb_ble_send_battery(const sbb_battery_report_t *report)
{
    uint8_t frame[SB_BATTERY_LINK_FRAME_LEN];
    sb_link_stats_t ls;
    size_t len;

    sb_collect_link_stats(&ls);
    if (sb_ble_max_payload() >= SB_BATTERY_LINK_FRAME_LEN) {
        len = sb_battery_encode_frame_ex(frame, sizeof(frame), battery_frame_seq, report, &ls);
    } else {
        len = sb_battery_encode_frame(frame, sizeof(frame), battery_frame_seq, report);
    }
    if (len == 0 || !sb_ble_send_data_stream(frame, len)) {
        return false;
    }
    battery_frame_seq++;
    return true;
}

// True when nothing is left in the host BLE queue (or nothing can be sent).
// Packets already handed to the controller are not visible here; the caller
// adds a short grace period for those.
static bool sb_ble_tx_flushed(void)
{
    if (!is_connected || gatt_if_for_notify == ESP_GATT_IF_NONE) {
        return true;
    }
    const uint16_t sendable = esp_ble_get_cur_sendable_packets_num(conn_id_for_notify);
    if (sendable > ble_sendable_max) {
        ble_sendable_max = sendable;
    }
    return ble_sendable_max > 0 && sendable >= ble_sendable_max;
}

// Final SOCF frame: stop the CAN stream so it does not compete for buffers.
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

    const sbb_report_sink_t battery_sink = {
        .send = sb_ble_send_battery,
        .flushed = sb_ble_tx_flushed,
        .prepare_shutdown = sb_ble_prepare_shutdown,
        .resume = sb_ble_resume_after_shutdown,
    };
    sbb_set_report_sink(&battery_sink);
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
        ble_sendable_max = 0;
        conn_id_for_notify = param->connect.conn_id;
        gatt_if_for_notify = gatts_if;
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
        }
        break;
    case ESP_GATTS_DISCONNECT_EVT:
        ESP_LOGI(CONN_TAG, "Disconnected, remote "ESP_BD_ADDR_STR", reason 0x%02x",
                ESP_BD_ADDR_HEX(param->disconnect.remote_bda), param->disconnect.reason);
        is_connected = false;
        notify_enabled = false;
        notify_congested = false;
        gatt_mtu = 23;
        ble_sendable_max = 0;
        gatt_if_for_notify = ESP_GATT_IF_NONE;
        start_advertising_if_ready();
        break;
    default:
        break;
    }
}
