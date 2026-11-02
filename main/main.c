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
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "signalbench_stream_manager.h"
#include "signalbench_ble_control.h"
#include "sbb.h"
#include "sdkconfig.h"
#include "fpga_spi_live/signalbench_fpga_cfg.h"
#include "fpga_spi_live/signalbench_rec_pipeline.h"
#include "fpga_spi_live/signalbench_fpga_spi_live.h"
#include "signalbench_wire_format.h"

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX 0
#endif

#if !CONFIG_SIGNALBENCH_SPI_LIVE_FPGA || !CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
#error "Protocol v3 firmware is the live FPGA sniffer-record build: enable SIGNALBENCH_SPI_LIVE_FPGA and SIGNALBENCH_FPGA_PAYLOAD_RECORDS"
#endif

// SET_BAUD / SET_SPI_CFG reply once the FPGA echo confirms, else FAILED (contract section 5).
#define SB_CFG_CONFIRM_TIMEOUT_MS 500u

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
static const uint8_t BENCHTOP_COMMAND_UUID[16] = {
    0x5A, 0xD1, 0x2B, 0x9F, 0x7C, 0x42, 0x4A, 0x3D,
    0xB5, 0x1E, 0x88, 0x5F, 0x12, 0x00, 0x00, 0x00
};
static const uint8_t BENCHTOP_RESULT_UUID[16] = {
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
    IDX_COMMAND_DECL,
    IDX_COMMAND_VAL,
    IDX_RESULT_DECL,
    IDX_RESULT_VAL,
    IDX_RESULT_CFG,
    IDX_NB,
};

static uint16_t gatt_handle_table[IDX_NB];
static _Atomic(esp_gatt_if_t) gatt_if_for_notify = ESP_GATT_IF_NONE;
static atomic_uint_fast16_t conn_id_for_notify = 0;
static atomic_bool is_connected = false;
static atomic_bool notify_enabled = false;
static atomic_bool notify_congested = false;
static bool adv_data_configured = false;
static uint8_t adv_config_done = 0;
static atomic_uint_fast16_t gatt_mtu = 23;
// BLE failure history for the MCU/app error byte, cumulative since boot.
// Keep this atomic so the send callback can be used by any stream task.
//   ble_notify_err:  esp_ble_gatts_send_indicate() errors (frame handed over and
//                    rejected). A refusal for flow control (no L2CAP buffer,
//                    congested, not ready) is NOT counted: the caller keeps the
//                    frame and retries, and the FPGA keeps the unacked records.
static atomic_uint_fast32_t ble_notify_err;

// Protocol v3 notification sequence number (contract section 4): one u16 for every
// notification on the data characteristic, stamped after prepare_notification,
// advanced only when esp_ble_gatts_send_indicate() returns ESP_OK, reset to 0 on each
// new connection. Senders are the FPGA task and the control worker (heartbeat), so
// stamp + send + advance run under s_seq_mutex. The BT task never takes the mutex: a
// connect bumps s_conn_gen and the next sender resets the counter.
static SemaphoreHandle_t s_seq_mutex;
static uint16_t s_seq;
static uint32_t s_seq_conn_gen;
static atomic_uint_fast32_t s_conn_gen;
#define SB_SEQ_LOCK_TIMEOUT_MS 20u

static const uint16_t primary_service_uuid = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t character_declaration_uuid = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t character_client_config_uuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint8_t char_prop_write = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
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
    [IDX_COMMAND_DECL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&char_prop_write}
    },
    [IDX_COMMAND_VAL] = {
        {ESP_GATT_RSP_BY_APP},
        {ESP_UUID_LEN_128, (uint8_t *)BENCHTOP_COMMAND_UUID, ESP_GATT_PERM_WRITE, SB_CTL_MAX_WRITE_LEN, 0, NULL}
    },
    [IDX_RESULT_DECL] = {
        {ESP_GATT_AUTO_RSP},
        {ESP_UUID_LEN_16, (uint8_t *)&character_declaration_uuid, ESP_GATT_PERM_READ,
         sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&char_prop_read_notify}
    },
    [IDX_RESULT_VAL] = {
        {ESP_GATT_RSP_BY_APP},
        {ESP_UUID_LEN_128, (uint8_t *)BENCHTOP_RESULT_UUID, ESP_GATT_PERM_READ,
         SB_CONTROL_RESULT_LEN, 0, NULL}
    },
    [IDX_RESULT_CFG] = {
        {ESP_GATT_RSP_BY_APP},
        {ESP_UUID_LEN_16, (uint8_t *)&character_client_config_uuid, ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
         sizeof(cccd_default), sizeof(cccd_default), (uint8_t *)cccd_default}
    },
};

static bool sb_ble_link_ready(void)
{
    return is_connected && notify_enabled && gatt_if_for_notify != ESP_GATT_IF_NONE;
}

bool sb_ble_stream_ready(void)
{
    if (!sb_ble_link_ready()) {
        return false;
    }
    // Records are packed to whatever the MTU allows; only refuse an MTU that cannot
    // carry one worst-case group of any protocol (and so before the exchange).
    if (gatt_mtu < SB_REC_PIPE_MIN_FRAME_LEN + 3u) {
        return false;
    }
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

static bool ble_notify_tx(void *ctx, const uint8_t *pkt, size_t len)
{
    (void)ctx;
    // need_confirm = false: a NOTIFICATION (no per-packet ATT confirmation),
    // matching the characteristic's NOTIFY property and CCCD value 0x0001.
    const esp_err_t err = esp_ble_gatts_send_indicate(gatt_if_for_notify, conn_id_for_notify,
                                                      gatt_handle_table[IDX_CHAR_VAL],
                                                      (uint16_t)len, (uint8_t *)pkt, false);
    if (err != ESP_OK) {
        (void)atomic_fetch_add_explicit(&ble_notify_err, 1u, memory_order_relaxed);
        return false;
    }
    return true;
}

bool sb_ble_send_data_stream(const uint8_t *data, size_t len)
{
    uint16_t max_payload;
    uint8_t packet[DATA_CHUNK_SIZE];

    if (data == NULL || len < SB_WIRE_HEADER_LEN || len > DATA_CHUNK_SIZE) {
        return false;
    }
    if (!sb_ble_link_ready()) {
        return false;
    }
    // A filtered packet is consumed, not retried forever. Check the source's
    // protocol before it is masked as FF for the initial no-protocol state.
    if (!sb_ble_control_forward_allowed(data, len)) return true;
    if (notify_congested) return false;
    // The empty heartbeat fits the default ATT MTU. Captured values stream before
    // selection too, subject to the normal payload/MTU limits.
    const bool empty_default = data[SB_WIRE_PROTOCOL_OFFSET] == SB_BUS_NONE &&
                               len == SB_WIRE_HEADER_LEN;
    if (!empty_default && !sb_ble_stream_ready()) {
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
    if (sendable == 0 || (sb_ble_control_reply_pending() && sendable <= 1)) {
        return false;
    }

    // Apply status; MCU err FF until the app selects a protocol (the protocol byte stays
    // real). Keep the caller's frame unchanged for retries.
    memcpy(packet, data, len);
    const sb_wire_status_t status = sb_current_wire_status();
    if (!sb_wire_prepare_notification(packet, len, sb_ble_control_has_protocol(), &status)) {
        return false;
    }

    // The single place seq is applied (sb_wire_send_with_seq).
    if (s_seq_mutex == NULL ||
        xSemaphoreTake(s_seq_mutex, pdMS_TO_TICKS(SB_SEQ_LOCK_TIMEOUT_MS)) != pdTRUE) {
        return false;
    }
    const uint32_t conn_gen = (uint32_t)atomic_load_explicit(&s_conn_gen, memory_order_relaxed);
    if (conn_gen != s_seq_conn_gen) {
        s_seq_conn_gen = conn_gen;
        s_seq = 0u;   // new connection: receivers reset their tracker too
    }
    const bool sent = sb_wire_send_with_seq(packet, len, &s_seq, ble_notify_tx, NULL);
    xSemaphoreGive(s_seq_mutex);
    if (sent) {
        sb_ble_control_note_notification_sent();   // restarts the ~1 s heartbeat period
    }
    return sent;
}

// Heartbeat (contract section 4): protocol FF, len 0, sent by the control worker when
// nothing went out for ~1 s, selected or not. sb_wire_prepare_notification() sets MCU err
// FF while no protocol is selected, else the current MCU error bits.
static void sb_ble_send_heartbeat(void)
{
    uint8_t packet[SB_WIRE_HEADER_LEN];
    if (sb_wire_write_header(packet, sizeof(packet), SB_BUS_NONE, 0u)) {
        (void)sb_ble_send_data_stream(packet, sizeof(packet));
    }
}

// PR #3 command dispatcher hooks. All run on the control worker, not the BT task.
// Raw-build hook only; the records build never switches the stream source.
static sb_ctl_status_t control_select_source(void *ctx, uint8_t transport)
{
    (void)ctx;
    const esp_err_t err = sb_stream_manager_select((sb_bus_type_t)transport);
    if (err == ESP_OK) return SB_CTL_ST_OK;
    if (err == ESP_ERR_NOT_SUPPORTED) return SB_CTL_ST_NOT_SUPPORTED;
    if (err == ESP_ERR_INVALID_ARG) return SB_CTL_ST_BAD_ARGUMENT;
    return SB_CTL_ST_FAILED;
}

static bool control_get_enabled(void *ctx)
{
    (void)ctx;
    return sb_stream_manager_get_enable();
}

static void control_set_enabled(void *ctx, bool enabled)
{
    (void)ctx;
    sb_stream_manager_set_enable(enabled);
}

static sb_ctl_status_t cfg_status_of(esp_err_t err)
{
    if (err == ESP_OK) return SB_CTL_ST_OK;
    if (err == ESP_ERR_INVALID_ARG) return SB_CTL_ST_BAD_ARGUMENT;
    return SB_CTL_ST_FAILED;   // no echo within 500 ms, or the FPGA task is not running
}

// SET_MODE -> probe_mode (SPI 2, I2C 3, DIO 1, UART 0; CAN / all leave it). The reply
// does not wait for the echo; GET_STATUS reports the confirmed probe_mode.
static sb_ctl_status_t control_set_probe_mode(void *ctx, uint8_t transport)
{
    (void)ctx;
    uint8_t probe_mode;
    if (!sb_fpga_cfg_probe_mode_for_transport(transport, &probe_mode)) {
        return SB_CTL_ST_OK;
    }
    return cfg_status_of(sb_fpga_spi_live_request_probe_mode(probe_mode));
}

static sb_ctl_status_t control_set_baud(void *ctx, uint8_t channel, uint32_t baud)
{
    (void)ctx;
    return cfg_status_of(sb_fpga_spi_live_set_uart_baud(channel, baud, SB_CFG_CONFIRM_TIMEOUT_MS));
}

static uint32_t control_get_baud(void *ctx, uint8_t channel)
{
    (void)ctx;
    return sb_fpga_spi_live_get_uart_baud(channel);
}

static sb_ctl_status_t control_set_spi_cfg(void *ctx, uint8_t spi_cfg)
{
    (void)ctx;
    return cfg_status_of(sb_fpga_spi_live_set_spi_cfg(spi_cfg, SB_CFG_CONFIRM_TIMEOUT_MS));
}

static sb_ctl_status_t control_get_status(void *ctx, sb_ctl_board_status_t *out)
{
    (void)ctx;
    const sb_wire_status_t wire = sb_current_wire_status();
    out->battery_pct = wire.battery_pct;
    out->fpga_errors = wire.fpga_errors;
    out->mcu_errors = sb_ble_control_has_protocol() ? wire.mcu_errors : SB_MCU_ERROR_NO_PROTOCOL;
    out->vbat_mv = SB_CTL_VBAT_UNKNOWN;
    out->current_ma = SB_CTL_CURRENT_UNKNOWN;
    sb_fpga_spi_live_get_cfg_status(&out->cfg_gen, &out->probe_mode_confirmed);
    sbb_snapshot_t board;
    if (sbb_get_snapshot(&board) == ESP_OK) {
        if (board.gauge_valid) {
            out->vbat_mv = board.voltage_mv;
            out->current_ma = board.current_ma;
        }
        out->power_state = board.mode == SBB_MODE_CHGDISP;
        out->usb_present = board.usb_present;
        out->charging = board.charging;
        out->charge_full = board.charge_full;
    }
    return SB_CTL_ST_OK;
}

static sb_ctl_status_t control_poweroff_check(void *ctx, sb_ctl_poweroff_outcome_t *outcome)
{
    (void)ctx;
    if (sbb_power_off_pending()) return SB_CTL_ST_BUSY;
    sbb_snapshot_t board;
    if (sbb_get_snapshot(&board) != ESP_OK) return SB_CTL_ST_FAILED;
    *outcome = sb_ctl_poweroff_outcome(board.mode == SBB_MODE_CHGDISP,
                                       board.exp_valid && board.usb_present);
    return SB_CTL_ST_OK;
}

static void control_poweroff(uint8_t predicted)
{
    (void)predicted;
    sbb_poweroff_outcome_t actual;
    const esp_err_t err = sbb_request_power_off(&actual);
    if (err != ESP_OK) ESP_LOGW(CONN_TAG, "power-off request refused: %s", esp_err_to_name(err));
}

static const sb_ctl_platform_t control_platform = {
    .records_build = true,
    .baud_runtime_supported = true,
    .select_source = control_select_source,
    .get_stream_enabled = control_get_enabled,
    .set_stream_enabled = control_set_enabled,
    .set_probe_mode = control_set_probe_mode,
    .set_uart_baud = control_set_baud,
    .get_uart_baud = control_get_baud,
    .set_spi_cfg = control_set_spi_cfg,
    .get_board_status = control_get_status,
    .power_off_check = control_poweroff_check,
};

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

    // Finish the capture/control setup before advertising can accept writes.
    s_seq_mutex = xSemaphoreCreateMutex();
    if (s_seq_mutex == NULL) {
        ESP_LOGE(CONN_TAG, "seq mutex allocation failed");
        return;
    }
    const sb_stream_output_t output = {
        .tx = sb_ble_send_data_stream,
        .is_ready = sb_ble_stream_ready,
        .max_len = sb_ble_max_payload,
    };
    sb_stream_manager_init(&output);
    (void)sb_stream_manager_select(SB_BUS_SPI);
    ESP_ERROR_CHECK(sb_ble_control_init(&control_platform, sb_ble_send_heartbeat, control_poweroff));

    // Battery/link statistics travel in each data packet's status prefix.
    const sbb_report_sink_t power_hooks = {
        .prepare_shutdown = sb_ble_prepare_shutdown,
        .resume = sb_ble_resume_after_shutdown,
    };
    sbb_set_report_sink(&power_hooks);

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
        sb_ble_control_set_handles(gatt_handle_table[IDX_COMMAND_VAL],
                                   gatt_handle_table[IDX_RESULT_VAL], gatt_handle_table[IDX_RESULT_CFG]);
        esp_ble_gatts_start_service(gatt_handle_table[IDX_SVC]);
        break;
    case ESP_GATTS_CONNECT_EVT:
        // Streaming and control share one owner. Do not replace its handles
        // or route its queued results to a second central.
        if (is_connected) {
            (void)esp_ble_gatts_close(gatts_if, param->connect.conn_id);
            return;
        }
        esp_ble_conn_update_params_t conn_params = {0};
        memcpy(conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
        conn_params.latency = 0;
        conn_params.max_int = 0x20;
        conn_params.min_int = 0x10;
        conn_params.timeout = 400;
        ESP_LOGI(CONN_TAG, "Connected, conn_id %u, remote "ESP_BD_ADDR_STR"",
                param->connect.conn_id, ESP_BD_ADDR_HEX(param->connect.remote_bda));
        (void)atomic_fetch_add_explicit(&s_conn_gen, 1u, memory_order_relaxed);   // seq restarts at 0
        is_connected = true;
        notify_enabled = false;
        notify_congested = false;
        gatt_mtu = 23;
        conn_id_for_notify = param->connect.conn_id;
        gatt_if_for_notify = gatts_if;
        esp_ble_gap_update_conn_params(&conn_params);
        if (esp_ble_gap_set_pkt_data_len(param->connect.remote_bda, BLE_DLE_TX_OCTETS) != ESP_OK) {
            ESP_LOGW(CONN_TAG, "data length extension request failed");
        }
        break;
    case ESP_GATTS_MTU_EVT:
        if (!is_connected || param->mtu.conn_id != conn_id_for_notify) {
            return;
        }
        gatt_mtu = param->mtu.mtu;
        ESP_LOGI(CONN_TAG, "MTU updated: %u", gatt_mtu);
        break;
    case ESP_GATTS_CONGEST_EVT:
        if (!is_connected || param->congest.conn_id != conn_id_for_notify) {
            return;
        }
        notify_congested = param->congest.congested;
        break;
    case ESP_GATTS_WRITE_EVT:
        if (is_connected && param->write.conn_id == conn_id_for_notify &&
            !param->write.is_prep && param->write.offset == 0 &&
            param->write.handle == gatt_handle_table[IDX_CHAR_CFG] && param->write.len == 2) {
            uint16_t cccd = param->write.value[1] << 8 | param->write.value[0];
            notify_enabled = (cccd == 0x0001);
            ESP_LOGI(CONN_TAG, "Notify %s", notify_enabled ? "enabled" : "disabled");
        }
        break;
    case ESP_GATTS_DISCONNECT_EVT:
        if (!is_connected || param->disconnect.conn_id != conn_id_for_notify) {
            return;
        }
        ESP_LOGI(CONN_TAG, "Disconnected, remote "ESP_BD_ADDR_STR", reason 0x%02x",
                ESP_BD_ADDR_HEX(param->disconnect.remote_bda), param->disconnect.reason);
        is_connected = false;
        notify_enabled = false;
        notify_congested = false;
        gatt_mtu = 23;
        gatt_if_for_notify = ESP_GATT_IF_NONE;
        start_advertising_if_ready();
        break;
    default:
        break;
    }
    sb_ble_control_on_event(event, gatts_if, param);
}
