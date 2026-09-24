/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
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
#include "sdkconfig.h"

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX 0
#endif

#define APP_ID_PLACEHOLDER 0
#define DATA_CHUNK_SIZE 244
#define BUTTON_TASK_STACK 3072
#define BUTTON_TASK_PRIO 3
#define BUTTON_POLL_MS 20
#define BUTTON_DEBOUNCE_MS 40
#define BOOT_BUTTON_GPIO GPIO_NUM_9
#define BOOT_BUTTON_ACTIVE_LEVEL 0
#define ADV_CONFIG_FLAG (1u << 0)
#define SCAN_RSP_CONFIG_FLAG (1u << 1)

static void esp_gap_cb(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);
static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param);
static void boot_button_task(void *arg);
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
static bool adv_data_configured = false;
static uint8_t adv_config_done = 0;
static uint16_t gatt_mtu = 23;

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
    return is_connected && notify_enabled && (gatt_if_for_notify != ESP_GATT_IF_NONE);
}

bool sb_ble_send_data_stream(const uint8_t *data, size_t len)
{
    esp_err_t err;
    uint16_t max_payload;

    if (data == NULL || len == 0 || len > DATA_CHUNK_SIZE) {
        return false;
    }
    if (!sb_ble_stream_ready()) {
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

    err = esp_ble_gatts_send_indicate(
        gatt_if_for_notify,
        conn_id_for_notify,
        gatt_handle_table[IDX_CHAR_VAL],
        (uint16_t)len,
        (uint8_t *)data,
        false
    );
    return err == ESP_OK;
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

static void toggle_fpga_test_pattern(void)
{
    sb_bus_type_t current = sb_stream_manager_get_fpga_protocol();
    sb_bus_type_t next = (current == SB_BUS_SPI) ? SB_BUS_DIO : SB_BUS_SPI;
    const char *pattern = (next == SB_BUS_DIO) ? "Hello World" : "ascending ASCII";
    esp_err_t err = sb_stream_manager_set_fpga_protocol(next);

    if (err == ESP_OK) {
        ESP_LOGI(CONN_TAG, "BOOT button pressed, FPGA test pattern -> %s", pattern);
    } else {
        ESP_LOGW(CONN_TAG, "BOOT button test-pattern command failed: %s", esp_err_to_name(err));
    }
}

static void boot_button_task(void *arg)
{
    const TickType_t poll_ticks = pdMS_TO_TICKS(BUTTON_POLL_MS);
    const TickType_t debounce_ticks = pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS);
    bool stable_pressed;
    TickType_t state_changed_at;
    (void)arg;

    stable_pressed = (gpio_get_level(BOOT_BUTTON_GPIO) == BOOT_BUTTON_ACTIVE_LEVEL);
    state_changed_at = xTaskGetTickCount();

    while (1) {
        bool raw_pressed = (gpio_get_level(BOOT_BUTTON_GPIO) == BOOT_BUTTON_ACTIVE_LEVEL);
        TickType_t now = xTaskGetTickCount();

        if (raw_pressed != stable_pressed) {
            if ((now - state_changed_at) >= debounce_ticks) {
                stable_pressed = raw_pressed;
                state_changed_at = now;
                if (stable_pressed) {
                    toggle_fpga_test_pattern();
                }
            }
        } else {
            state_changed_at = now;
        }

        vTaskDelay(poll_ticks > 0 ? poll_ticks : 1);
    }
}

static void init_boot_button_input(void)
{
    const gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << BOOT_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&io_conf));
    ESP_LOGI(CONN_TAG, "BOOT button FPGA test-pattern toggle enabled on GPIO %d", (int)BOOT_BUTTON_GPIO);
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
    };
    sb_stream_manager_init(&output);
    (void)sb_stream_manager_select(SB_BUS_SPI);
    init_boot_button_input();

    if (xTaskCreate(boot_button_task, "boot_button_task", BUTTON_TASK_STACK, NULL, BUTTON_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(CONN_TAG, "failed to create boot_button_task");
    }
}

void app_main(void)
{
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
        conn_id_for_notify = param->connect.conn_id;
        gatt_if_for_notify = gatts_if;
        esp_ble_gap_update_conn_params(&conn_params);
        break;
    case ESP_GATTS_MTU_EVT:
        gatt_mtu = param->mtu.mtu;
        ESP_LOGI(CONN_TAG, "MTU updated: %u", gatt_mtu);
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
        start_advertising_if_ready();
        break;
    default:
        break;
    }
}
