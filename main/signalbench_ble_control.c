#include "signalbench_ble_control.h"

#include <stdatomic.h>
#include <string.h>

#include "esp_gatt_common_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define CONTROL_TASK_STACK 3072
#define CONTROL_TASK_PRIORITY 6
#define CONTROL_REPLY_TIMEOUT_MS 2000u
#define CONTROL_IDLE_TICKS ((TickType_t)((1000u + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS))
// Heartbeat (contract section 4): when no notification went out for ~1 s, selected or not.
#define CONTROL_HEARTBEAT_TICKS CONTROL_IDLE_TICKS
#define CONTROL_RETRY_TICKS ((TickType_t)((10u + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS))

static const char *TAG = "SB_CONTROL";

typedef struct {
    uint32_t session;
    uint8_t len;
    uint8_t data[SB_CTL_MAX_WRITE_LEN];
} control_command_t;

typedef struct {
    uint32_t session;
    uint16_t conn_id;
    esp_gatt_if_t gatts_if;
    bool connected;
    bool subscribed;
    bool congested;
    sb_bus_type_t protocol;
    bool protocol_received;
    size_t result_len;
    uint8_t result[SB_CONTROL_RESULT_LEN];
} control_state_t;

static QueueHandle_t s_queue;
static sb_ctl_platform_t s_platform;
static sb_control_poweroff_fn s_poweroff;
static sb_control_idle_fn s_idle;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static control_state_t s_state;
static atomic_bool s_reply_pending;
static uint16_t s_command_handle;
static uint16_t s_result_handle;
static uint16_t s_result_cccd_handle;
// Tick of the last data-characteristic notification (or heartbeat attempt) on this
// connection. Written by any sender (FPGA task, control worker) and the BT task on
// connect, read by the control worker; always under s_lock.
static TickType_t s_last_notify;

static control_state_t control_snapshot(void)
{
    control_state_t state;
    portENTER_CRITICAL(&s_lock);
    state = s_state;
    portEXIT_CRITICAL(&s_lock);
    return state;
}

bool sb_ble_control_reply_pending(void)
{
    return atomic_load_explicit(&s_reply_pending, memory_order_relaxed);
}

sb_bus_type_t sb_ble_control_get_protocol(void)
{
    const control_state_t state = control_snapshot();
    return state.connected ? state.protocol : SB_BUS_NONE;
}

bool sb_ble_control_has_protocol(void)
{
    const control_state_t state = control_snapshot();
    return state.connected && state.protocol_received;
}

bool sb_ble_control_transport_forwarded(uint8_t transport)
{
    const control_state_t state = control_snapshot();
    return !state.protocol_received || sb_ctl_transport_forwarded((uint8_t)state.protocol, transport);
}

bool sb_ble_control_forward_allowed(const uint8_t *frame, size_t len)
{
    const control_state_t state = control_snapshot();
    return sb_ctl_filter_pass(state.protocol_received ? (uint8_t)state.protocol : SB_CTL_TRANSPORT_ALL,
                               frame, len);
}

static uint8_t control_get_filter(void *ctx)
{
    (void)ctx;
    return (uint8_t)sb_ble_control_get_protocol();
}

static void control_set_filter(void *ctx, uint8_t transport)
{
    const uint32_t session = *(const uint32_t *)ctx;
    portENTER_CRITICAL(&s_lock);
    if (s_state.connected && s_state.session == session) {
        s_state.protocol = (sb_bus_type_t)transport;
        s_state.protocol_received = true;
    }
    portEXIT_CRITICAL(&s_lock);
}

static void control_publish_result(uint32_t session, uint8_t *result, size_t len)
{
    portENTER_CRITICAL(&s_lock);
    if (!s_state.connected || s_state.session != session) {
        portEXIT_CRITICAL(&s_lock);
        return;
    }
    memcpy(s_state.result, result, len);
    s_state.result_len = len;
    portEXIT_CRITICAL(&s_lock);

    const TickType_t started = xTaskGetTickCount();
    const TickType_t timeout = (CONTROL_REPLY_TIMEOUT_MS + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS;
    atomic_store_explicit(&s_reply_pending, true, memory_order_relaxed);
    for (;;) {
        const control_state_t state = control_snapshot();
        if (!state.connected || state.session != session || !state.subscribed) {
            break;
        }
        if (!state.congested && esp_ble_get_cur_sendable_packets_num(state.conn_id) > 0 &&
            esp_ble_gatts_send_indicate(state.gatts_if, state.conn_id, s_result_handle,
                                        len, result, false) == ESP_OK) {
            break;
        }
        if ((TickType_t)(xTaskGetTickCount() - started) >= timeout) {
            ESP_LOGW(TAG, "result notification timed out; latest result remains readable");
            break;
        }
        vTaskDelay(CONTROL_RETRY_TICKS);
    }
    atomic_store_explicit(&s_reply_pending, false, memory_order_relaxed);
}

static void control_execute(const control_command_t *command)
{
    const control_state_t state = control_snapshot();
    if (!state.connected || state.session != command->session) {
        return;
    }
    uint8_t result[SB_CTL_MAX_REPLY_LEN];
    sb_ctl_post_action_t post = SB_CTL_POST_NONE;
    sb_ctl_platform_t platform = s_platform;
    platform.ctx = (void *)&command->session;
    const size_t len = sb_ctl_dispatch(command->data, command->len, &platform,
                                       result, sizeof(result), &post);
    if (len == 0) return;
    if (result[0] == (SB_CTL_OP_SET_MODE | SB_CTL_REPLY_FLAG) && result[2] == SB_CTL_ST_OK) {
        sb_ctl_cmd_t parsed;
        uint8_t opcode, request_id;
        sb_ctl_status_t error;
        if (sb_ctl_parse(command->data, command->len, &parsed, &opcode, &request_id, &error) == SB_CTL_PARSE_OK) {
            control_set_filter((void *)&command->session, parsed.transport);
        }
    }
    control_publish_result(command->session, result, len);
    if (post == SB_CTL_POST_POWER_OFF && s_poweroff != NULL) {
        vTaskDelay((300u + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS);
        const control_state_t current = control_snapshot();
        if (current.connected && current.session == command->session) s_poweroff(result[SB_CTL_REPLY_HDR_LEN]);
    }
}

void sb_ble_control_note_notification_sent(void)
{
    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&s_lock);
    s_last_notify = now;
    portEXIT_CRITICAL(&s_lock);
}

// Ticks until the heartbeat is due (0 = now); CONTROL_IDLE_TICKS while disconnected.
static TickType_t control_heartbeat_wait(void)
{
    const TickType_t now = xTaskGetTickCount();
    portENTER_CRITICAL(&s_lock);
    const bool connected = s_state.connected;
    const TickType_t elapsed = now - s_last_notify;
    portEXIT_CRITICAL(&s_lock);
    if (!connected || s_idle == NULL) {
        return CONTROL_IDLE_TICKS;
    }
    return (elapsed >= CONTROL_HEARTBEAT_TICKS) ? 0 : (TickType_t)(CONTROL_HEARTBEAT_TICKS - elapsed);
}

// Heartbeat when nothing went out for CONTROL_HEARTBEAT_TICKS, whether or not a protocol
// is selected (the idle hook builds it; MCU err FF only while nothing is selected). The
// attempt itself restarts the period, so an unsubscribed client is tried once a second.
static void control_heartbeat_if_due(void)
{
    const TickType_t now = xTaskGetTickCount();
    bool due = false;
    portENTER_CRITICAL(&s_lock);
    if (s_state.connected && (TickType_t)(now - s_last_notify) >= CONTROL_HEARTBEAT_TICKS) {
        s_last_notify = now;
        due = true;
    }
    portEXIT_CRITICAL(&s_lock);
    if (due && s_idle != NULL) {
        s_idle();
    }
}

static void control_poll(void)
{
    control_command_t command;
    if (xQueueReceive(s_queue, &command, control_heartbeat_wait()) == pdTRUE) {
        control_execute(&command);
    }
    control_heartbeat_if_due();
}

static void control_task(void *arg)
{
    (void)arg;
    for (;;) {
        control_poll();
    }
}

esp_err_t sb_ble_control_init(const sb_ctl_platform_t *platform, sb_control_idle_fn idle,
                             sb_control_poweroff_fn poweroff)
{
    if (platform == NULL || platform->select_source == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_queue != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_queue = xQueueCreate(SB_CONTROL_QUEUE_DEPTH, sizeof(control_command_t));
    if (s_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_platform = *platform;
    s_platform.get_filter = control_get_filter;
    s_platform.set_filter = control_set_filter;
    s_platform.get_active_source = control_get_filter;
    s_poweroff = poweroff;
    s_idle = idle;
    s_state.gatts_if = ESP_GATT_IF_NONE;
    s_state.protocol = SB_BUS_NONE;
    s_state.protocol_received = false;
    s_state.result_len = 0;
    if (xTaskCreate(control_task, "sb_control", CONTROL_TASK_STACK, NULL,
                    CONTROL_TASK_PRIORITY, NULL) != pdPASS) {
        vQueueDelete(s_queue);
        s_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void sb_ble_control_set_handles(uint16_t command, uint16_t result, uint16_t result_cccd)
{
    s_command_handle = command;
    s_result_handle = result;
    s_result_cccd_handle = result_cccd;
}

static esp_gatt_status_t control_write(const esp_ble_gatts_cb_param_t *param)
{
    const control_state_t state = control_snapshot();
    if (!state.connected || param->write.conn_id != state.conn_id || s_queue == NULL) {
        return ESP_GATT_BUSY;
    }
    // One command per ordinary write. Never execute a prepared-write fragment.
    if (param->write.is_prep) {
        return ESP_GATT_REQ_NOT_SUPPORTED;
    }
    if (param->write.offset != 0) {
        return ESP_GATT_INVALID_OFFSET;
    }
    if (param->write.value == NULL) {
        return ESP_GATT_INVALID_ATTR_LEN;
    }
    if (param->write.handle == s_result_cccd_handle) {
        if (param->write.len != 2) {
            return ESP_GATT_INVALID_ATTR_LEN;
        }
        const uint16_t cccd = param->write.value[0] | ((uint16_t)param->write.value[1] << 8);
        if (cccd != 0x0000 && cccd != 0x0001) {
            return ESP_GATT_CCC_CFG_ERR;
        }
        portENTER_CRITICAL(&s_lock);
        s_state.subscribed = cccd == 0x0001;
        portEXIT_CRITICAL(&s_lock);
        return ESP_GATT_OK;
    }
    if (param->write.len == 0 || param->write.len > SB_CTL_MAX_WRITE_LEN) {
        return ESP_GATT_INVALID_ATTR_LEN;
    }
    control_command_t command = {.session = state.session, .len = (uint8_t)param->write.len};
    memcpy(command.data, param->write.value, command.len);
    return xQueueSend(s_queue, &command, 0) == pdTRUE ? ESP_GATT_OK : ESP_GATT_NO_RESOURCES;
}

static void control_read(esp_gatt_if_t gatts_if, const esp_ble_gatts_cb_param_t *param)
{
    const control_state_t state = control_snapshot();
    esp_gatt_rsp_t rsp = {0};
    esp_gatt_status_t status = ESP_GATT_OK;
    rsp.attr_value.handle = param->read.handle;
    rsp.attr_value.offset = param->read.offset;
    const size_t len = param->read.handle == s_result_cccd_handle ? 2u : state.result_len;
    const uint8_t cccd[2] = {state.subscribed ? 1u : 0u, 0u};
    const uint8_t *value = param->read.handle == s_result_cccd_handle ? cccd : state.result;
    if (!state.connected || state.conn_id != param->read.conn_id) {
        status = ESP_GATT_BUSY;
    } else if (param->read.offset > len) {
        status = ESP_GATT_INVALID_OFFSET;
    } else {
        rsp.attr_value.len = len - param->read.offset;
        memcpy(rsp.attr_value.value, value + param->read.offset, rsp.attr_value.len);
    }
    if (param->read.need_rsp) {
        (void)esp_ble_gatts_send_response(gatts_if, param->read.conn_id,
                                         param->read.trans_id, status, &rsp);
    }
}

void sb_ble_control_on_event(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                             const esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_CONNECT_EVT: {
        const TickType_t now = xTaskGetTickCount();
        portENTER_CRITICAL(&s_lock);
        s_last_notify = now;   // first heartbeat ~1 s after connecting
        s_state.session++;
        s_state.connected = true;
        s_state.subscribed = false;
        s_state.congested = false;
        s_state.protocol = SB_BUS_NONE;
        s_state.conn_id = param->connect.conn_id;
        s_state.gatts_if = gatts_if;
        s_state.protocol_received = false;
        s_state.result_len = 0;
        portEXIT_CRITICAL(&s_lock);
        break;
    }
    case ESP_GATTS_DISCONNECT_EVT:
        portENTER_CRITICAL(&s_lock);
        if (s_state.conn_id == param->disconnect.conn_id) {
            s_state.connected = false;
            s_state.subscribed = false;
            s_state.protocol = SB_BUS_NONE;
            s_state.session++;
            s_state.protocol_received = false;
            s_state.result_len = 0;
        }
        portEXIT_CRITICAL(&s_lock);
        // Old in-flight work is also checked against the session before execution
        // and result delivery. Never reset a queue belonging to a new connection.
        if (s_queue != NULL && !control_snapshot().connected) {
            (void)xQueueReset(s_queue);
        }
        break;
    case ESP_GATTS_CONGEST_EVT:
        portENTER_CRITICAL(&s_lock);
        if (s_state.conn_id == param->congest.conn_id) {
            s_state.congested = param->congest.congested;
        }
        portEXIT_CRITICAL(&s_lock);
        break;
    case ESP_GATTS_WRITE_EVT:
        if (param->write.handle == s_command_handle ||
            param->write.handle == s_result_cccd_handle) {
            const esp_gatt_status_t status = control_write(param);
            if (param->write.need_rsp) {
                (void)esp_ble_gatts_send_response(gatts_if, param->write.conn_id,
                                                 param->write.trans_id, status, NULL);
            }
            if (status != ESP_GATT_OK) {
                ESP_LOGW(TAG, "write rejected: handle=%u len=%u status=0x%02x",
                         param->write.handle, param->write.len, status);
            }
        }
        break;
    case ESP_GATTS_READ_EVT:
        if (param->read.handle == s_result_handle || param->read.handle == s_result_cccd_handle) {
            control_read(gatts_if, param);
        }
        break;
    case ESP_GATTS_EXEC_WRITE_EVT:
        (void)esp_ble_gatts_send_response(gatts_if, param->exec_write.conn_id,
                                         param->exec_write.trans_id, ESP_GATT_REQ_NOT_SUPPORTED, NULL);
        break;
    default:
        break;
    }
}
