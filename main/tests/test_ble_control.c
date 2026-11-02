// Run the production BLE handlers/worker and the protocol v3 config-block SPI sender
// with deterministic FreeRTOS/driver substitutes. Hardware timing and radio delivery
// need a board.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stubs/test_platform.h"
#include "../signalbench_ble_control.c"
#include "../signalbench_ble_control_proto.c"
#include "../fpga_spi_live/signalbench_fpga_spi_control.c"
#include "../fpga_spi_live/signalbench_fpga_cfg.c"
#include "../fpga_spi_live/signalbench_fpga_link.c"
#include "../signalbench_wire_format.h"

typedef struct { size_t count, capacity, size; uint8_t items[8][32]; } mock_queue_t;
static bool fail_queue, fail_task, mutex_busy, locked;
static unsigned spi_calls, notify_calls, response_calls, select_calls;
static unsigned unavailable_polls, fail_notifies;
static uint16_t sendable = 2;
static TickType_t ticks;
static esp_err_t spi_error;
static esp_gatt_status_t response_status;
static esp_gatt_rsp_t last_response;
static spi_transaction_t last_transfer;
static uint8_t last_notification[SB_CTL_MAX_REPLY_LEN];
static size_t last_notification_len;
static bool stream_enabled = true;
static unsigned poweroff_calls;
static void (*delay_hook)(void);
static int device_token, mutex_token;
static unsigned idle_calls;
static uint8_t idle_packet[SB_WIRE_HEADER_LEN];
static uint8_t dma_buf[16];           // stands in for the SPI task's DMA TX buffer
static uint8_t cfg_gen_next = 1;
#define DEVICE ((void *)&device_token)
#define MUTEX ((void *)&mutex_token)

QueueHandle_t xQueueCreate(UBaseType_t count, UBaseType_t size)
{
    assert(count <= 8 && size <= 32);
    if (fail_queue) return NULL;
    mock_queue_t *q = calloc(1, sizeof(*q));
    assert(q != NULL);
    q->capacity = count;
    q->size = size;
    return q;
}
BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t wait)
{
    mock_queue_t *q = queue;
    assert(wait == 0); // A BLE callback must never wait for the worker.
    if (q->count == q->capacity) return 0;
    memcpy(q->items[q->count++], item, q->size);
    return pdTRUE;
}
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait)
{
    mock_queue_t *q = queue;
    if (q->count == 0) { ticks += wait; return 0; }   // a real empty wait lets time pass
    memcpy(item, q->items[0], q->size);
    --q->count;
    memmove(q->items[0], q->items[1], q->count * sizeof(q->items[0]));
    return pdTRUE;
}
BaseType_t xQueueReset(QueueHandle_t queue) { ((mock_queue_t *)queue)->count = 0; return pdTRUE; }
void vQueueDelete(QueueHandle_t queue) { free(queue); }
BaseType_t xTaskCreate(void (*task)(void *), const char *name, uint32_t stack,
                       void *arg, UBaseType_t priority, void *handle)
{
    (void)task; (void)name; (void)stack; (void)arg; (void)priority; (void)handle;
    return fail_task ? 0 : pdPASS;
}
TickType_t xTaskGetTickCount(void) { return ticks; }
void vTaskDelay(TickType_t wait)
{
    assert(wait > 0);
    ticks += wait;
    if (delay_hook) { void (*hook)(void) = delay_hook; delay_hook = NULL; hook(); }
}
BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t wait)
{
    assert(mutex == MUTEX && wait == 10);
    if (mutex_busy) return 0;
    assert(!locked);
    locked = true;
    return pdTRUE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex)
{
    assert(mutex == MUTEX && locked);
    locked = false;
    return pdTRUE;
}
esp_err_t spi_device_transmit(spi_device_handle_t device, spi_transaction_t *transaction)
{
    assert(device == DEVICE && locked);
    ++spi_calls;
    last_transfer = *transaction;
    return spi_error;
}
uint16_t esp_ble_get_cur_sendable_packets_num(uint16_t conn_id)
{
    assert(conn_id == 7 && sb_ble_control_reply_pending());
    if (unavailable_polls) { --unavailable_polls; return 0; }
    return sendable;
}
esp_err_t esp_ble_gatts_send_indicate(esp_gatt_if_t gatts_if, uint16_t conn_id,
                                     uint16_t handle, uint16_t len, uint8_t *value,
                                     bool need_confirm)
{
    assert(gatts_if == 5 && conn_id == 7 && handle == 13 && len >= 3 && len <= SB_CTL_MAX_REPLY_LEN && !need_confirm);
    if (fail_notifies) { --fail_notifies; return ESP_FAIL; }
    ++notify_calls;
    memcpy(last_notification, value, len);
    last_notification_len = len;
    return ESP_OK;
}
esp_err_t esp_ble_gatts_send_response(esp_gatt_if_t gatts_if, uint16_t conn_id,
                                     uint32_t trans_id, esp_gatt_status_t status,
                                     esp_gatt_rsp_t *response)
{
    (void)gatts_if; (void)conn_id; (void)trans_id;
    ++response_calls;
    response_status = status;
    if (response) last_response = *response;
    return ESP_OK;
}
bool sb_bus_type_is_valid(sb_bus_type_t type) { return type >= SB_BUS_I2C && type < SB_BUS_COUNT; }

// Selecting a source sends one protocol v3 config block (0xC3) carrying the probe_mode
// for that transport: its own CS transaction, TX only, through the shared mutex.
static sb_ctl_status_t select_mode(void *ctx, uint8_t type)
{
    (void)ctx;
    ++select_calls;
    sb_fpga_cfg_t cfg = {.gen = cfg_gen_next, .div = {1250, 1250, 1250, 104}};
    (void)sb_fpga_cfg_probe_mode_for_transport(type, &cfg.probe_mode);
    uint8_t block[SB_CFG_BLOCK_LEN];
    assert(sb_fpga_cfg_encode(block, &cfg) == SB_CFG_BLOCK_LEN);
    const esp_err_t err = sb_fpga_spi_send_config(DEVICE, MUTEX, dma_buf, block);
    if (err == ESP_OK) cfg_gen_next = (uint8_t)(cfg_gen_next + 1u);
    return err == ESP_OK ? SB_CTL_ST_OK : err == ESP_ERR_NOT_SUPPORTED ? SB_CTL_ST_NOT_SUPPORTED : SB_CTL_ST_FAILED;
}
static sb_ctl_status_t set_probe_mode(void *ctx, uint8_t transport) { (void)ctx; (void)transport; return SB_CTL_ST_OK; }
static sb_ctl_status_t set_spi_cfg(void *ctx, uint8_t cfg) { (void)ctx; (void)cfg; return SB_CTL_ST_OK; }
static bool get_enabled(void *ctx) { (void)ctx; return stream_enabled; }
static void set_enabled(void *ctx, bool enabled) { (void)ctx; stream_enabled = enabled; }
static sb_ctl_status_t set_baud(void *ctx, uint8_t channel, uint32_t baud)
{ (void)ctx; (void)channel; (void)baud; return SB_CTL_ST_NOT_SUPPORTED; }
static uint32_t get_baud(void *ctx, uint8_t channel) { (void)ctx; (void)channel; return 9600; }
static sb_ctl_status_t board_status(void *ctx, sb_ctl_board_status_t *out)
{ (void)ctx; memset(out, 0, sizeof(*out)); out->battery_pct = 57; return SB_CTL_ST_OK; }
static sb_ctl_status_t poweroff_check(void *ctx, sb_ctl_poweroff_outcome_t *outcome)
{ (void)ctx; *outcome = SB_CTL_POWEROFF_LOOKS_OFF; return SB_CTL_ST_OK; }
static void poweroff(uint8_t outcome) { assert(outcome == SB_CTL_POWEROFF_LOOKS_OFF); ++poweroff_calls; }
static const sb_ctl_platform_t platform = {
    .select_source = select_mode, .get_stream_enabled = get_enabled, .set_stream_enabled = set_enabled,
    .set_probe_mode = set_probe_mode, .set_uart_baud = set_baud, .get_uart_baud = get_baud,
    .set_spi_cfg = set_spi_cfg, .get_board_status = board_status, .power_off_check = poweroff_check,
};
// main.c's heartbeat: protocol FF, len 0, through the send path's prepare step.
static void send_idle(void)
{
    ++idle_calls;
    assert(sb_wire_write_header(idle_packet, sizeof(idle_packet), SB_BUS_NONE, 0));
    const sb_wire_status_t status = {.battery_pct = 57, .fpga_errors = 0x80,
                                     .mcu_errors = SB_MCU_ERROR_GAUGE};
    assert(sb_wire_prepare_notification(idle_packet, sizeof(idle_packet), sb_ble_control_has_protocol(), &status));
}
static void connect_client(void)
{
    esp_ble_gatts_cb_param_t p = {0}; p.connect.conn_id = 7;
    sb_ble_control_on_event(ESP_GATTS_CONNECT_EVT, 5, &p);
}
static void disconnect_client(void)
{
    esp_ble_gatts_cb_param_t p = {0}; p.disconnect.conn_id = 7;
    sb_ble_control_on_event(ESP_GATTS_DISCONNECT_EVT, 5, &p);
}
static void reconnect_client(void) { disconnect_client(); connect_client(); }
static void subscribe_result(bool enable)
{
    uint8_t value[2] = {enable ? 1u : 0u, 0};
    esp_ble_gatts_cb_param_t p = {0};
    p.write.conn_id = 7; p.write.handle = 14; p.write.need_rsp = true;
    p.write.value = value; p.write.len = 2;
    sb_ble_control_on_event(ESP_GATTS_WRITE_EVT, 5, &p);
    assert(response_status == ESP_GATT_OK);
}
static esp_ble_gatts_cb_param_t command_write(uint8_t *value)
{
    esp_ble_gatts_cb_param_t p = {0};
    p.write.conn_id = 7; p.write.handle = 12; p.write.need_rsp = true;
    p.write.value = value; p.write.len = 1;
    return p;
}
static void write_event(esp_ble_gatts_cb_param_t *p)
{
    sb_ble_control_on_event(ESP_GATTS_WRITE_EVT, 5, p);
}
static void process_next(void)
{
    control_command_t command;
    assert(xQueueReceive(s_queue, &command, 0) == pdTRUE);
    control_execute(&command);
}
static void read_value(uint16_t handle, uint16_t offset)
{
    esp_ble_gatts_cb_param_t p = {0};
    p.read.conn_id = 7; p.read.handle = handle; p.read.offset = offset; p.read.need_rsp = true;
    sb_ble_control_on_event(ESP_GATTS_READ_EVT, 5, &p);
}

static void test_initialization(void)
{
    assert(sb_ble_control_get_protocol() == SB_BUS_NONE);
    assert(sb_ble_control_init(NULL, send_idle, poweroff) == ESP_ERR_INVALID_ARG);
    fail_queue = true;
    assert(sb_ble_control_init(&platform, send_idle, poweroff) == ESP_ERR_NO_MEM);
    fail_queue = false; fail_task = true;
    assert(sb_ble_control_init(&platform, send_idle, poweroff) == ESP_ERR_NO_MEM && s_queue == NULL);
    fail_task = false;
    assert(sb_ble_control_init(&platform, send_idle, poweroff) == ESP_OK);
    assert(sb_ble_control_init(&platform, send_idle, poweroff) == ESP_ERR_INVALID_STATE);
    sb_ble_control_set_handles(12, 13, 14);
    connect_client();
    assert(sb_ble_control_get_protocol() == SB_BUS_NONE);
    control_poll();
    // Seven-byte v3 header: seq 0 (stamped later by the send path), 57 %, FPGA 80,
    // MCU FF (no protocol), protocol FF, len 0.
    const uint8_t golden_idle[] = {0x00, 0x00, 0x39, 0x80, 0xFF, 0xFF, 0x00};
    assert(idle_calls == 1 && memcmp(idle_packet, golden_idle, sizeof(golden_idle)) == 0);
    read_value(13, 0);
    assert(last_response.attr_value.len == 0 && !sb_ble_control_has_protocol());
}
static void test_modes_and_copy(void)
{
    subscribe_result(true);
    const uint8_t golden_modes[] = {0x00, 0x01, 0x02, 0x03, 0x04};
    for (size_t i = 0; i < sizeof(golden_modes); ++i) {
        uint8_t value = golden_modes[i];
        esp_ble_gatts_cb_param_t p = command_write(&value);
        const unsigned before = select_calls;
        write_event(&p);
        assert(response_status == ESP_GATT_OK && select_calls == before);
        value = 0xFF; // The BLE stack reuses its buffer immediately after callback.
        process_next();
        // 14-byte 0xC3 block, TX only, from the DMA buffer; probe_mode per contract 5.
        static const uint8_t probe_of[5] = {3, 2, 1, 0, 0};   // I2C, SPI, DIO, CAN (unchanged), UART
        assert(select_calls == before + 1 && last_transfer.flags == SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL &&
               last_transfer.length == 14u * 8u && last_transfer.rxlength == 0 &&
               last_transfer.rx_buffer == NULL && last_transfer.tx_buffer == dma_buf &&
               dma_buf[0] == 0xC3 && dma_buf[1] == (uint8_t)(cfg_gen_next - 1u) &&
               dma_buf[2] == probe_of[golden_modes[i]] && !locked);
        const uint16_t crc = sb_fpga_link_crc16(dma_buf, 12);
        assert(dma_buf[12] == (uint8_t)(crc >> 8) && dma_buf[13] == (uint8_t)crc);
        assert(last_notification_len == 3 && last_notification[0] == 0x82 && last_notification[1] == 0 && last_notification[2] == SB_CTL_ST_OK);
        assert(sb_ble_control_get_protocol() == (sb_bus_type_t)golden_modes[i]);
        // Heartbeat after a selection too (contract 4, clarified 2026-11-01): protocol FF,
        // len 0, MCU err = the real bits (GAUGE here), no longer the FF sentinel.
        const unsigned previous_idle = idle_calls;
        control_poll();
        const uint8_t golden_selected_hb[] = {0x00, 0x00, 0x39, 0x80, SB_MCU_ERROR_GAUGE, 0xFF, 0x00};
        assert(idle_calls == previous_idle + 1 &&
               memcmp(idle_packet, golden_selected_hb, sizeof(golden_selected_hb)) == 0);
        assert(!sb_ble_control_reply_pending());
    }
    // The data characteristic is no longer a second control endpoint.
    uint8_t can = 0x03;
    esp_ble_gatts_cb_param_t p = command_write(&can); p.write.handle = 11;
    const unsigned before = response_calls;
    write_event(&p);
    assert(response_calls == before && ((mock_queue_t *)s_queue)->count == 0);
}
static void test_invalid_writes(void)
{
    uint8_t value[2] = {3, 0};
    esp_ble_gatts_cb_param_t p = command_write(value);
    const unsigned before = select_calls;
    p.write.len = 0; write_event(&p); assert(response_status == ESP_GATT_INVALID_ATTR_LEN);
    p.write.len = 21; write_event(&p); assert(response_status == ESP_GATT_INVALID_ATTR_LEN);
    p.write.len = 1; p.write.value = NULL; write_event(&p); assert(response_status == ESP_GATT_INVALID_ATTR_LEN);
    p.write.value = value; value[0] = '3'; write_event(&p); assert(response_status == ESP_GATT_OK); process_next();
    value[0] = 3; p.write.offset = 1; write_event(&p); assert(response_status == ESP_GATT_INVALID_OFFSET);
    p.write.offset = 0; p.write.is_prep = true; write_event(&p); assert(response_status == ESP_GATT_REQ_NOT_SUPPORTED);
    p.write.is_prep = false; p.write.conn_id = 8; write_event(&p); assert(response_status == ESP_GATT_BUSY);
    p.write.conn_id = 7; p.write.handle = 14; p.write.len = 2; value[0] = 2;
    write_event(&p); assert(response_status == ESP_GATT_CCC_CFG_ERR);
    assert(select_calls == before && ((mock_queue_t *)s_queue)->count == 0);
}
static void test_queue_and_sessions(void)
{
    uint8_t value = 3;
    esp_ble_gatts_cb_param_t p = command_write(&value);
    for (unsigned i = 0; i < SB_CONTROL_QUEUE_DEPTH; ++i) { write_event(&p); assert(response_status == ESP_GATT_OK); }
    write_event(&p); assert(response_status == ESP_GATT_NO_RESOURCES);
    control_command_t in_flight;
    assert(xQueueReceive(s_queue, &in_flight, 0) == pdTRUE);
    const unsigned before = select_calls;
    reconnect_client();
    assert(sb_ble_control_get_protocol() == SB_BUS_NONE);
    assert(((mock_queue_t *)s_queue)->count == 0);
    control_execute(&in_flight);
    assert(select_calls == before && sb_ble_control_get_protocol() == SB_BUS_NONE);
    read_value(13, 0); assert(last_response.attr_value.len == 0);
    read_value(14, 0); assert(last_response.attr_value.value[0] == 0);
}
static void test_results_and_retry(void)
{
    uint8_t value = 4;
    esp_ble_gatts_cb_param_t p = command_write(&value);
    subscribe_result(true);
    const unsigned before = notify_calls;
    unavailable_polls = 2; fail_notifies = 1;
    write_event(&p); process_next();
    assert(notify_calls == before + 1 && ticks >= 3);
    read_value(13, 2); assert(last_response.attr_value.len == 1 && last_response.attr_value.value[0] == SB_CTL_ST_OK);
    read_value(13, 3); assert(response_status == ESP_GATT_OK && last_response.attr_value.len == 0);
    read_value(13, 4); assert(response_status == ESP_GATT_INVALID_OFFSET);
    spi_error = ESP_ERR_NOT_SUPPORTED;
    write_event(&p); process_next(); assert(last_notification[2] == SB_CTL_ST_NOT_SUPPORTED && !locked);
    spi_error = ESP_FAIL;
    write_event(&p); process_next(); assert(last_notification[2] == SB_CTL_ST_FAILED && !locked);
    spi_error = ESP_OK;
    mutex_busy = true;
    const unsigned before_spi = spi_calls;
    write_event(&p); process_next();
    assert(spi_calls == before_spi && last_notification[2] == SB_CTL_ST_FAILED);
    mutex_busy = false;

    // Congestion is bounded; clients can still read the result after timeout.
    sendable = 0;
    const TickType_t started = ticks;
    write_event(&p); process_next();
    assert(ticks - started == 200 && !sb_ble_control_reply_pending());
    read_value(13, 0); assert(last_response.attr_value.value[0] == 0x82 && last_response.attr_value.value[2] == SB_CTL_ST_OK);
    // A reconnect while a result is waiting must discard that old result.
    delay_hook = reconnect_client;
    const unsigned before_reconnect = notify_calls;
    write_event(&p); process_next();
    assert(notify_calls == before_reconnect && !sb_ble_control_reply_pending());
    read_value(13, 0); assert(last_response.attr_value.len == 0);
    sendable = 2;
}
static void test_spi_guards(void)
{
    const unsigned before = spi_calls;
    uint8_t block[SB_CFG_BLOCK_LEN] = {0xC3};
    uint8_t bad[SB_CFG_BLOCK_LEN] = {0x5C};
    assert(sb_fpga_spi_send_config(DEVICE, MUTEX, dma_buf, NULL) == ESP_ERR_INVALID_ARG);
    assert(sb_fpga_spi_send_config(DEVICE, MUTEX, dma_buf, bad) == ESP_ERR_INVALID_ARG);
    assert(sb_fpga_spi_send_config(NULL, MUTEX, dma_buf, block) == ESP_ERR_INVALID_STATE);
    assert(sb_fpga_spi_send_config(DEVICE, NULL, dma_buf, block) == ESP_ERR_INVALID_STATE);
    assert(sb_fpga_spi_send_config(DEVICE, MUTEX, NULL, block) == ESP_ERR_INVALID_STATE);
    assert(spi_calls == before && !locked);
}
static void test_unselected_failures_and_payload(void)
{
    reconnect_client();
    uint8_t value = 0xFF;
    esp_ble_gatts_cb_param_t p = command_write(&value);
    write_event(&p);
    assert(response_status == ESP_GATT_OK && sb_ble_control_get_protocol() == SB_BUS_NONE);
    process_next(); // Unknown legacy byte is ignored by the one protocol parser.
    value = 3;
    spi_error = ESP_FAIL;
    write_event(&p); process_next();
    assert(sb_ble_control_get_protocol() == SB_BUS_NONE);
    const unsigned previous_idle = idle_calls;
    control_poll(); assert(idle_calls == previous_idle + 1);
    spi_error = ESP_OK;
    write_event(&p); process_next();
    assert(sb_ble_control_get_protocol() == SB_BUS_CAN);

    uint8_t with_payload[9] = {0xAA, 0xBB, 0x39, 0x00, 0xFF, 0xFF, 0x02, 0x22, 0x00};
    const sb_wire_status_t status = {.battery_pct = 57};
    assert(sb_wire_write_header(with_payload, sizeof(with_payload), SB_BUS_NONE, 0));
    assert(sb_wire_apply_status(with_payload, sizeof(with_payload), &status));
    const uint8_t golden_payload[] = {0x00, 0x00, 0x39, 0x00, 0xFF, 0xFF, 0x02, 0x22, 0x00};
    assert(memcmp(with_payload, golden_payload, sizeof(golden_payload)) == 0);
    with_payload[SB_WIRE_LENGTH_OFFSET]++;
    assert(!sb_wire_apply_status(with_payload, sizeof(with_payload), &status));
    disconnect_client();
    assert(sb_ble_control_get_protocol() == SB_BUS_NONE);
    const unsigned disconnected_idle = idle_calls;
    control_poll(); assert(idle_calls == disconnected_idle);
}
static void test_framed_commands_and_filter(void)
{
    reconnect_client(); subscribe_result(true);
    uint8_t command[] = {SB_CTL_OP_SET_MODE, 17, SB_BUS_CAN};
    esp_ble_gatts_cb_param_t p = command_write(command); p.write.len = sizeof(command);
    write_event(&p); process_next();
    const uint8_t reply[] = {0x82, 17, 0};
    assert(last_notification_len == sizeof(reply) && memcmp(last_notification, reply, sizeof(reply)) == 0);
    const uint8_t can[] = {0,0,57,0,0,3,2,0,0};
    const uint8_t uart[] = {1,0,57,0,0,4,2,0,0};
    assert(sb_ble_control_forward_allowed(can, sizeof(can)));
    assert(!sb_ble_control_forward_allowed(uart, sizeof(uart)));
    assert(sb_ble_control_transport_forwarded(3) && !sb_ble_control_transport_forwarded(2));
    assert(sb_ble_control_has_protocol());
    uint8_t failed[] = {SB_CTL_OP_SET_MODE, 22, SB_BUS_UART};
    p.write.value = failed; spi_error = ESP_FAIL; write_event(&p); process_next(); spi_error = ESP_OK;
    assert(last_notification[2] == SB_CTL_ST_FAILED && sb_ble_control_get_protocol() == SB_BUS_CAN);
    assert(sb_ble_control_forward_allowed(can, sizeof(can)) && !sb_ble_control_forward_allowed(uart, sizeof(uart)));
    uint8_t pause[] = {SB_CTL_OP_STREAM_ENABLE, 18, 0};
    p.write.value = pause; write_event(&p); process_next();
    assert(!stream_enabled && last_notification[0] == 0x83 && last_notification[1] == 18);
    reconnect_client();
    assert(!stream_enabled && !sb_ble_control_has_protocol());
    assert(sb_ble_control_forward_allowed(uart, sizeof(uart)));
    subscribe_result(true);
    uint8_t info[] = {SB_CTL_OP_GET_INFO, 19};
    p.write.value = info; p.write.len = sizeof(info); write_event(&p); process_next();
    assert(last_notification_len == 11 && last_notification[0] == 0x81 && last_notification[6] == 0xFF);
    s_platform.records_build = true;
    uint8_t all[] = {SB_CTL_OP_SET_MODE, 20, 0xFF};
    p.write.value = all; p.write.len = sizeof(all); write_event(&p); process_next();
    assert(last_notification[2] == 0 && sb_ble_control_has_protocol());
    assert(sb_ble_control_forward_allowed(can, sizeof(can)) && sb_ble_control_forward_allowed(uart, sizeof(uart)));
    s_platform.records_build = false;
    uint8_t off[] = {SB_CTL_OP_POWER_OFF, 21, 0xA5};
    p.write.value = off; write_event(&p); process_next();
    assert(last_notification[0] == 0x87 && last_notification[1] == 21 && poweroff_calls == 1);
    delay_hook = reconnect_client; // Disconnect during the post-reply power-off delay.
    write_event(&p); process_next();
    assert(poweroff_calls == 1 && !sb_ble_control_has_protocol());
}

// Heartbeat timing: only after ~1 s with no notification on the data characteristic,
// selected or not; every accepted notification restarts the period.
static void test_heartbeat_timing(void)
{
    reconnect_client();
    const TickType_t hb = CONTROL_HEARTBEAT_TICKS;
    // First heartbeat ~1 s after connecting.
    unsigned before = idle_calls;
    TickType_t t0 = ticks;
    control_poll();
    assert(idle_calls == before + 1 && ticks - t0 == hb);
    // Data flowing every 0.5 s: no heartbeat.
    before = idle_calls;
    for (int i = 0; i < 6; i++) {
        ticks += hb / 2;
        sb_ble_control_note_notification_sent();
        control_heartbeat_if_due();
    }
    assert(idle_calls == before);
    // The wait is what remains of the period, then exactly one heartbeat.
    ticks += hb / 4;
    assert(control_heartbeat_wait() == hb - hb / 4);
    control_poll();
    assert(idle_calls == before + 1);
    // With a protocol selected the same rule holds.
    uint8_t mode = SB_BUS_UART;
    esp_ble_gatts_cb_param_t p = command_write(&mode);
    write_event(&p); process_next();
    assert(sb_ble_control_has_protocol());
    sb_ble_control_note_notification_sent();
    before = idle_calls;
    ticks += hb - 1;
    control_heartbeat_if_due();
    assert(idle_calls == before);
    ticks += 1;
    control_heartbeat_if_due();
    assert(idle_calls == before + 1 && idle_packet[4] == SB_MCU_ERROR_GAUGE && idle_packet[5] == 0xFF);
    // Disconnected: never.
    disconnect_client();
    before = idle_calls;
    ticks += 10 * hb;
    control_heartbeat_if_due();
    assert(idle_calls == before && control_heartbeat_wait() == CONTROL_IDLE_TICKS);
}

int main(void)
{
    test_initialization(); puts("PASS initialization and allocation failures");
    test_modes_and_copy(); puts("PASS all five selectors, copied writes, one command channel, compatibility SET_MODE, exact 0xC3 config transaction");
    test_invalid_writes(); puts("PASS invalid payloads, offsets, prepared writes, CCCD, connection checks");
    test_queue_and_sessions(); puts("PASS queue backpressure and stale-session cancellation");
    test_results_and_retry(); puts("PASS results, retry, timeout, disconnect, mutex and SPI failure handling");
    test_spi_guards(); puts("PASS SPI argument guards");
    test_unselected_failures_and_payload(); puts("PASS FF defaults with empty or populated values, protocol selection and reconnect/failure handling");
    test_framed_commands_and_filter(); puts("PASS PR #3 framed commands, request IDs, filtering, pause persistence and ALL mode");
    test_heartbeat_timing(); puts("PASS heartbeat after ~1 s without a notification, selected or not; MCU err FF only unselected");
    vQueueDelete(s_queue);
    return 0;
}
