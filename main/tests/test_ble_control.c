// Run the production BLE handlers/worker and SPI sender with deterministic
// FreeRTOS/driver substitutes. Hardware timing and radio delivery need a board.
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stubs/test_platform.h"
#include "../signalbench_ble_control.c"
#include "../fpga_spi_live/signalbench_fpga_spi_control.c"
#include "../signalbench_wire_format.h"

typedef struct { size_t count, capacity, size; uint8_t items[8][16]; } mock_queue_t;
static bool fail_queue, fail_task, mutex_busy, locked;
static unsigned spi_calls, notify_calls, response_calls, select_calls;
static unsigned unavailable_polls, fail_notifies;
static uint16_t sendable = 2;
static TickType_t ticks;
static esp_err_t spi_error;
static esp_gatt_status_t response_status;
static esp_gatt_rsp_t last_response;
static spi_transaction_t last_transfer;
static uint8_t last_notification[2];
static void (*delay_hook)(void);
static int device_token, mutex_token;
static unsigned idle_calls;
static uint8_t idle_packet[SB_WIRE_HEADER_LEN];
#define DEVICE ((void *)&device_token)
#define MUTEX ((void *)&mutex_token)

QueueHandle_t xQueueCreate(UBaseType_t count, UBaseType_t size)
{
    assert(count <= 8 && size <= 16);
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
    (void)wait;
    mock_queue_t *q = queue;
    if (q->count == 0) return 0;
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
    assert(gatts_if == 5 && conn_id == 7 && handle == 13 && len == 2 && !need_confirm);
    if (fail_notifies) { --fail_notifies; return ESP_FAIL; }
    ++notify_calls;
    memcpy(last_notification, value, 2);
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

static esp_err_t select_mode(sb_bus_type_t type)
{
    ++select_calls;
    return sb_fpga_spi_send_mode(DEVICE, MUTEX, type);
}
static void send_idle(void)
{
    ++idle_calls;
    assert(sb_wire_write_header(idle_packet, sizeof(idle_packet),
                                (uint8_t)sb_ble_control_get_protocol(), 0, 0));
    const sb_wire_status_t status = {.battery_pct = 57, .fpga_errors = 0x80,
                                     .mcu_errors = SB_MCU_ERROR_GAUGE};
    assert(sb_wire_apply_status(idle_packet, sizeof(idle_packet), &status));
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
    assert(sb_ble_control_init(NULL, send_idle) == ESP_ERR_INVALID_ARG);
    fail_queue = true;
    assert(sb_ble_control_init(select_mode, send_idle) == ESP_ERR_NO_MEM);
    fail_queue = false; fail_task = true;
    assert(sb_ble_control_init(select_mode, send_idle) == ESP_ERR_NO_MEM && s_queue == NULL);
    fail_task = false;
    assert(sb_ble_control_init(select_mode, send_idle) == ESP_OK);
    assert(sb_ble_control_init(select_mode, send_idle) == ESP_ERR_INVALID_STATE);
    sb_ble_control_set_handles(12, 11, 13, 14);
    connect_client();
    assert(sb_ble_control_get_protocol() == SB_BUS_NONE);
    control_poll();
    const uint8_t golden_idle[] = {0x39, 0x80, 0xFF, 0xFF, 0x00};
    assert(idle_calls == 1 && memcmp(idle_packet, golden_idle, sizeof(golden_idle)) == 0);
    read_value(13, 0);
    assert(last_response.attr_value.len == 2 && last_response.attr_value.value[0] == 0xFF &&
           last_response.attr_value.value[1] == 0xFF);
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
        assert(select_calls == before + 1 && last_transfer.flags == SPI_TRANS_USE_TXDATA &&
               last_transfer.length == 8 && last_transfer.rxlength == 0 &&
               last_transfer.rx_buffer == NULL && last_transfer.tx_data[0] == golden_modes[i] && !locked);
        assert(last_notification[0] == golden_modes[i] && last_notification[1] == SB_CONTROL_OK);
        assert(sb_ble_control_get_protocol() == (sb_bus_type_t)golden_modes[i]);
        const unsigned previous_idle = idle_calls;
        control_poll();
        assert(idle_calls == previous_idle); // No empty defaults after a valid selection.
        assert(!sb_ble_control_reply_pending());
    }
    // Apps that already write to the original telemetry UUID are supported too.
    uint8_t can = 0x03;
    esp_ble_gatts_cb_param_t p = command_write(&can); p.write.handle = 11; p.write.need_rsp = false;
    const unsigned before = response_calls;
    write_event(&p); process_next();
    assert(response_calls == before && last_transfer.tx_data[0] == 0x03);
}
static void test_invalid_writes(void)
{
    uint8_t value[2] = {3, 0};
    esp_ble_gatts_cb_param_t p = command_write(value);
    const unsigned before = select_calls;
    p.write.len = 0; write_event(&p); assert(response_status == ESP_GATT_INVALID_ATTR_LEN);
    p.write.len = 2; write_event(&p); assert(response_status == ESP_GATT_INVALID_ATTR_LEN);
    p.write.len = 1; p.write.value = NULL; write_event(&p); assert(response_status == ESP_GATT_INVALID_ATTR_LEN);
    p.write.value = value; value[0] = '3'; write_event(&p); assert(response_status == ESP_GATT_OUT_OF_RANGE);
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
    read_value(13, 0); assert(last_response.attr_value.value[0] == 0xFF);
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
    read_value(13, 1); assert(last_response.attr_value.len == 1 && last_response.attr_value.value[0] == SB_CONTROL_OK);
    read_value(13, 2); assert(response_status == ESP_GATT_OK && last_response.attr_value.len == 0);
    read_value(13, 3); assert(response_status == ESP_GATT_INVALID_OFFSET);
    read_value(11, 0); assert(response_status == ESP_GATT_OK && last_response.attr_value.len == 0);
    spi_error = ESP_ERR_NOT_SUPPORTED;
    write_event(&p); process_next(); assert(last_notification[1] == SB_CONTROL_NOT_SUPPORTED && !locked);
    spi_error = ESP_FAIL;
    write_event(&p); process_next(); assert(last_notification[1] == SB_CONTROL_FAILED && !locked);
    spi_error = ESP_OK;
    mutex_busy = true;
    const unsigned before_spi = spi_calls;
    write_event(&p); process_next();
    assert(spi_calls == before_spi && last_notification[1] == SB_CONTROL_FAILED);
    mutex_busy = false;

    // Congestion is bounded; clients can still read the result after timeout.
    sendable = 0;
    const TickType_t started = ticks;
    write_event(&p); process_next();
    assert(ticks - started == 200 && !sb_ble_control_reply_pending());
    read_value(13, 0); assert(last_response.attr_value.value[0] == 4 && last_response.attr_value.value[1] == SB_CONTROL_OK);
    // A reconnect while a result is waiting must discard that old result.
    delay_hook = reconnect_client;
    const unsigned before_reconnect = notify_calls;
    write_event(&p); process_next();
    assert(notify_calls == before_reconnect && !sb_ble_control_reply_pending());
    read_value(13, 0); assert(last_response.attr_value.value[0] == 0xFF);
    sendable = 2;
}
static void test_spi_guards(void)
{
    const unsigned before = spi_calls;
    assert(sb_fpga_spi_send_mode(DEVICE, MUTEX, (sb_bus_type_t)0xFF) == ESP_ERR_INVALID_ARG);
    assert(sb_fpga_spi_send_mode(NULL, MUTEX, SB_BUS_CAN) == ESP_ERR_INVALID_STATE);
    assert(sb_fpga_spi_send_mode(DEVICE, NULL, SB_BUS_CAN) == ESP_ERR_INVALID_STATE);
    assert(spi_calls == before && !locked);
}
static void test_unselected_failures_and_payload(void)
{
    reconnect_client();
    uint8_t value = 0xFF;
    esp_ble_gatts_cb_param_t p = command_write(&value);
    write_event(&p);
    assert(response_status == ESP_GATT_OUT_OF_RANGE && sb_ble_control_get_protocol() == SB_BUS_NONE);
    value = 3;
    spi_error = ESP_FAIL;
    write_event(&p); process_next();
    assert(sb_ble_control_get_protocol() == SB_BUS_NONE);
    const unsigned previous_idle = idle_calls;
    control_poll(); assert(idle_calls == previous_idle + 1);
    spi_error = ESP_OK;
    write_event(&p); process_next();
    assert(sb_ble_control_get_protocol() == SB_BUS_CAN);

    uint8_t with_payload[7] = {0x39, 0x00, 0xFF, 0xFF, 0x02, 0x22, 0x00};
    const sb_wire_status_t status = {.battery_pct = 57};
    assert(sb_wire_write_header(with_payload, sizeof(with_payload), SB_BUS_NONE, 0, 0));
    assert(sb_wire_apply_status(with_payload, sizeof(with_payload), &status));
    const uint8_t golden_payload[] = {0x39, 0x00, 0xFF, 0xFF, 0x02, 0x22, 0x00};
    assert(memcmp(with_payload, golden_payload, sizeof(golden_payload)) == 0);
    with_payload[4]++;
    assert(!sb_wire_apply_status(with_payload, sizeof(with_payload), &status));
    disconnect_client();
    assert(sb_ble_control_get_protocol() == SB_BUS_NONE);
    const unsigned disconnected_idle = idle_calls;
    control_poll(); assert(idle_calls == disconnected_idle);
}
int main(void)
{
    test_initialization(); puts("PASS initialization and allocation failures");
    test_modes_and_copy(); puts("PASS all five selectors, copied writes, legacy UUID, exact MOSI transaction");
    test_invalid_writes(); puts("PASS invalid payloads, offsets, prepared writes, CCCD, connection checks");
    test_queue_and_sessions(); puts("PASS queue backpressure and stale-session cancellation");
    test_results_and_retry(); puts("PASS results, retry, timeout, disconnect, mutex and SPI failure handling");
    test_spi_guards(); puts("PASS SPI argument guards");
    test_unselected_failures_and_payload(); puts("PASS FF defaults with empty or populated values, protocol selection and reconnect/failure handling");
    vQueueDelete(s_queue);
    return 0;
}
