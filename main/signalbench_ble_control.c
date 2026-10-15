/*
 * signalbench_ble_control.c - ESP-IDF glue for the BLE control channel (protocol v1).
 *
 * Spec: docs/BLE_CONTROL_PROTOCOL.md. Firmware notes: docs/BLE_CONTROL_FIRMWARE.md.
 *
 * Shared state and its protection
 *   s_queue     : FreeRTOS queue, BT task -> ble_ctl_task (copy of each write).
 *   s_filter    : atomic byte. Written by ble_ctl_task (SET_MODE) and the BT task (reset
 *                 on connect); read by every stream task in the BLE send path.
 *   s_conn_gen  : atomic counter, bumped on connect and disconnect. A queued write from an
 *                 older connection is dropped instead of executed; it is re-checked after
 *                 dispatch (no reply to a new link) and around the SET_MODE filter store.
 *   s_io        : written once in sb_ble_control_init() before the task exists.
 *
 * Memory: queue storage 4 x 28 B + StaticQueue_t, task stack 3072 B + StaticTask_t, all
 * static (.bss). No heap, no runtime allocation.
 * Stack (ble_ctl_task, 3072 B): dispatch frame ~100 B, sbb snapshot ~72 B, ESP_LOG
 *   formatting ~1 KB, esp_ble_gatts_send_indicate (posts a BTC message) < 512 B.
 *   High-water mark logged at debug level after each command. [HARDWARE-VERIFY]
 */
#include "signalbench_ble_control.h"

#include <stdatomic.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "sbb.h"
#include "signalbench_ble_control_proto.h"
#include "signalbench_stream_manager.h"
#include "signalbench_stream_types.h"

#ifndef CONFIG_SIGNALBENCH_SPI_LIVE_FPGA
#define CONFIG_SIGNALBENCH_SPI_LIVE_FPGA 0
#endif
#ifndef CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
#define CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS 0
#endif

// Sniffer-records build: CAN/UART/DIO come from the FPGA over the SPI driver, so SET_MODE
// is a BLE forwarding filter and never a stream-source switch.
#define SB_BLE_CTL_RECORDS_BUILD (CONFIG_SIGNALBENCH_SPI_LIVE_FPGA && CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS)

#if SB_BLE_CTL_RECORDS_BUILD
#ifndef CONFIG_SIGNALBENCH_FPGA_UART0_BAUD
#define CONFIG_SIGNALBENCH_FPGA_UART0_BAUD 9600
#endif
#ifndef CONFIG_SIGNALBENCH_FPGA_UART1_BAUD
#define CONFIG_SIGNALBENCH_FPGA_UART1_BAUD 9600
#endif
#ifndef CONFIG_SIGNALBENCH_FPGA_UART2_BAUD
#define CONFIG_SIGNALBENCH_FPGA_UART2_BAUD 9600
#endif
#ifndef CONFIG_SIGNALBENCH_FPGA_UART3_BAUD
#define CONFIG_SIGNALBENCH_FPGA_UART3_BAUD 115200
#endif
#endif

// Set to 1 together with a working sb_fpga_uart_set_baud_hook() (GET_INFO capability bit2).
#define SB_BLE_CTL_BAUD_RUNTIME_SUPPORTED 0
// GET_INFO firmware build id. 0 = unknown (no build numbering scheme exists yet).
#define SB_BLE_CTL_FW_BUILD_ID            0u

#define SB_BLE_CTL_QUEUE_DEPTH      4u
#define SB_BLE_CTL_TASK_STACK       3072u
#define SB_BLE_CTL_TASK_PRIO        2u      // low: same as sbb_task, below the stream tasks (4..5)
#define SB_BLE_CTL_POWEROFF_DELAY_MS 300u   // reply first, then act (spec section 4 POWER_OFF)
#define SB_BLE_CTL_REPLY_RETRIES    10u     // x 20 ms while the stack has no free buffer
#define SB_BLE_CTL_REPLY_RETRY_MS   20u

static const char *TAG = "SB_BLE_CTL";

typedef struct {
    uint32_t conn_gen;
    uint8_t  len;
    uint8_t  data[SB_CTL_MAX_WRITE_LEN];
} sb_ble_ctl_item_t;

static StaticQueue_t s_queue_ctrl;
static uint8_t s_queue_storage[SB_BLE_CTL_QUEUE_DEPTH * sizeof(sb_ble_ctl_item_t)];
static QueueHandle_t s_queue;
static StaticTask_t s_task_tcb;
static StackType_t s_task_stack[SB_BLE_CTL_TASK_STACK / sizeof(StackType_t)];
static TaskHandle_t s_task;

static sb_ble_control_io_t s_io;
static atomic_uint_fast8_t s_filter = SB_CTL_TRANSPORT_ALL;
static atomic_uint_fast32_t s_conn_gen;
static atomic_uint_fast32_t s_dropped_writes;   // queue full or oversize (diagnostics)

_Static_assert(SB_BUS_I2C == SB_CTL_TRANSPORT_I2C && SB_BUS_SPI == SB_CTL_TRANSPORT_SPI &&
               SB_BUS_DIO == SB_CTL_TRANSPORT_DIO && SB_BUS_CAN == SB_CTL_TRANSPORT_CAN &&
               SB_BUS_UART == SB_CTL_TRANSPORT_UART && SB_BUS_COUNT == SB_CTL_TRANSPORT_COUNT,
               "control transport numbers must equal sb_bus_type_t");
_Static_assert(SB_CTL_BATTERY_UNKNOWN == SB_WIRE_BATTERY_UNKNOWN, "battery unknown sentinel");

esp_err_t sb_fpga_uart_set_baud_hook(uint8_t channel, uint32_t baud)
{
    // Gateware bauds are fixed at FPGA build time. See the header for the FPGA change needed.
    (void)channel;
    (void)baud;
    return ESP_ERR_NOT_SUPPORTED;
}

/* ---------------- sb_ctl_platform_t on this board ---------------- */
static uint8_t plat_get_filter(void *ctx)
{
    (void)ctx;
    return (uint8_t)atomic_load(&s_filter);
}

// ctx = &conn_gen of the command being run (set per command in ble_ctl_task).
static bool cmd_conn_current(const void *ctx)
{
    return (ctx != NULL) && (*(const uint32_t *)ctx == (uint32_t)atomic_load(&s_conn_gen));
}

static void plat_set_filter(void *ctx, uint8_t transport)
{
    if (!cmd_conn_current(ctx)) {
        return;   // link changed while the command waited: the new link starts at 0xFF
    }
    atomic_store(&s_filter, transport);
    if (!cmd_conn_current(ctx)) {
        // A connect slipped in between the check and the store and its 0xFF reset may have
        // been overwritten. Commands are serialized in this task, so the new link cannot have
        // set a filter yet: 0xFF is the correct value either way.
        atomic_store(&s_filter, SB_CTL_TRANSPORT_ALL);
        return;
    }
    ESP_LOGI(TAG, "BLE forwarding filter: %s",
             (transport == SB_CTL_TRANSPORT_ALL) ? "ALL" : sb_bus_type_to_str((sb_bus_type_t)transport));
}

static uint8_t plat_get_active_source(void *ctx)
{
    (void)ctx;
    return (uint8_t)sb_stream_manager_get_active();
}

static sb_ctl_status_t plat_select_source(void *ctx, uint8_t transport)
{
    (void)ctx;
    const esp_err_t err = sb_stream_manager_select((sb_bus_type_t)transport);
    switch (err) {
    case ESP_OK:                return SB_CTL_ST_OK;
    case ESP_ERR_NOT_SUPPORTED: return SB_CTL_ST_NOT_SUPPORTED;
    case ESP_ERR_INVALID_ARG:   return SB_CTL_ST_BAD_ARGUMENT;
    default:
        ESP_LOGW(TAG, "stream select %u failed: %s", (unsigned)transport, esp_err_to_name(err));
        return SB_CTL_ST_FAILED;
    }
}

static bool plat_get_stream_enabled(void *ctx)
{
    (void)ctx;
    return sb_stream_manager_get_enable();
}

static void plat_set_stream_enabled(void *ctx, bool enable)
{
    (void)ctx;
    sb_stream_manager_set_enable(enable);
}

static sb_ctl_status_t plat_set_uart_baud(void *ctx, uint8_t channel, uint32_t baud)
{
    (void)ctx;
    const esp_err_t err = sb_fpga_uart_set_baud_hook(channel, baud);
    if (err == ESP_OK) {
        return SB_CTL_ST_OK;
    }
    return (err == ESP_ERR_NOT_SUPPORTED) ? SB_CTL_ST_NOT_SUPPORTED : SB_CTL_ST_FAILED;
}

static uint32_t plat_get_uart_baud(void *ctx, uint8_t channel)
{
    (void)ctx;
#if SB_BLE_CTL_RECORDS_BUILD
    static const uint32_t bauds[SB_CTL_UART_CHANNELS] = {
        (uint32_t)CONFIG_SIGNALBENCH_FPGA_UART0_BAUD, (uint32_t)CONFIG_SIGNALBENCH_FPGA_UART1_BAUD,
        (uint32_t)CONFIG_SIGNALBENCH_FPGA_UART2_BAUD, (uint32_t)CONFIG_SIGNALBENCH_FPGA_UART3_BAUD,
    };
    return (channel < SB_CTL_UART_CHANNELS) ? bauds[channel] : 0u;
#else
    (void)channel;
    return 0u;   // never reached: dispatch answers NOT_SUPPORTED in the raw build
#endif
}

static sb_ctl_status_t plat_get_board_status(void *ctx, sb_ctl_board_status_t *out)
{
    sb_wire_status_t ws = {.battery_pct = SB_WIRE_BATTERY_UNKNOWN};
    sbb_snapshot_t snap;
    (void)ctx;

    s_io.get_wire_status(&ws);
    out->battery_pct = ws.battery_pct;
    out->fpga_errors = ws.fpga_errors;
    out->mcu_errors = ws.mcu_errors;
    out->vbat_mv = SB_CTL_VBAT_UNKNOWN;
    out->current_ma = SB_CTL_CURRENT_UNKNOWN;
    if (sbb_get_snapshot(&snap) == ESP_OK) {
        if (snap.gauge_valid) {
            out->vbat_mv = snap.voltage_mv;
            out->current_ma = snap.current_ma;
        }
        out->power_state = (snap.mode == SBB_MODE_CHGDISP) ? 1u : 0u;
        out->usb_present = snap.usb_present ? 1u : 0u;
        out->charging = snap.charging ? 1u : 0u;
        out->charge_full = snap.charge_full ? 1u : 0u;
    }
    return SB_CTL_ST_OK;
}

static sb_ctl_status_t plat_power_off_check(void *ctx, sb_ctl_poweroff_outcome_t *outcome)
{
    sbb_snapshot_t snap;
    (void)ctx;

    if (sbb_power_off_pending()) {
        return SB_CTL_ST_BUSY;
    }
    if (sbb_get_snapshot(&snap) != ESP_OK) {
        return SB_CTL_ST_FAILED;
    }
    // Same rule sbb_task applies (usb_known_present = expander valid && USB present).
    *outcome = sb_ctl_poweroff_outcome(snap.mode == SBB_MODE_CHGDISP, snap.exp_valid && snap.usb_present);
    return SB_CTL_ST_OK;
}

static sb_ctl_platform_t s_platform = {   // .ctx is set per command (ble_ctl_task only)
    .ctx = NULL,
    .records_build = (SB_BLE_CTL_RECORDS_BUILD != 0),
    .baud_runtime_supported = (SB_BLE_CTL_BAUD_RUNTIME_SUPPORTED != 0),
    .fw_build_id = SB_BLE_CTL_FW_BUILD_ID,
    .get_filter = plat_get_filter,
    .set_filter = plat_set_filter,
    .get_active_source = plat_get_active_source,
    .select_source = plat_select_source,
    .get_stream_enabled = plat_get_stream_enabled,
    .set_stream_enabled = plat_set_stream_enabled,
    .set_uart_baud = plat_set_uart_baud,
    .get_uart_baud = plat_get_uart_baud,
    .get_board_status = plat_get_board_status,
    .power_off_check = plat_power_off_check,
};

/* ---------------- task ---------------- */
static void send_reply(const uint8_t *reply, size_t len)
{
    for (uint32_t i = 0u; i <= SB_BLE_CTL_REPLY_RETRIES; i++) {
        const esp_err_t err = s_io.send_reply(reply, len);
        if (err == ESP_OK) {
            return;
        }
        if (err != ESP_ERR_NO_MEM) {
            return;   // not connected / Reply not subscribed / bad args: command ran, no answer
        }
        vTaskDelay(pdMS_TO_TICKS(SB_BLE_CTL_REPLY_RETRY_MS));
    }
    ESP_LOGW(TAG, "reply 0x%02X id %u not sent (no BLE buffer)", (unsigned)reply[0], (unsigned)reply[1]);
}

static void request_power_off(uint8_t predicted)
{
    sbb_poweroff_outcome_t actual = SBB_POWEROFF_OUTCOME_OFF_NOW;

    vTaskDelay(pdMS_TO_TICKS(SB_BLE_CTL_POWEROFF_DELAY_MS));
    const esp_err_t err = sbb_request_power_off(&actual);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "power-off request refused: %s", esp_err_to_name(err));
    } else if ((uint8_t)actual != predicted) {
        // Board state changed during the delay (e.g. USB plugged in); sbb_task acts on the truth.
        ESP_LOGW(TAG, "power-off outcome changed %u -> %u", (unsigned)predicted, (unsigned)actual);
    } else {
        ESP_LOGI(TAG, "power-off requested, outcome %u", (unsigned)actual);
    }
}

static void ble_ctl_task(void *arg)
{
    sb_ble_ctl_item_t item;
    uint8_t reply[SB_CTL_MAX_REPLY_LEN];
    (void)arg;

    for (;;) {
        if (xQueueReceive(s_queue, &item, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (item.conn_gen != (uint32_t)atomic_load(&s_conn_gen)) {
            continue;   // written on a connection that has since gone
        }
        sb_ctl_post_action_t post = SB_CTL_POST_NONE;
        s_platform.ctx = &item.conn_gen;
        const size_t n = sb_ctl_dispatch(item.data, item.len, &s_platform, reply, sizeof(reply), &post);
        s_platform.ctx = NULL;
        if (n == 0u) {
            continue;   // ignored write (empty / unknown one-byte value): no reply
        }
        if (item.conn_gen != (uint32_t)atomic_load(&s_conn_gen)) {
            continue;   // link changed during the command: never answer on a new link
        }
        ESP_LOGI(TAG, "cmd 0x%02X id %u -> status %u", (unsigned)(reply[0] & 0x7Fu),
                 (unsigned)reply[1], (unsigned)reply[2]);
        send_reply(reply, n);
        if ((post == SB_CTL_POST_POWER_OFF) && (n > SB_CTL_REPLY_HDR_LEN)) {
            request_power_off(reply[SB_CTL_REPLY_HDR_LEN]);
        }
        ESP_LOGD(TAG, "ble_ctl_task stack high-water mark: %u bytes",
                 (unsigned)uxTaskGetStackHighWaterMark(NULL));
    }
}

/* ---------------- public API ---------------- */
esp_err_t sb_ble_control_init(const sb_ble_control_io_t *io)
{
    if ((io == NULL) || (io->send_reply == NULL) || (io->get_wire_status == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_task != NULL) {
        return ESP_OK;
    }
    s_io = *io;
    s_queue = xQueueCreateStatic(SB_BLE_CTL_QUEUE_DEPTH, sizeof(sb_ble_ctl_item_t),
                                 s_queue_storage, &s_queue_ctrl);
    if (s_queue == NULL) {
        return ESP_FAIL;
    }
    s_task = xTaskCreateStatic(ble_ctl_task, "ble_ctl_task",
                               (uint32_t)(sizeof(s_task_stack) / sizeof(s_task_stack[0])),
                               NULL, SB_BLE_CTL_TASK_PRIO, s_task_stack, &s_task_tcb);
    if (s_task == NULL) {
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "BLE control channel ready (%s build)",
             SB_BLE_CTL_RECORDS_BUILD ? "sniffer-records: SET_MODE filters" : "raw: SET_MODE selects source");
    return ESP_OK;
}

void sb_ble_control_on_connect(void)
{
    (void)atomic_fetch_add(&s_conn_gen, 1u);
    atomic_store(&s_filter, SB_CTL_TRANSPORT_ALL);   // every connection starts unfiltered
}

void sb_ble_control_on_disconnect(void)
{
    (void)atomic_fetch_add(&s_conn_gen, 1u);
}

void sb_ble_control_on_write(const uint8_t *data, size_t len)
{
    sb_ble_ctl_item_t item;

    if ((s_queue == NULL) || (data == NULL) || (len == 0u)) {
        return;
    }
    if (len > SB_CTL_MAX_WRITE_LEN) {
        // The attribute's max length is 20, so the stack should already have refused it.
        (void)atomic_fetch_add(&s_dropped_writes, 1u);
        return;
    }
    item.conn_gen = (uint32_t)atomic_load(&s_conn_gen);
    item.len = (uint8_t)len;
    memcpy(item.data, data, len);
    if (xQueueSend(s_queue, &item, 0) != pdTRUE) {
        // Never block the BT task. The phone times out (2 s) and retries.
        const uint32_t n = (uint32_t)atomic_fetch_add(&s_dropped_writes, 1u) + 1u;
        ESP_LOGW(TAG, "command queue full, write dropped (total %u)", (unsigned)n);
    }
}

bool sb_ble_control_transport_forwarded(uint8_t transport)
{
#if SB_BLE_CTL_RECORDS_BUILD
    return sb_ctl_transport_forwarded((uint8_t)atomic_load_explicit(&s_filter, memory_order_relaxed), transport);
#else
    (void)transport;
    return true;
#endif
}

bool sb_ble_control_forward_allowed(const uint8_t *frame, size_t len)
{
#if SB_BLE_CTL_RECORDS_BUILD
    return sb_ctl_filter_pass((uint8_t)atomic_load_explicit(&s_filter, memory_order_relaxed), frame, len);
#else
    (void)frame;
    (void)len;
    return true;   // raw build: SET_MODE switches the source instead
#endif
}
