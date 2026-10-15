/*
 * signalbench_ble_control.h - ESP-IDF glue for the BLE control channel (protocol v1).
 *
 * Spec: docs/BLE_CONTROL_PROTOCOL.md. Firmware notes: docs/BLE_CONTROL_FIRMWARE.md.
 * Protocol logic lives in signalbench_ble_control_proto.{c,h} (pure C, host-tested).
 *
 * Threading
 *   sb_ble_control_on_write/on_connect/on_disconnect: Bluedroid BT task (GATTS callback).
 *     They never block: a write is copied into a 4-deep static queue.
 *   ble_ctl_task (static, priority 2): executes one command at a time, in order, and
 *     sends the reply through sb_ble_control_io_t.send_reply.
 *   sb_ble_control_forward_allowed: any stream task (BLE send path). Reads one atomic byte.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "signalbench_wire_format.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* Notify `data` on the Reply characteristic (0x0013) and store it as its read value.
     * ESP_OK: handed to the stack. ESP_ERR_NO_MEM: the stack refused it for now (retried
     * briefly). Anything else (ESP_ERR_INVALID_STATE: not connected / Reply not subscribed):
     * dropped, not retried. */
    esp_err_t (*send_reply)(const uint8_t *data, size_t len);
    /* The same 3-byte status the data packets carry (battery %, FPGA errors, MCU errors). */
    void (*get_wire_status)(sb_wire_status_t *out);
} sb_ble_control_io_t;

/* Create the queue and task (static memory, no heap). Call once, after
 * sb_stream_manager_init()/select(). Both hooks are required. */
esp_err_t sb_ble_control_init(const sb_ble_control_io_t *io);

/* GATTS hooks (BT task). on_connect resets the SET_MODE filter to 0xFF (send everything). */
void sb_ble_control_on_connect(void);
void sb_ble_control_on_disconnect(void);
void sb_ble_control_on_write(const uint8_t *data, size_t len);

/* BLE send path: false = SET_MODE filter drops this data packet (records build only;
 * always true in the raw build). */
bool sb_ble_control_forward_allowed(const uint8_t *frame, size_t len);

/* Same filter for a bare transport number (records path, before a frame is encoded). */
bool sb_ble_control_transport_forwarded(uint8_t transport);

/*
 * SET_BAUD hook: change FPGA UART sniffer channel `channel` (0..3, already validated) to
 * `baud` (300..1000000, already validated).
 *
 * Today it always returns ESP_ERR_NOT_SUPPORTED: the gateware's UART bauds are fixed at
 * FPGA build time (Kconfig CONFIG_SIGNALBENCH_FPGA_UART0..3_BAUD must match them). To make
 * it work the FPGA needs (1) a runtime-loadable baud divisor per UART channel and (2) a
 * field for it in the ESP -> FPGA control block of the framed SPI link. Then this function
 * sends that field, waits for the FPGA to confirm, updates the baud used for TLV 0x50 and
 * the run-break rule in signalbench_fpga_spi_live.c, returns ESP_OK, and
 * SB_BLE_CTL_BAUD_RUNTIME_SUPPORTED is set to 1 (GET_INFO capability bit2).
 */
esp_err_t sb_fpga_uart_set_baud_hook(uint8_t channel, uint32_t baud);

#ifdef __cplusplus
}
#endif
