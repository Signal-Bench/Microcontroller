#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_gatts_api.h"
#include "signalbench_stream_types.h"

// A command is exactly one protocol value, using data header byte 3's enum.
// Results are [requested transport, status]. Commands execute in FIFO order
// on a separate task; apps should wait for a result before sending the next.
// OK means the MOSI transfer finished, not that the FPGA confirmed a switch.
#define SB_CONTROL_QUEUE_DEPTH 8u
#define SB_CONTROL_RESULT_LEN 2u
#define SB_CONTROL_OK 0x00u
#define SB_CONTROL_NOT_SUPPORTED 0x01u
#define SB_CONTROL_FAILED 0x02u
#define SB_CONTROL_NO_RESULT 0xFFu

typedef esp_err_t (*sb_control_select_fn)(sb_bus_type_t transport);
typedef void (*sb_control_idle_fn)(void);

// Initialize before advertising. select runs only on the control task.
// idle runs once per second while connected without a usable protocol. It
// sends a five-byte heartbeat; captured values also stream separately with FF.
esp_err_t sb_ble_control_init(sb_control_select_fn select, sb_control_idle_fn idle);
// FF on boot and every new connection until a selector is transmitted.
sb_bus_type_t sb_ble_control_get_protocol(void);
void sb_ble_control_set_handles(uint16_t command, uint16_t legacy_command,
                               uint16_t result, uint16_t result_cccd);
// Forward GATT events for the one accepted connection, including writes/reads.
void sb_ble_control_on_event(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                             const esp_ble_gatts_cb_param_t *param);
// The telemetry sender reserves one available BLE packet while a result waits.
bool sb_ble_control_reply_pending(void);
