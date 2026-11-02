#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_gatts_api.h"
#include "signalbench_stream_types.h"
#include "signalbench_ble_control_proto.h"

// One command characteristic (0012), one PR #3 parser/dispatcher and reply format.
// Single-byte 00..04 writes are compatibility SET_MODE requests on that channel.
#define SB_CONTROL_QUEUE_DEPTH 8u
#define SB_CONTROL_RESULT_LEN SB_CTL_MAX_REPLY_LEN

// Heartbeat hook: called on the control worker when no notification went out on the data
// characteristic for ~1 s (selected or not). It sends the protocol-FF, len-0 heartbeat.
typedef void (*sb_control_idle_fn)(void);
typedef void (*sb_control_poweroff_fn)(uint8_t outcome);

// All platform callbacks execute on the worker; ctx identifies the BLE session.
// Filter getters/setters are supplied internally. Initialize before advertising.
esp_err_t sb_ble_control_init(const sb_ctl_platform_t *platform, sb_control_idle_fn idle,
                             sb_control_poweroff_fn poweroff);
sb_bus_type_t sb_ble_control_get_protocol(void);
bool sb_ble_control_has_protocol(void);
bool sb_ble_control_forward_allowed(const uint8_t *frame, size_t len);
bool sb_ble_control_transport_forwarded(uint8_t transport);
void sb_ble_control_set_handles(uint16_t command, uint16_t result, uint16_t result_cccd);
void sb_ble_control_on_event(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                             const esp_ble_gatts_cb_param_t *param);
bool sb_ble_control_reply_pending(void);
// Every notification accepted on the data characteristic (data or heartbeat) restarts the
// heartbeat period. Any task.
void sb_ble_control_note_notification_sent(void);
