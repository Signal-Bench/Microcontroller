#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "signalbench_stream_types.h"

// One BLE notification: battery %, FPGA errors, MCU errors, protocol, value length,
// then value bytes. Length counts only the bytes after the five-byte header.
// Every protocol payload is per-record TLV groups (STATUS_TLV_PACKET_FORMAT.md).
#define SB_WIRE_PREFIX_LEN 3u
#define SB_WIRE_PROTOCOL_OFFSET 3u
#define SB_WIRE_LENGTH_OFFSET 4u
#define SB_WIRE_HEADER_LEN 5u
#define SB_WIRE_MAX_FRAME_LEN 244u
#define SB_WIRE_BATTERY_UNKNOWN 0xFFu

// FPGA errors byte, V5 merged assignment (MCU/app spec M9).
#define SB_FPGA_ERROR_LINK_FRAME 0x01u // bad link frame: sync, length or CRC (was 01 + 02 + 04)
#define SB_FPGA_ERROR_RATE       0x02u // RATE_ERR: SPI/I2C bus faster than the rate set in the app
#define SB_FPGA_ERROR_BUS_STUCK  0x04u // BUS_STUCK: line held low >= 10 ms
#define SB_FPGA_ERROR_CONTROL    0x08u
#define SB_FPGA_ERROR_DROPPED    0x10u
#define SB_FPGA_ERROR_LINK_OTHER 0x20u
#define SB_FPGA_ERROR_CAPTURE    0x40u
#define SB_FPGA_ERROR_UNKNOWN    0x80u

#define SB_MCU_ERROR_SPI         0x01u
#define SB_MCU_ERROR_RECORDS     0x02u
#define SB_MCU_ERROR_DROPPED     0x04u
#define SB_MCU_ERROR_BLE         0x08u
#define SB_MCU_ERROR_GAUGE       0x10u
#define SB_MCU_ERROR_BOARD       0x20u
#define SB_MCU_ERROR_FRAME_LOSS  0x40u
// Whole-byte sentinel, not a combination of individual error flags.
#define SB_MCU_ERROR_NO_PROTOCOL 0xFFu // "no data type protocol received"

typedef struct {
    uint8_t battery_pct;
    uint8_t fpga_errors;
    uint8_t mcu_errors;
} sb_wire_status_t;

// Apply a current status snapshot without discarding errors specific to this packet.
static inline bool sb_wire_apply_status(uint8_t *out, size_t frame_len,
                                        const sb_wire_status_t *status)
{
    if (out == NULL || status == NULL || frame_len < SB_WIRE_HEADER_LEN ||
        frame_len > SB_WIRE_MAX_FRAME_LEN ||
        (status->battery_pct > 100u && status->battery_pct != SB_WIRE_BATTERY_UNKNOWN)) {
        return false;
    }
    if (out[SB_WIRE_LENGTH_OFFSET] != frame_len - SB_WIRE_HEADER_LEN) {
        return false;
    }
    out[0] = status->battery_pct;
    out[1] |= status->fpga_errors;
    if (out[SB_WIRE_PROTOCOL_OFFSET] == SB_BUS_NONE) {
        out[2] = SB_MCU_ERROR_NO_PROTOCOL;
    } else {
        out[2] |= status->mcu_errors;
    }
    return true;
}

// Before selection, forward captured values with unknown protocol and the FF
// MCU sentinel. After selection, retain the encoder's actual protocol; an old
// unselected heartbeat must not be sent after a command has completed.
static inline bool sb_wire_prepare_notification(uint8_t *out, size_t frame_len,
                                                bool protocol_received,
                                                const sb_wire_status_t *status)
{
    if (out == NULL || frame_len < SB_WIRE_HEADER_LEN ||
        (protocol_received && out[SB_WIRE_PROTOCOL_OFFSET] == SB_BUS_NONE)) {
        return false;
    }
    if (!sb_wire_apply_status(out, frame_len, status)) {
        return false;
    }
    if (!protocol_received) {
        out[SB_WIRE_PROTOCOL_OFFSET] = SB_BUS_NONE;
        out[2] = SB_MCU_ERROR_NO_PROTOCOL;
    }
    return true;
}

static inline bool sb_wire_write_header(uint8_t *out, size_t frame_len,
                                        uint8_t transport, uint8_t flags, uint16_t seq)
{
    if (out == NULL || frame_len < SB_WIRE_HEADER_LEN || frame_len > SB_WIRE_MAX_FRAME_LEN ||
        (flags & ~0x03u) != 0u) {
        return false;
    }
    (void)seq; // Retained as an internal retry counter; absent from the wire.
    out[0] = SB_WIRE_BATTERY_UNKNOWN;
    out[1] = 0u;
    out[2] = transport == SB_BUS_NONE ? SB_MCU_ERROR_NO_PROTOCOL :
             flags != 0u ? SB_MCU_ERROR_FRAME_LOSS : 0u;
    out[SB_WIRE_PROTOCOL_OFFSET] = transport;
    out[SB_WIRE_LENGTH_OFFSET] = (uint8_t)(frame_len - SB_WIRE_HEADER_LEN);
    return true;
}
