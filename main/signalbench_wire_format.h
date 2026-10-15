#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// One BLE notification: battery %, FPGA errors, MCU/app errors, then TLVs.
// The first TLV is always Transport Type: 01 01 <transport>.
// No magic, version, sequence, or total-length field is sent.
#define SB_WIRE_PREFIX_LEN 3u
#define SB_WIRE_HEADER_LEN (SB_WIRE_PREFIX_LEN + 3u)
#define SB_WIRE_MAX_FRAME_LEN 244u
#define SB_WIRE_BATTERY_UNKNOWN 0xFFu

#define SB_FPGA_ERROR_SYNC       0x01u
#define SB_FPGA_ERROR_LENGTH     0x02u
#define SB_FPGA_ERROR_CRC        0x04u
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
    out[0] = status->battery_pct;
    out[1] |= status->fpga_errors;
    out[2] |= status->mcu_errors;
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
    out[2] = flags != 0u ? SB_MCU_ERROR_FRAME_LOSS : 0u;
    out[3] = 0x01u;
    out[4] = 0x01u;
    out[5] = transport;
    return true;
}
