#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "signalbench_stream_types.h"

// SignalBench protocol v3 BLE notification (docs/PROTOCOL_V3_CONTRACT.md section 4):
//
//   [seq lo][seq hi][battery %][FPGA err][MCU err][protocol][len] | TLVs ... (len bytes)
//
// Seven-byte header, total <= 244 bytes, len = bytes after the header, one protocol per
// notification. seq is ONE u16 counter shared by every notification (all protocols and
// the heartbeat): it is stamped in the BLE send path after sb_wire_prepare_notification(),
// incremented only when esp_ble_gatts_send_indicate() returns ESP_OK, and reset to 0 on
// each new connection. Encoders leave the seq bytes 0; nothing else writes them.
#define SB_WIRE_SEQ_LO_OFFSET    0u
#define SB_WIRE_SEQ_HI_OFFSET    1u
#define SB_WIRE_BATTERY_OFFSET   2u
#define SB_WIRE_FPGA_ERR_OFFSET  3u
#define SB_WIRE_MCU_ERR_OFFSET   4u
#define SB_WIRE_PROTOCOL_OFFSET  5u
#define SB_WIRE_LENGTH_OFFSET    6u
#define SB_WIRE_HEADER_LEN       7u
#define SB_WIRE_MAX_FRAME_LEN    244u
#define SB_WIRE_MAX_TLV_BYTES    (SB_WIRE_MAX_FRAME_LEN - SB_WIRE_HEADER_LEN)
#define SB_WIRE_BATTERY_UNKNOWN  0xFFu

// TLV 0x03 Overflow (u16 LE, records lost before framing): first TLV when nonzero, any protocol.
#define SB_WIRE_TLV_OVERFLOW     0x03u
#define SB_WIRE_OVERFLOW_TLV_LEN 4u

#define SB_FPGA_ERROR_SYNC       0x01u
#define SB_FPGA_ERROR_LENGTH     0x02u
#define SB_FPGA_ERROR_CRC        0x04u
#define SB_FPGA_ERROR_CONTROL    0x08u   // incl. config block not confirmed after 10 tries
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

// Encoder-side logical loss flags (sb_wire_write_header `flags`).
#define SB_WIRE_FLAG_OVERFLOW    0x01u
#define SB_WIRE_FLAG_DROPPED     0x02u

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
    out[SB_WIRE_BATTERY_OFFSET] = status->battery_pct;
    out[SB_WIRE_FPGA_ERR_OFFSET] |= status->fpga_errors;
    if (out[SB_WIRE_PROTOCOL_OFFSET] == SB_BUS_NONE) {
        out[SB_WIRE_MCU_ERR_OFFSET] = SB_MCU_ERROR_NO_PROTOCOL;
    } else {
        out[SB_WIRE_MCU_ERR_OFFSET] |= status->mcu_errors;
    }
    return true;
}

// Protocol FF (none) carries nothing (heartbeat, len 0) or only the Overflow TLV (the
// pipeline's overflow-only notification while nothing / "all" is selected).
static inline bool sb_wire_none_payload_ok(const uint8_t *out, size_t frame_len)
{
    return frame_len == SB_WIRE_HEADER_LEN ||
           (frame_len == SB_WIRE_HEADER_LEN + SB_WIRE_OVERFLOW_TLV_LEN &&
            out[SB_WIRE_HEADER_LEN] == SB_WIRE_TLV_OVERFLOW && out[SB_WIRE_HEADER_LEN + 1u] == 2u);
}

// Final header fix-up in the send path (contract section 4, clarified 2026-11-01):
//   - data notifications keep their real protocol byte, before SET_MODE too;
//   - MCU err is FF while no protocol is selected (whole-byte sentinel), whatever the
//     protocol byte; once selected it carries the current MCU error bits (plus the
//     encoder's FRAME_LOSS), for data and for the protocol-FF heartbeat alike.
static inline bool sb_wire_prepare_notification(uint8_t *out, size_t frame_len,
                                                bool protocol_received,
                                                const sb_wire_status_t *status)
{
    if (out == NULL || status == NULL || frame_len < SB_WIRE_HEADER_LEN) {
        return false;
    }
    const uint8_t protocol = out[SB_WIRE_PROTOCOL_OFFSET];
    if (protocol == SB_BUS_NONE && !sb_wire_none_payload_ok(out, frame_len)) {
        return false;
    }
    if (!sb_wire_apply_status(out, frame_len, status)) {
        return false;
    }
    if (!protocol_received) {
        out[SB_WIRE_MCU_ERR_OFFSET] = SB_MCU_ERROR_NO_PROTOCOL;
    } else if (protocol == SB_BUS_NONE) {
        // apply_status wrote the FF sentinel; selected: the real bits instead.
        out[SB_WIRE_MCU_ERR_OFFSET] = (uint8_t)(status->mcu_errors |
            (frame_len > SB_WIRE_HEADER_LEN ? SB_MCU_ERROR_FRAME_LOSS : 0u));
    }
    return true;
}

// Header for a freshly encoded packet: seq 0 (stamped later), battery unknown, no FPGA
// errors, MCU FRAME_LOSS when a loss flag is set (FF for protocol none), protocol, len.
static inline bool sb_wire_write_header(uint8_t *out, size_t frame_len,
                                        uint8_t transport, uint8_t flags)
{
    if (out == NULL || frame_len < SB_WIRE_HEADER_LEN || frame_len > SB_WIRE_MAX_FRAME_LEN ||
        (flags & (uint8_t)~(SB_WIRE_FLAG_OVERFLOW | SB_WIRE_FLAG_DROPPED)) != 0u) {
        return false;
    }
    out[SB_WIRE_SEQ_LO_OFFSET] = 0u;
    out[SB_WIRE_SEQ_HI_OFFSET] = 0u;
    out[SB_WIRE_BATTERY_OFFSET] = SB_WIRE_BATTERY_UNKNOWN;
    out[SB_WIRE_FPGA_ERR_OFFSET] = 0u;
    out[SB_WIRE_MCU_ERR_OFFSET] = transport == SB_BUS_NONE ? SB_MCU_ERROR_NO_PROTOCOL :
                                  flags != 0u ? SB_MCU_ERROR_FRAME_LOSS : 0u;
    out[SB_WIRE_PROTOCOL_OFFSET] = transport;
    out[SB_WIRE_LENGTH_OFFSET] = (uint8_t)(frame_len - SB_WIRE_HEADER_LEN);
    return true;
}

static inline void sb_wire_stamp_seq(uint8_t *out, uint16_t seq)
{
    out[SB_WIRE_SEQ_LO_OFFSET] = (uint8_t)(seq & 0xFFu);
    out[SB_WIRE_SEQ_HI_OFFSET] = (uint8_t)(seq >> 8);
}

static inline uint16_t sb_wire_get_seq(const uint8_t *in)
{
    return (uint16_t)(in[SB_WIRE_SEQ_LO_OFFSET] | ((uint16_t)in[SB_WIRE_SEQ_HI_OFFSET] << 8));
}

// Transmit hook: true only when the stack accepted the notification (ESP_OK).
typedef bool (*sb_wire_tx_fn)(void *ctx, const uint8_t *pkt, size_t len);

// The single place seq is applied: stamp *seq into pkt, hand it to tx, and advance
// *seq only if tx accepted it. A refused packet keeps its number for the next packet,
// so receivers see a gap only for packets the stack accepted and the air lost.
// The caller serialises calls (one counter per connection).
static inline bool sb_wire_send_with_seq(uint8_t *pkt, size_t len, uint16_t *seq,
                                         sb_wire_tx_fn tx, void *ctx)
{
    if (pkt == NULL || seq == NULL || tx == NULL || len < SB_WIRE_HEADER_LEN ||
        len > SB_WIRE_MAX_FRAME_LEN) {
        return false;
    }
    sb_wire_stamp_seq(pkt, *seq);
    if (!tx(ctx, pkt, len)) {
        return false;
    }
    *seq = (uint16_t)(*seq + 1u);
    return true;
}
