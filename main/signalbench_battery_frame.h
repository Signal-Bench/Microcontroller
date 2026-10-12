#pragma once

// Battery SB frame (Transport 0x10 System, TLV 0xB0 Battery Status, 16 bytes),
// optionally followed by TLV 0xB2 Link Stats (24 bytes) in the same frame.
// Authoritative layout: validation/battery_can_chain/CONTRACT.md sections 2 and 7.2.
// Pure C (no ESP-IDF): host-tested by fpga_spi_live/tests/test_can_record.c.

#include <stddef.h>
#include <stdint.h>

#include "sbb_report.h"

#define SB_TRANSPORT_SYSTEM          0x10u
#define SB_TLV_BATTERY_STATUS        0xB0u
#define SB_BATTERY_STATUS_LEN        16u
// 8 header + 01 01 10 + B0 10 <16>
#define SB_BATTERY_FRAME_LEN         (8u + 3u + 2u + SB_BATTERY_STATUS_LEN)

#define SB_TLV_LINK_STATS            0xB2u
#define SB_LINK_STATS_LEN            24u
#define SB_LINK_STATS_NA             0xFFFFFFFFu   // the firmware has no such counter
// Battery frame + B2 18 <24>
#define SB_BATTERY_LINK_FRAME_LEN    (SB_BATTERY_FRAME_LEN + 2u + SB_LINK_STATS_LEN)

// TLV 0xB2 value: six u32 LE, cumulative since ESP boot, SB_LINK_STATS_NA where
// no counter exists. Field order is the wire order (CONTRACT.md 7.2).
typedef struct {
    uint32_t spi_transactions;      // completed FPGA SPI reads
    uint32_t link_frames_ok;        // link frames that passed sync/len/CRC
    uint32_t link_errors;           // bad sync/len/CRC, ctrl_bad, link + record resyncs, SPI driver errors
    uint32_t fpga_records_dropped;  // records the FPGA dropped (buffer full), summed from its header count
    uint32_t ble_frames_sent;       // notifications accepted by the BLE stack (all transports)
    uint32_t ble_failures_or_drops; // notify API errors + records discarded on the ESP (no subscriber / MTU)
} sb_link_stats_t;

// Value (16 bytes, all little-endian):
//   u32 uptime_ms, u16 vbat_mV, i16 current_mA (+ = charging), u8 soc_pct,
//   u16 rm_mAh, u16 fcc_mAh, u16 gauge_flags, u8 state
// Header flags 0. Returns SB_BATTERY_FRAME_LEN, or 0 if out_max is too small.
size_t sb_battery_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                               const sbb_battery_report_t *r);

// Same frame with TLV 0xB2 Link Stats appended after 0xB0 when link != NULL:
//   ... B0 10 <16>  B2 18 <6 x u32 LE>
// Returns SB_BATTERY_LINK_FRAME_LEN (or SB_BATTERY_FRAME_LEN when link == NULL),
// or 0 if out_max is too small.
size_t sb_battery_encode_frame_ex(uint8_t *out, size_t out_max, uint16_t seq,
                                  const sbb_battery_report_t *r, const sb_link_stats_t *link);
