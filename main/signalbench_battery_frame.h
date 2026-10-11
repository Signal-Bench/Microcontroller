#pragma once

// Battery SB frame (Transport 0x10 System, TLV 0xB0 Battery Status, 16 bytes).
// Authoritative layout: validation/battery_can_chain/CONTRACT.md section 2.
// Pure C (no ESP-IDF): host-tested by fpga_spi_live/tests/test_can_record.c.

#include <stddef.h>
#include <stdint.h>

#include "sbb_report.h"

#define SB_TRANSPORT_SYSTEM          0x10u
#define SB_TLV_BATTERY_STATUS        0xB0u
#define SB_BATTERY_STATUS_LEN        16u
// 8 header + 01 01 10 + B0 10 <16>
#define SB_BATTERY_FRAME_LEN         (8u + 3u + 2u + SB_BATTERY_STATUS_LEN)

// Value (16 bytes, all little-endian):
//   u32 uptime_ms, u16 vbat_mV, i16 current_mA (+ = charging), u8 soc_pct,
//   u16 rm_mAh, u16 fcc_mAh, u16 gauge_flags, u8 state
// Header flags 0. Returns SB_BATTERY_FRAME_LEN, or 0 if out_max is too small.
size_t sb_battery_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                               const sbb_battery_report_t *r);
