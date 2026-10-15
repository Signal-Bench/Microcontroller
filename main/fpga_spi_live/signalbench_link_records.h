#pragma once

// FPGA sniffer records (CAN + UART + probe edge counter) -> SignalBench SB frames.
//
// Authoritative format: validation/battery_can_chain/CONTRACT.md (SignalBench
// repo): section 1 (CAN record), 2 (CAN SB frame), 4 + 5 (UART record and
// UART SB frame; section 5 supersedes the 1-bit channel of section 4), 7.1 + 7.2
// (UART channel 3 on P1.9, edge-counter record on P1.10 -> DIO SB frame).
//
// The FPGA pushes each record atomically as u16 link samples; the link sends
// samples little-endian, so record bytes arrive in their original order.
// CAN, UART and counter records are interleaved in arrival order. Alignment is kept by
// length-by-marker (start marker -> record length -> end marker check); the
// parser only scans for a new alignment after a bad record (resync).
//
// CAN record, 20 bytes:
//   0      0xAA
//   1      flags {ide, rtr, overload, ack_ok, crc_ok, err[2:0]} (bit7..bit0)
//   2-5    identifier, 29 bits right-justified, BIG-endian
//   6      {dropped, 3'b000, dlc[3:0]}
//   7-14   data[0..7], left-justified
//   15-18  timestamp, bit times since FPGA reset, BIG-endian, latched at SOF
//   19     0x55
//
// UART record, 8 bytes (section 5):
//   0      0xC5
//   1      {chan[1:0], framing_err, brk, dropped, 3'b000} (bit7..bit0)
//   2      data byte (0x00 on break)
//   3-6    timestamp, microseconds since FPGA reset, BIG-endian (start-bit edge)
//   7      0x5A
//
// Counter record, 12 bytes (section 7.1), every 100 ms (FPGA heartbeat):
//   0      0xE7
//   1      {level, 3'b000, dropped, 3'b000} (bit7 = filtered level now, bit3 = dropped)
//   2-5    rise, filtered rising edges on P1.10 since configuration, BIG-endian
//   6-9    timestamp, microseconds since configuration, BIG-endian
//   10     glitch, rejected transitions since the previous record (saturates at 255)
//   11     0x7E
//
// Pure C, no ESP-IDF dependency: host-tested by tests/test_link_records.c.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "../signalbench_wire_format.h"

// ---- CAN record ----
#define SB_CAN_REC_LEN        20u
#define SB_CAN_REC_START      0xAAu
#define SB_CAN_REC_END        0x55u
#define SB_CAN_REC_SAMPLES    (SB_CAN_REC_LEN / 2u)   // u16 link samples per record

#define SB_CAN_REC_FLAG_IDE   0x80u
#define SB_CAN_REC_FLAG_RTR   0x40u
#define SB_CAN_REC_DROPPED    0x80u                   // byte 6 bit 7
#define SB_CAN_REC_DLC_MASK   0x0Fu
#define SB_CAN_MAX_DATA       8u

// ---- UART record ----
#define SB_UART_REC_LEN       8u
#define SB_UART_REC_START     0xC5u
#define SB_UART_REC_END       0x5Au
#define SB_UART_CHANNELS      4u      // 0 RS-232 RX (P1.7), 1 RS-232 TX (P1.8), 2 RS-485, 3 probe P1.9
#define SB_UART_REC_CHAN_SHIFT 6u
#define SB_UART_REC_FERR      0x20u
#define SB_UART_REC_BRK       0x10u
#define SB_UART_REC_DROPPED   0x08u

// ---- Counter record (P1.10 edge counter, section 7.1) ----
#define SB_CTR_REC_LEN        12u
#define SB_CTR_REC_START      0xE7u
#define SB_CTR_REC_END        0x7Eu
#define SB_CTR_REC_LEVEL      0x80u   // byte 1 bit 7
#define SB_CTR_REC_DROPPED    0x08u   // byte 1 bit 3

#define SB_LINK_REC_MAX_LEN   SB_CAN_REC_LEN
_Static_assert(SB_UART_REC_LEN <= SB_LINK_REC_MAX_LEN && SB_CTR_REC_LEN <= SB_LINK_REC_MAX_LEN,
               "parser buffer must hold the longest record");

// ---- SB frame TLVs (TRANSPORT_DECODING_REFERENCE.md + CONTRACT.md) ----
#define SB_CAN_TRANSPORT      0x03u
#define SB_UART_TRANSPORT     0x04u
#define SB_DIO_TRANSPORT      0x02u
#define SB_TLV_DIO_CHAN_MASK  0x30u   // 1 byte
#define SB_TLV_DIO_EDGE_CTR   0x33u   // 10 bytes: u32 rise LE, u32 ts_us LE, u8 glitch, u8 flags
#define SB_DIO_PROBE2_MASK    0x02u   // PROBE2 = P1.10
#define SB_DIO_EDGE_CTR_LEN   10u
#define SB_TLV_CAN_STATUS     0x43u   // 2 bytes {FPGA flags, bit0 rec dropped | bit1 link dropped}
#define SB_TLV_CAN_TIMESTAMP  0x44u   // 4 bytes, bit times, little-endian
#define SB_TLV_UART_BAUD_ID   0x50u   // 4 bytes LE, inside each run group (section 5)
#define SB_TLV_UART_DATA_ID   0x51u
#define SB_TLV_UART_CHANNEL   0x52u   // 1 byte
#define SB_TLV_UART_STATUS    0x53u   // 1 byte, only when nonzero
#define SB_TLV_UART_TIMESTAMP 0x54u   // 4 bytes, us, LE, first byte of the run

#define SB_CAN_STATUS_REC_DROPPED  0x01u
#define SB_CAN_STATUS_LINK_DROPPED 0x02u

#define SB_UART_STATUS_FERR        0x01u  // framing error on the last byte of the run
#define SB_UART_STATUS_BRK         0x02u  // break (last byte of the run, data 0x00)
#define SB_UART_STATUS_DROPPED     0x04u  // record(s) lost before the first byte of the run

#define SB_CTR_FLAG_LEVEL          0x01u  // 0x33 flags: filtered level of P1.10 at the record
#define SB_CTR_FLAG_REC_DROPPED    0x02u  // FPGA lost record(s) of any type before this one
#define SB_CTR_FLAG_LINK_DROPPED   0x04u  // link drop since the previous DIO SB frame

// V2 header + Overflow TLV (4, when drops are pending).
#define SB_CAN_FRAME_FIXED_LEN     (SB_WIRE_HEADER_LEN + 4u)
// One CAN record group with 8 data bytes: 40(6) + 41(3) + 42(10) + 43(4) + 44(6).
#define SB_CAN_GROUP_MAX_LEN       29u
#define SB_CAN_GROUP_MIN_LEN       19u     // DLC 0 / RTR: 40(6) + 41(3) + 43(4) + 44(6), no 0x42
// Smallest output that can carry one worst-case CAN record.
#define SB_CAN_FRAME_MIN_LEN       (SB_CAN_FRAME_FIXED_LEN + SB_CAN_GROUP_MAX_LEN)

// UART run group: 52(3) + 50(6) + 54(6) + 51(2 + n) [+ 53(3)].
#define SB_UART_GROUP_OVERHEAD     17u
#define SB_UART_STATUS_TLV_LEN     3u
#define SB_UART_FRAME_FIXED_LEN    (SB_WIRE_HEADER_LEN + 4u)
#define SB_UART_FRAME_MIN_LEN      (SB_UART_FRAME_FIXED_LEN + SB_UART_GROUP_OVERHEAD + 1u + SB_UART_STATUS_TLV_LEN)
// A run also breaks when the start-to-start gap exceeds 11 byte times
// (= idle gap > 10 byte times; 1 byte time = 10 bit times for 8-N-1).
#define SB_UART_RUN_GAP_BYTES      10u
#define SB_UART_MAX_RUN            255u    // 0x51 length is one byte

typedef struct {
    uint32_t id;          // 29-bit identifier (11-bit IDs right-justified)
    uint32_t timestamp;   // bit times since FPGA reset
    uint8_t flags;        // record byte 1, verbatim
    uint8_t dlc;          // raw 4-bit DLC from the wire (0..15)
    bool dropped;         // record byte 6 bit 7: FPGA lost record(s) before this one
    uint8_t data[SB_CAN_MAX_DATA];
} sb_can_record_t;

typedef struct {
    uint32_t timestamp;   // microseconds since FPGA reset, start-bit edge
    uint8_t chan;         // 0..3 (3 = probe P1.9, section 7.1)
    uint8_t data;
    bool framing_err;
    bool brk;
    bool dropped;         // FPGA lost record(s) of any type before this one
} sb_uart_record_t;

// DIO (counter) frame: status prefix + Transport TLV (6) + Channel Mask TLV (3), then
// one 0x33 TLV (2 + 10) per counter record.
#define SB_CTR_FRAME_FIXED_LEN     (SB_WIRE_HEADER_LEN + 3u)
#define SB_CTR_GROUP_LEN           (2u + SB_DIO_EDGE_CTR_LEN)
#define SB_CTR_FRAME_MIN_LEN       (SB_CTR_FRAME_FIXED_LEN + SB_CTR_GROUP_LEN)

typedef struct {
    uint32_t rise;        // filtered rising edges since FPGA configuration (wraps at 2^32)
    uint32_t timestamp;   // microseconds since FPGA configuration
    uint8_t glitch;       // rejected transitions since the previous record (saturating)
    bool level;           // filtered P1.10 level now
    bool dropped;         // FPGA lost record(s) of any type before this one
} sb_ctr_record_t;

typedef struct {
    uint32_t can_records;
    uint32_t uart_records;
    uint32_t ctr_records;
    uint32_t resyncs;        // times alignment was lost and searched for again
    uint32_t skipped_bytes;  // bytes discarded while searching for a valid record
} sb_link_rec_stats_t;

typedef struct {
    uint8_t buf[SB_LINK_REC_MAX_LEN];
    uint8_t fill;
    bool locked;             // the previous record ended exactly where the next began
    sb_link_rec_stats_t stats;
} sb_link_rec_parser_t;

typedef struct {
    sb_can_record_t *can;
    size_t can_cap;
    size_t can_n;            // out: records written
    sb_uart_record_t *uart;
    size_t uart_cap;
    size_t uart_n;           // out: records written
    sb_ctr_record_t *ctr;
    size_t ctr_cap;          // must be >= 2 (see sb_link_rec_feed)
    size_t ctr_n;            // out: records written
} sb_link_rec_out_t;

void sb_link_rec_parser_init(sb_link_rec_parser_t *p);

// Drop any partial record (stream position jumped: link resync). Keeps stats.
void sb_link_rec_parser_reset(sb_link_rec_parser_t *p);

// Feed link payload bytes; demultiplex complete records into out->can / out->uart /
// out->ctr (counts in out->can_n / out->uart_n / out->ctr_n, which are reset to 0 first).
// Each queue needs free room for what one input byte can complete (CAN 1, UART 3,
// counter 2); feeding stops early (return < len) when one has less.
// A record is accepted when its start marker selects its length and the end
// marker sits at that offset. Otherwise the parser drops one byte, scans to
// the next start marker and tries again (resync). A partial record at the end
// of `data` is kept for the next call.
// Returns the number of input bytes consumed; < len only when a queue filled
// (the caller sizes the queues so that cannot happen).
size_t sb_link_rec_feed(sb_link_rec_parser_t *p, const uint8_t *data, size_t len, sb_link_rec_out_t *out);

bool sb_can_rec_decode(const uint8_t rec[SB_CAN_REC_LEN], sb_can_record_t *out);
bool sb_uart_rec_decode(const uint8_t rec[SB_UART_REC_LEN], sb_uart_record_t *out);
bool sb_ctr_rec_decode(const uint8_t rec[SB_CTR_REC_LEN], sb_ctr_record_t *out);

// Data bytes carried for a CAN record: 0 for RTR, else min(dlc, 8).
uint8_t sb_can_rec_data_len(const sb_can_record_t *r);

// Encoded size of one CAN record group.
size_t sb_can_group_len(const sb_can_record_t *r);

// Build one CAN packet: three status bytes, 01 01 03, then these TLVs (max 244 bytes):
//   [03 02 <overflow LE>]            only when overflow_records != 0
//   then per record: 40 04 <id LE> 41 01 <dlc> [42 n <data>] 43 02 <flags> <st> 44 04 <ts LE>
// DLC TLV = min(dlc, 8) (contract range 0..8; classic CAN DLC 9..15 means 8 bytes).
// 0x42 is omitted when the data length is 0 (DLC 0 or RTR).
// Status byte 1: bit0 = record dropped, bit1 = link_dropped (every group of this frame:
// "link dropped since previous SB frame").
// Logical flags: bit0 when the Overflow TLV is present; bit1 when anything was
// dropped (overflow, link_dropped, or a record's dropped bit).
// Packet loss sets the FPGA dropped indicator; per-record status and Overflow
// TLVs retain the details. seq is internal only, not transmitted.
// Packs as many leading records as fit; *n_packed (required) receives how many.
// Returns the frame length, or 0 if nothing could be encoded (out_max too small
// for one group, or n == 0 and no overflow).
size_t sb_can_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                           const sb_can_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed);

// Build one UART packet: three status bytes, 01 01 04, then these TLVs (max 244 bytes):
//   [03 02 <overflow LE>]            only when overflow_records != 0
//   then per run: 52 01 <chan> 50 04 <baud LE> 54 04 <ts LE of first byte> 51 n <bytes>
//                 [53 01 <status>]   only when status != 0
// baud[chan] gives the 0x50 value (0 for a channel >= SB_UART_CHANNELS).
// A run is consecutive records of one channel; it ends on: channel change, a byte with
// framing error or break (that byte is the run's last), the next record having its
// dropped bit (loss before it: it starts a new run with status bit2), a start-to-start
// gap > (SB_UART_RUN_GAP_BYTES + 1) byte times at that channel's baud, 255 bytes, or the
// frame being full.
// Logical flags as for CAN. Returns the frame length (0 if nothing fits / nothing to
// send); *n_packed receives the records consumed.
size_t sb_uart_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                            const uint32_t baud[SB_UART_CHANNELS],
                            const sb_uart_record_t *recs, size_t n,
                            uint16_t overflow_records, size_t *n_packed);

// Build one DIO packet: three status bytes, 01 01 02, then these TLVs (max 244 bytes):
//   30 01 02                         Channel Mask = PROBE2 (P1.10)
//   then per record: 33 0A <rise LE32> <ts LE32> <glitch> <flags>
// flags: bit0 level, bit1 record dropped, bit2 link_dropped ("link dropped since the
// previous SB frame" - every record of this frame). Logical flags: bit1 when anything
// was dropped (record dropped bit or link_dropped). No Overflow TLV (drops are
// reported in CAN/UART frames and in the 0xB2 Link Stats).
// Packs as many leading records as fit; *n_packed (required) receives how many.
// Returns the frame length, or 0 (out_max < SB_CTR_FRAME_MIN_LEN, or n == 0).
size_t sb_ctr_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                           const sb_ctr_record_t *recs, size_t n,
                           bool link_dropped, size_t *n_packed);
