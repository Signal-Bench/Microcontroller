#pragma once

// FPGA sniffer records -> SignalBench protocol v3 BLE notifications.
//
// Authoritative format: docs/PROTOCOL_V3_CONTRACT.md (copy of
// validation/PROTOCOL_V3_CONTRACT.md in the SignalBench repo), section 2 (records)
// and section 4 (notification TLVs). The CAN record layout is
// validation/battery_can_chain/CONTRACT.md section 1 (unchanged).
//
// The FPGA pushes each record atomically as u16 link samples; the link sends
// samples little-endian, so record bytes arrive in their original order. All record
// types are interleaved in arrival order. Every record type has a fixed, even length
// and a unique start AND end byte; the parser selects the record type from the start
// byte (never from the length: SPI and DIO are both 10 bytes), checks the end byte at
// that type's length, and only scans for a new alignment after a bad record (resync).
//
//   Start Len End  Record
//   AA    20  55   CAN       AA flags id[4 BE] {dropped,000,dlc} data[8] ts[4 BE] 55
//   C5     8  5A   UART      C5 {chan[1:0]<<6, ferr<<5, brk<<4, dropped<<3} data ts[4 BE] 5A
//   E7    12  7E   Counter   E7 {level<<7, dropped<<3} rise[4 BE] ts[4 BE] glitch 7E   (mode 0)
//   1C     8  C1   I2C       1C flags data ts[4 BE] C1                                 (mode 3)
//   5B    10  B5   SPI       5B flags mosi miso ts[4 BE] nbits B5                      (mode 2)
//   D1    10  1D   DIO-8     D1 flags levels changed ts[4 BE] 00 1D                    (mode 1)
//
// Uniform drop bit: byte 1 bit 3 = dropped for every 8/10/12-byte record (the FPGA lost
// record(s) of any type before this one). CAN keeps its drop bit in byte 6 bit 7.
// Reserved bits (SPI flags bits 2..0, DIO byte 8) are ignored, not checked.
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
#define SB_CAN_REC_FLAG_IDE   0x80u
#define SB_CAN_REC_FLAG_RTR   0x40u
#define SB_CAN_REC_DROPPED    0x80u                   // byte 6 bit 7
#define SB_CAN_REC_DLC_MASK   0x0Fu
#define SB_CAN_MAX_DATA       8u

// ---- Uniform drop bit of the 8/10/12-byte records ----
#define SB_REC_DROPPED        0x08u                   // byte 1 bit 3

// ---- UART record ----
#define SB_UART_REC_LEN       8u
#define SB_UART_REC_START     0xC5u
#define SB_UART_REC_END       0x5Au
#define SB_UART_CHANNELS      4u      // 0 RS-232 RX, 1 RS-232 TX, 2 RS-485, 3 probe UART (mode 0)
#define SB_UART_REC_CHAN_SHIFT 6u
#define SB_UART_REC_FERR      0x20u
#define SB_UART_REC_BRK       0x10u

// ---- Counter record (PROBE2 edge counter, probe_mode 0) ----
#define SB_CTR_REC_LEN        12u
#define SB_CTR_REC_START      0xE7u
#define SB_CTR_REC_END        0x7Eu
#define SB_CTR_REC_LEVEL      0x80u   // byte 1 bit 7

// ---- I2C event record (probe_mode 3) ----
#define SB_I2C_REC_LEN        8u
#define SB_I2C_REC_START      0x1Cu
#define SB_I2C_REC_END        0xC1u
#define SB_I2C_REC_F_START    0x80u   // first byte after START
#define SB_I2C_REC_F_RSTART   0x40u   // first byte after repeated START
#define SB_I2C_REC_F_STOP     0x20u   // STOP detected after this event
#define SB_I2C_REC_F_VALID    0x10u   // data byte + ack meaningful
#define SB_I2C_REC_F_ACK      0x04u   // SDA low on the 9th clock
#define SB_I2C_REC_F_TIMEOUT  0x02u   // bus idle > 1 ms mid-transaction
#define SB_I2C_REC_F_PARTIAL  0x01u   // STOP/timeout before 8 bits (MSB-aligned bits)

// ---- SPI byte record (probe_mode 2) ----
#define SB_SPI_REC_LEN        10u
#define SB_SPI_REC_START      0x5Bu
#define SB_SPI_REC_END        0xB5u
#define SB_SPI_REC_F_CS_START 0x80u   // first byte after CS fell
#define SB_SPI_REC_F_CS_END   0x40u   // CS rose after this byte
#define SB_SPI_REC_F_PARTIAL  0x20u   // nbits < 8
#define SB_SPI_REC_F_VALID    0x10u

// ---- DIO-8 sample record (probe_mode 1) ----
#define SB_DIO_REC_LEN        10u
#define SB_DIO_REC_START      0xD1u
#define SB_DIO_REC_END        0x1Du
#define SB_DIO_REC_F_HEARTBEAT 0x01u

#define SB_LINK_REC_MAX_LEN   SB_CAN_REC_LEN
_Static_assert(SB_UART_REC_LEN <= SB_LINK_REC_MAX_LEN && SB_CTR_REC_LEN <= SB_LINK_REC_MAX_LEN &&
               SB_I2C_REC_LEN <= SB_LINK_REC_MAX_LEN && SB_SPI_REC_LEN <= SB_LINK_REC_MAX_LEN &&
               SB_DIO_REC_LEN <= SB_LINK_REC_MAX_LEN,
               "parser buffer must hold the longest record");

// ---- Notification protocols (header byte 5) ----
#define SB_I2C_TRANSPORT      0x00u
#define SB_SPI_TRANSPORT      0x01u
#define SB_DIO_TRANSPORT      0x02u
#define SB_CAN_TRANSPORT      0x03u
#define SB_UART_TRANSPORT     0x04u

// ---- TLVs (contract section 4) ----
#define SB_TLV_CAN_ID         0x40u
#define SB_TLV_CAN_DLC        0x41u
#define SB_TLV_CAN_DATA       0x42u
#define SB_TLV_CAN_STATUS     0x43u   // 2 bytes {FPGA flags, bit0 rec dropped | bit1 link dropped}
#define SB_TLV_CAN_TIMESTAMP  0x44u   // 4 bytes, bit times, little-endian
#define SB_TLV_UART_BAUD_ID   0x50u   // 4 bytes LE: live configured baud of the channel
#define SB_TLV_UART_DATA_ID   0x51u
#define SB_TLV_UART_CHANNEL   0x52u   // 1 byte
#define SB_TLV_UART_STATUS    0x53u   // 1 byte, only when nonzero
#define SB_TLV_UART_TIMESTAMP 0x54u   // 4 bytes, us, LE, first byte of the run
#define SB_TLV_DIO_SAMPLE     0x30u   // 7 bytes: flags, levels, changed, ts us LE32
#define SB_TLV_DIO_COUNTER    0x31u   // 10 bytes: flags, glitch, rise LE32, ts us LE32
#define SB_DIO_SAMPLE_LEN     7u
#define SB_DIO_COUNTER_LEN    10u

#define SB_CAN_STATUS_REC_DROPPED  0x01u
#define SB_CAN_STATUS_LINK_DROPPED 0x02u

#define SB_UART_STATUS_FERR        0x01u  // framing error on the last byte of the run
#define SB_UART_STATUS_BRK         0x02u  // break (last byte of the run, data 0x00)
#define SB_UART_STATUS_DROPPED     0x04u  // record(s) lost before the first byte of the run

#define SB_DIO_FLAG_HEARTBEAT      0x01u  // TLV 0x30 flags
#define SB_DIO_FLAG_DROPPED        0x02u
#define SB_CTR_FLAG_LEVEL          0x01u  // TLV 0x31 flags
#define SB_CTR_FLAG_DROPPED        0x02u

// Header + Overflow TLV (when drops are pending).
#define SB_FRAME_FIXED_LEN         (SB_WIRE_HEADER_LEN + SB_WIRE_OVERFLOW_TLV_LEN)

// One CAN record group with 8 data bytes: 40(6) + 41(3) + 42(10) + 43(4) + 44(6).
#define SB_CAN_GROUP_MAX_LEN       29u
#define SB_CAN_GROUP_MIN_LEN       19u     // DLC 0 / RTR: 40(6) + 41(3) + 43(4) + 44(6), no 0x42
// Smallest output that can carry one worst-case CAN record. BLE readiness requires it,
// and every other protocol's minimum is smaller (static asserts in the pipeline).
#define SB_CAN_FRAME_MIN_LEN       (SB_FRAME_FIXED_LEN + SB_CAN_GROUP_MAX_LEN)

// UART run group: 52(3) + 50(6) + 54(6) + 51(2 + n) [+ 53(3)].
#define SB_UART_GROUP_OVERHEAD     17u
#define SB_UART_STATUS_TLV_LEN     3u
#define SB_UART_FRAME_MIN_LEN      (SB_FRAME_FIXED_LEN + SB_UART_GROUP_OVERHEAD + 1u + SB_UART_STATUS_TLV_LEN)
// A run also breaks when the start-to-start gap exceeds 11 byte times
// (= idle gap > 10 byte times; 1 byte time = 10 bit times for 8-N-1).
#define SB_UART_RUN_GAP_BYTES      10u
#define SB_UART_MAX_RUN            255u    // 0x51 length is one byte

#define SB_DIO_FRAME_MIN_LEN       (SB_FRAME_FIXED_LEN + 2u + SB_DIO_SAMPLE_LEN)
#define SB_CTR_FRAME_MIN_LEN       (SB_FRAME_FIXED_LEN + 2u + SB_DIO_COUNTER_LEN)

typedef struct {
    uint32_t id;          // 29-bit identifier (11-bit IDs right-justified)
    uint32_t timestamp;   // bit times since FPGA reset
    uint8_t flags;        // record byte 1, verbatim
    uint8_t dlc;          // raw 4-bit DLC from the wire (0..15)
    bool dropped;         // record byte 6 bit 7: FPGA lost record(s) before this one
    uint8_t data[SB_CAN_MAX_DATA];
} sb_can_record_t;

typedef struct {
    uint32_t timestamp;   // FPGA us counter, start-bit edge
    uint8_t chan;         // 0..3
    uint8_t data;
    bool framing_err;
    bool brk;
    bool dropped;
} sb_uart_record_t;

typedef struct {
    uint32_t rise;        // filtered rising edges since FPGA configuration (wraps at 2^32)
    uint32_t timestamp;   // FPGA us counter
    uint8_t glitch;       // rejected transitions since the previous record (saturating)
    bool level;           // filtered PROBE2 level now
    bool dropped;
} sb_ctr_record_t;

typedef struct {
    uint32_t timestamp;   // FPGA us counter, event completion
    uint8_t flags;        // record byte 1, verbatim (SB_I2C_REC_F_*, SB_REC_DROPPED)
    uint8_t data;
} sb_i2c_record_t;

typedef struct {
    uint32_t timestamp;   // FPGA us counter, byte completion
    uint8_t flags;        // record byte 1, verbatim (SB_SPI_REC_F_*, SB_REC_DROPPED)
    uint8_t mosi;
    uint8_t miso;
    uint8_t nbits;        // 8 normal, 1..7 partial, 0 end-only record
} sb_spi_record_t;

typedef struct {
    uint32_t timestamp;   // FPGA us counter of the change
    uint8_t flags;        // record byte 1, verbatim (SB_DIO_REC_F_HEARTBEAT, SB_REC_DROPPED)
    uint8_t levels;       // bit i = PROBE(i+1)
    uint8_t changed;      // bits changed since the previous emitted record
} sb_dio_record_t;

typedef struct {
    uint32_t can_records;
    uint32_t uart_records;
    uint32_t ctr_records;
    uint32_t i2c_records;
    uint32_t spi_records;
    uint32_t dio_records;
    uint32_t resyncs;        // times alignment was lost and searched for again
    uint32_t skipped_bytes;  // bytes discarded while searching for a valid record
} sb_link_rec_stats_t;

typedef struct {
    uint8_t buf[SB_LINK_REC_MAX_LEN];
    uint8_t fill;
    bool locked;             // the previous record ended exactly where the next began
    sb_link_rec_stats_t stats;
} sb_link_rec_parser_t;

// Output queues for one feed. Every *_n is reset to 0 by sb_link_rec_feed.
typedef struct {
    sb_can_record_t *can;   size_t can_cap;  size_t can_n;
    sb_uart_record_t *uart; size_t uart_cap; size_t uart_n;
    sb_ctr_record_t *ctr;   size_t ctr_cap;  size_t ctr_n;
    sb_i2c_record_t *i2c;   size_t i2c_cap;  size_t i2c_n;
    sb_spi_record_t *spi;   size_t spi_cap;  size_t spi_n;
    sb_dio_record_t *dio;   size_t dio_cap;  size_t dio_n;
} sb_link_rec_out_t;

// Records of one type that one input byte can complete at most: one, or (after a
// resync inside a buffered window of up to SB_LINK_REC_MAX_LEN bytes) up to
// MAX_LEN / LEN + 1. Each queue needs at least this much free room per input byte.
#define SB_LINK_REC_HEADROOM(len)  ((SB_LINK_REC_MAX_LEN / (len)) + 1u)
#define SB_CAN_FEED_HEADROOM       1u
#define SB_UART_FEED_HEADROOM      SB_LINK_REC_HEADROOM(SB_UART_REC_LEN)
#define SB_CTR_FEED_HEADROOM       SB_LINK_REC_HEADROOM(SB_CTR_REC_LEN)
#define SB_I2C_FEED_HEADROOM       SB_LINK_REC_HEADROOM(SB_I2C_REC_LEN)
#define SB_SPI_FEED_HEADROOM       SB_LINK_REC_HEADROOM(SB_SPI_REC_LEN)
#define SB_DIO_FEED_HEADROOM       SB_LINK_REC_HEADROOM(SB_DIO_REC_LEN)

void sb_link_rec_parser_init(sb_link_rec_parser_t *p);

// Drop any partial record (stream position jumped: link resync). Keeps stats.
void sb_link_rec_parser_reset(sb_link_rec_parser_t *p);

// Record length / end byte selected by a start byte; 0 = not a start byte.
uint8_t sb_link_rec_len_for(uint8_t start);
uint8_t sb_link_rec_end_for(uint8_t start);

// Feed link payload bytes; demultiplex complete records into the output queues.
// A record is accepted when its start byte selects its type and that type's end
// byte sits at the type's length. Otherwise the parser drops one byte, scans to
// the next start byte and tries again (resync). A partial record at the end of
// `data` is kept for the next call. Feeding stops early (return < len) when a queue
// has less free room than its SB_*_FEED_HEADROOM (the caller sizes the queues so
// that cannot happen). Returns the number of input bytes consumed.
size_t sb_link_rec_feed(sb_link_rec_parser_t *p, const uint8_t *data, size_t len, sb_link_rec_out_t *out);

bool sb_can_rec_decode(const uint8_t rec[SB_CAN_REC_LEN], sb_can_record_t *out);
bool sb_uart_rec_decode(const uint8_t rec[SB_UART_REC_LEN], sb_uart_record_t *out);
bool sb_ctr_rec_decode(const uint8_t rec[SB_CTR_REC_LEN], sb_ctr_record_t *out);
bool sb_i2c_rec_decode(const uint8_t rec[SB_I2C_REC_LEN], sb_i2c_record_t *out);
bool sb_spi_rec_decode(const uint8_t rec[SB_SPI_REC_LEN], sb_spi_record_t *out);
bool sb_dio_rec_decode(const uint8_t rec[SB_DIO_REC_LEN], sb_dio_record_t *out);

// Data bytes carried for a CAN record: 0 for RTR, else min(dlc, 8).
uint8_t sb_can_rec_data_len(const sb_can_record_t *r);

// Encoded size of one CAN record group.
size_t sb_can_group_len(const sb_can_record_t *r);

// Every encoder writes a complete notification: seven-byte header (seq 0, battery
// unknown; the BLE send path applies status and stamps seq), then
//   [03 02 <overflow LE>]   first, only when overflow_records != 0
// then the protocol's groups, as many leading records as fit in min(out_max, 244).
// *n_packed (required) receives the records consumed. Returns the notification
// length, or 0 if nothing could be encoded (out_max too small for one group, or
// nothing to send). Loss (overflow, link_dropped, a record's dropped bit) sets FPGA
// error 0x10 and MCU error 0x40 in the header.

// CAN (protocol 03): per record 40 04 <id LE> 41 01 <dlc> [42 n <data>] 43 02 <flags> <st>
// 44 04 <ts LE>. DLC TLV = min(dlc, 8); 0x42 omitted when the data length is 0 (DLC 0 /
// RTR). Status byte 1: bit0 record dropped, bit1 link_dropped (every group of this frame).
// FPGA error 0x40 when a record has CAN error flags (flags bits 2..0).
size_t sb_can_encode_frame(uint8_t *out, size_t out_max,
                           const sb_can_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed);

// UART (protocol 04): per run 52 01 <chan> 50 04 <baud LE> 54 04 <ts LE of first byte>
// 51 n <bytes> [53 01 <status>] (status only when nonzero). baud[chan] = live configured
// baud (0 for a channel >= SB_UART_CHANNELS). A run is consecutive records of one
// channel; it ends on: channel change, a byte with framing error or break (that byte is
// the run's last), the next record having its dropped bit (it starts a new run with
// status bit2), a start-to-start gap > (SB_UART_RUN_GAP_BYTES + 1) byte times at that
// channel's baud, 255 bytes, or the frame being full. FPGA error 0x40 on ferr/brk.
// link_dropped sets only the header loss bits (no TLV change).
size_t sb_uart_encode_frame(uint8_t *out, size_t out_max,
                            const uint32_t baud[SB_UART_CHANNELS],
                            const sb_uart_record_t *recs, size_t n,
                            uint16_t overflow_records, bool link_dropped, size_t *n_packed);

// DIO-8 (protocol 02, probe_mode 1): per record 30 07 <flags> <levels> <changed> <ts LE32>,
// flags b0 heartbeat, b1 dropped.
size_t sb_dio_encode_frame(uint8_t *out, size_t out_max,
                           const sb_dio_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed);

// PROBE2 counter (protocol 02, probe_mode 0): per record
// 31 0A <flags> <glitch> <rise LE32> <ts LE32>, flags b0 level, b1 dropped.
size_t sb_ctr_encode_frame(uint8_t *out, size_t out_max,
                           const sb_ctr_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed);
