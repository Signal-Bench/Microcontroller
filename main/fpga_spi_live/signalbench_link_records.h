#pragma once

// FPGA capture records (V5) -> BLE packets with per-record TLV groups.
//
// Record formats: notes/V5_FPGA_SPEC.md section 7 (DIO), 7b (UART) and 8
// (CAN, I2C, SPI). BLE format: docs/STATUS_TLV_PACKET_FORMAT.md.
//
// The FPGA pushes each record atomically as u16 link samples; the link sends
// samples little-endian, so record bytes arrive in their original order. The
// FPGA streams one protocol at a time, but the parser accepts any mix.
// Alignment is kept by length-by-marker (start marker -> record length -> end
// marker check); the parser only scans for a new alignment after a bad record.
//
// CAN record, 20 B:   AA | flags {ide,rtr,overload,ack_ok,crc_ok,err[2:0]} | id u32 BE (29 bits) |
//                     {dropped,000,dlc[3:0]} | data[8] | timestamp u32 BE (us, at SOF) | 55
// UART record, 8 B:   C5 | {line,res,ferr,brk,dropped,parity_err,res,bit8} | data[7:0] |
//                     timestamp u32 BE (us, start-bit edge) | 5A
// DIO record, 8 B:    D1 | levels | edge mask | timestamp u32 BE (us) | 1D
// I2C record, 20 B:   B2 | {rw,rstart,stop,timeout,dropped,cont,res,res} | addr (6:0) | len 0-8 |
//                     data[8] | ack u16 BE (bit 8 address, bit 7 = data byte 0 .. bit 0 = data byte 7) |
//                     timestamp u32 BE | 00 | 2B. Decoded ack reverses data bits: bit k = data byte k.
// SPI record, 24 B:   A6 | {cs_end,cont,res,res,dropped,res,res,res} | count 0-8 | mosi[8] | miso[8] |
//                     timestamp u32 BE (us, at CS assert) | 6A
//
// BLE TLV groups (all multibyte values little-endian):
//   CAN  (03): 40 04 id | 41 01 dlc | [42 n data] | 43 02 flags st | 44 04 ts
//   UART (04): 52 01 line | 50 04 baud | 54 04 ts | 51 n data | [55 m bit8 mask] | [53 01 status]
//   DIO  (02): 30 01 levels | 31 01 edges | 32 04 ts
//   I2C  (00): 20 01 (addr<<1)|rw | [21 n data] | 22 02 ack | 23 01 status | 24 04 ts
//   SPI  (01): 60 n mosi | 61 n miso | 62 01 status | 63 04 ts
//
// Pure C, no ESP-IDF dependency: host-tested by tests/test_link_records.c.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "../signalbench_wire_format.h"

// ---- record markers and lengths ----
#define SB_CAN_REC_LEN        20u
#define SB_CAN_REC_START      0xAAu
#define SB_CAN_REC_END        0x55u
#define SB_UART_REC_LEN       8u
#define SB_UART_REC_START     0xC5u
#define SB_UART_REC_END       0x5Au
#define SB_DIO_REC_LEN        8u
#define SB_DIO_REC_START      0xD1u
#define SB_DIO_REC_END        0x1Du
#define SB_I2C_REC_LEN        20u
#define SB_I2C_REC_START      0xB2u
#define SB_I2C_REC_END        0x2Bu
#define SB_SPI_REC_LEN        24u
#define SB_SPI_REC_START      0xA6u
#define SB_SPI_REC_END        0x6Au
#define SB_LINK_REC_MAX_LEN   SB_SPI_REC_LEN

// ---- CAN record fields ----
#define SB_CAN_REC_FLAG_IDE   0x80u
#define SB_CAN_REC_FLAG_RTR   0x40u
#define SB_CAN_REC_ERR_MASK   0x07u
#define SB_CAN_REC_DROPPED    0x80u   // byte 6 bit 7
#define SB_CAN_REC_DLC_MASK   0x0Fu
#define SB_CAN_MAX_DATA       8u

// ---- UART record byte 1 ----
#define SB_UART_REC_LINE_TX   0x80u
#define SB_UART_REC_FERR      0x20u
#define SB_UART_REC_BRK       0x10u
#define SB_UART_REC_DROPPED   0x08u
#define SB_UART_REC_PARITY    0x04u
#define SB_UART_REC_BIT8      0x01u

// ---- I2C record byte 1 ----
#define SB_I2C_REC_RW         0x80u
#define SB_I2C_REC_RSTART     0x40u
#define SB_I2C_REC_STOP       0x20u
#define SB_I2C_REC_TIMEOUT    0x10u
#define SB_I2C_REC_DROPPED    0x08u
#define SB_I2C_REC_CONT       0x04u
#define SB_I2C_MAX_DATA       8u

// ---- SPI record byte 1 ----
#define SB_SPI_REC_CS_END     0x80u
#define SB_SPI_REC_CONT       0x40u
#define SB_SPI_REC_DROPPED    0x08u
#define SB_SPI_MAX_DATA       8u

// ---- BLE protocol codes (header byte 3) ----
#define SB_I2C_TRANSPORT      0x00u
#define SB_SPI_TRANSPORT      0x01u
#define SB_DIO_TRANSPORT      0x02u
#define SB_CAN_TRANSPORT      0x03u
#define SB_UART_TRANSPORT     0x04u

// ---- TLV tags ----
#define SB_TLV_OVERFLOW       0x03u   // 2 bytes LE: dropped-record count (CAN, UART packets)
#define SB_TLV_CAN_ID         0x40u
#define SB_TLV_CAN_DLC        0x41u
#define SB_TLV_CAN_DATA       0x42u
#define SB_TLV_CAN_STATUS     0x43u   // 2 bytes {FPGA flags, bit0 rec dropped | bit1 link dropped}
#define SB_TLV_CAN_TIMESTAMP  0x44u   // 4 bytes, us, LE
#define SB_TLV_UART_BAUD_ID   0x50u   // 4 bytes LE
#define SB_TLV_UART_DATA_ID   0x51u   // n bytes, data bits 7:0
#define SB_TLV_UART_LINE      0x52u   // 1 byte: 0 RX, 1 TX
#define SB_TLV_UART_STATUS    0x53u   // 1 byte, only when nonzero
#define SB_TLV_UART_TIMESTAMP 0x54u   // 4 bytes, us, LE, first byte of the run
#define SB_TLV_UART_BIT8      0x55u   // ceil(n/8) bytes: bit k = data bit 8 of byte k; only when any is set
#define SB_TLV_DIO_LEVELS     0x30u   // 1 byte, bit n = IDC(n+1)
#define SB_TLV_DIO_EDGES      0x31u   // 1 byte, channels that changed (0 = starting snapshot)
#define SB_TLV_DIO_TIMESTAMP  0x32u   // 4 bytes, us, LE
#define SB_TLV_I2C_ADDR       0x20u   // 1 byte: (address << 1) | R/W (1 = read)
#define SB_TLV_I2C_DATA       0x21u   // n bytes; omitted when n = 0
#define SB_TLV_I2C_ACK        0x22u   // 2 bytes LE: bit 8 address ACK, bits 7:0 data bytes 0-7 (1 = ACK)
#define SB_TLV_I2C_STATUS     0x23u   // 1 byte
#define SB_TLV_I2C_TIMESTAMP  0x24u   // 4 bytes, us, LE, at START
#define SB_TLV_SPI_MOSI       0x60u   // n bytes (starts a group, also when n = 0)
#define SB_TLV_SPI_MISO       0x61u   // n bytes
#define SB_TLV_SPI_STATUS     0x62u   // 1 byte
#define SB_TLV_SPI_TIMESTAMP  0x63u   // 4 bytes, us, LE, at CS assert

#define SB_CAN_STATUS_REC_DROPPED  0x01u
#define SB_CAN_STATUS_LINK_DROPPED 0x02u

#define SB_UART_STATUS_FERR        0x01u  // framing error on the last byte of the run
#define SB_UART_STATUS_BRK         0x02u  // break (last byte of the run, data 0x00)
#define SB_UART_STATUS_DROPPED     0x04u  // record(s) lost before the first byte of the run
#define SB_UART_STATUS_PARITY      0x08u  // parity error on the last byte of the run

// I2C 23 status: same bit positions as the FPGA record's flags byte (R/W moved to tag 20).
#define SB_I2C_STATUS_RSTART       0x40u
#define SB_I2C_STATUS_STOP         0x20u
#define SB_I2C_STATUS_TIMEOUT      0x10u
#define SB_I2C_STATUS_DROPPED      0x08u  // record(s) lost before this one (FPGA or link)
#define SB_I2C_STATUS_CONT         0x04u

// SPI 62 status: same bit positions as the FPGA record's flags byte.
#define SB_SPI_STATUS_CS_END       0x80u
#define SB_SPI_STATUS_CONT         0x40u
#define SB_SPI_STATUS_DROPPED      0x08u  // record(s) lost before this one (FPGA or link)

// ---- group sizes ----
#define SB_PKT_FIXED_LEN           (SB_WIRE_HEADER_LEN + 4u)   // header + optional Overflow TLV
#define SB_CAN_GROUP_MAX_LEN       29u     // 40(6) + 41(3) + 42(10) + 43(4) + 44(6)
#define SB_CAN_GROUP_MIN_LEN       19u     // DLC 0 / RTR: no 0x42
#define SB_CAN_FRAME_MIN_LEN       (SB_PKT_FIXED_LEN + SB_CAN_GROUP_MAX_LEN)
#define SB_UART_GROUP_OVERHEAD     17u     // 52(3) + 50(6) + 54(6) + 51(2)
#define SB_UART_STATUS_TLV_LEN     3u
#define SB_UART_FRAME_MIN_LEN      (SB_PKT_FIXED_LEN + SB_UART_GROUP_OVERHEAD + 1u + 3u + SB_UART_STATUS_TLV_LEN)
#define SB_DIO_GROUP_LEN           12u     // 30(3) + 31(3) + 32(6)
#define SB_I2C_GROUP_MAX_LEN       26u     // 20(3) + 21(10) + 22(4) + 23(3) + 24(6)
#define SB_I2C_GROUP_MIN_LEN       16u
#define SB_SPI_GROUP_MAX_LEN       29u     // 60(10) + 61(10) + 62(3) + 63(6)
#define SB_SPI_GROUP_MIN_LEN       13u
// Smallest notification that can carry one worst-case record of any type.
#define SB_REC_PKT_MIN_LEN         (SB_PKT_FIXED_LEN + SB_CAN_GROUP_MAX_LEN)
_Static_assert(SB_REC_PKT_MIN_LEN >= SB_UART_FRAME_MIN_LEN, "UART run must fit the minimum packet");
_Static_assert(SB_REC_PKT_MIN_LEN >= SB_WIRE_HEADER_LEN + SB_SPI_GROUP_MAX_LEN, "SPI group must fit");

// A UART run also breaks when the start-to-start gap exceeds 11 byte times
// (= idle gap > 10 byte times; 1 byte time = 10 bit times).
#define SB_UART_RUN_GAP_BYTES      10u
#define SB_UART_MAX_RUN            255u    // 0x51 length is one byte

// ---- decoded records ----
typedef struct {
    uint32_t id;          // 29-bit identifier (11-bit IDs right-justified)
    uint32_t timestamp;   // us since the capture started
    uint8_t flags;        // record byte 1, verbatim
    uint8_t dlc;          // raw 4-bit DLC from the wire (0..15)
    bool dropped;         // record byte 6 bit 7: FPGA lost record(s) before this one
    uint8_t data[SB_CAN_MAX_DATA];
} sb_can_record_t;

typedef struct {
    uint32_t timestamp;   // us since the capture started, start-bit edge
    uint16_t data;        // 9 bits (bit 8 only in 9-bit mode)
    uint8_t line;         // 0 RX, 1 TX
    bool framing_err;
    bool brk;
    bool parity_err;
    bool dropped;         // FPGA lost record(s) of any type before this one
} sb_uart_record_t;

typedef struct {
    uint32_t timestamp;   // us
    uint8_t levels;       // bit n = IDC(n+1); bit 1 (IDC2) always 0
    uint8_t edges;        // channels that changed; 0 = starting snapshot
} sb_dio_record_t;

typedef struct {
    uint32_t timestamp;   // us, at START
    uint16_t ack;         // BLE order: bit 8 address ACK, bit k = data byte k
    uint8_t flags;        // record byte 1, verbatim
    uint8_t addr;         // 7-bit
    uint8_t len;          // 0..8 (clamped)
    uint8_t data[SB_I2C_MAX_DATA];
} sb_i2c_record_t;

typedef struct {
    uint32_t timestamp;   // us, at CS assert
    uint8_t flags;        // record byte 1, verbatim
    uint8_t count;        // 0..8 (clamped)
    uint8_t mosi[SB_SPI_MAX_DATA];
    uint8_t miso[SB_SPI_MAX_DATA];
} sb_spi_record_t;

typedef enum {
    SB_REC_CAN = 0,
    SB_REC_UART,
    SB_REC_DIO,
    SB_REC_I2C,
    SB_REC_SPI,
} sb_rec_kind_t;

typedef struct {
    uint8_t kind;         // sb_rec_kind_t
    union {
        sb_can_record_t can;
        sb_uart_record_t uart;
        sb_dio_record_t dio;
        sb_i2c_record_t i2c;
        sb_spi_record_t spi;
    } u;
} sb_rec_t;

typedef struct {
    uint32_t records[5];     // per sb_rec_kind_t
    uint32_t resyncs;        // times alignment was lost and searched for again
    uint32_t skipped_bytes;  // bytes discarded while searching for a valid record
} sb_link_rec_stats_t;

typedef struct {
    uint8_t buf[SB_LINK_REC_MAX_LEN];
    uint8_t fill;
    bool locked;             // the previous record ended exactly where the next began
    sb_link_rec_stats_t stats;
} sb_link_rec_parser_t;

void sb_link_rec_parser_init(sb_link_rec_parser_t *p);

// Drop any partial record (stream position jumped). Keeps stats.
void sb_link_rec_parser_reset(sb_link_rec_parser_t *p);

// Feed link payload bytes; append complete records to out[*n .. cap) in
// arrival order (*n is advanced). Feeding stops early (return < len) when the
// queue has fewer than SB_LINK_REC_FEED_HEADROOM free slots; the caller sizes
// the queue so that cannot happen. A record is accepted when its start marker
// selects its length and the end marker sits at that offset. Otherwise the
// parser drops one byte, scans to the next start marker and tries again. A
// partial record at the end of `data` is kept for the next call.
#define SB_LINK_REC_FEED_HEADROOM  ((SB_LINK_REC_MAX_LEN / SB_UART_REC_LEN) + 1u)
size_t sb_link_rec_feed(sb_link_rec_parser_t *p, const uint8_t *data, size_t len,
                        sb_rec_t *out, size_t cap, size_t *n);

// Record length for a start marker; 0 if it is not one.
uint8_t sb_link_rec_len_for(uint8_t start);

bool sb_can_rec_decode(const uint8_t rec[SB_CAN_REC_LEN], sb_can_record_t *out);
bool sb_uart_rec_decode(const uint8_t rec[SB_UART_REC_LEN], sb_uart_record_t *out);
bool sb_dio_rec_decode(const uint8_t rec[SB_DIO_REC_LEN], sb_dio_record_t *out);
bool sb_i2c_rec_decode(const uint8_t rec[SB_I2C_REC_LEN], sb_i2c_record_t *out);
bool sb_spi_rec_decode(const uint8_t rec[SB_SPI_REC_LEN], sb_spi_record_t *out);

// BLE protocol code (header byte 3) for a record kind.
uint8_t sb_rec_transport(uint8_t kind);

// Data bytes carried for a CAN record: 0 for RTR, else min(dlc, 8).
uint8_t sb_can_rec_data_len(const sb_can_record_t *r);
size_t sb_can_group_len(const sb_can_record_t *r);

// ---- packet encoders ----
// Each builds one notification: five-byte header (battery FF; FPGA/MCU error
// bits for this packet; protocol; length), then as many leading records'
// groups as fit in out_max (capped at 244). *n_packed (required) receives the
// number of records consumed. Returns the packet length, or 0 if nothing
// could be encoded. The caller later ORs in the board/link status snapshot
// (sb_wire_apply_status).
//
// Packet error bits set here:
//   FPGA 10  a packed record reports prior FPGA loss, or overflow/link_dropped
//   FPGA 40  capture error in a packed record: CAN error code, UART framing/break/parity
//   MCU  40  this packet reports overflow or dropped data
// link_dropped: records were lost on the link since the previous packet; it
// sets the dropped status bit of every group in this packet.
// overflow_records (CAN, UART only): dropped-record count for the 03 TLV, 0 = none.
size_t sb_can_encode_frame(uint8_t *out, size_t out_max,
                           const sb_can_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed);

// A UART run is consecutive records of one line; it ends on: line change, a
// byte with framing error, break or parity error (that byte is the run's
// last), the next record having its dropped bit (it starts a new run with
// status bit 2), a start-to-start gap > (SB_UART_RUN_GAP_BYTES + 1) byte
// times at `baud` (0 = no gap rule), 255 bytes, or the packet being full.
size_t sb_uart_encode_frame(uint8_t *out, size_t out_max, uint32_t baud,
                            const sb_uart_record_t *recs, size_t n,
                            uint16_t overflow_records, bool link_dropped, size_t *n_packed);

size_t sb_dio_encode_frame(uint8_t *out, size_t out_max,
                           const sb_dio_record_t *recs, size_t n,
                           bool link_dropped, size_t *n_packed);

size_t sb_i2c_encode_frame(uint8_t *out, size_t out_max,
                           const sb_i2c_record_t *recs, size_t n,
                           bool link_dropped, size_t *n_packed);

size_t sb_spi_encode_frame(uint8_t *out, size_t out_max,
                           const sb_spi_record_t *recs, size_t n,
                           bool link_dropped, size_t *n_packed);

// Encode the leading records of recs[] that share recs[0].kind (mixed queues
// produce one packet per kind change). Same contract as the encoders above.
size_t sb_rec_encode_packet(uint8_t *out, size_t out_max, uint32_t uart_baud,
                            const sb_rec_t *recs, size_t n,
                            uint16_t overflow_records, bool link_dropped, size_t *n_packed);
