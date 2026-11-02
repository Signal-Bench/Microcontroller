#pragma once

// I2C and SPI segment assembly (docs/PROTOCOL_V3_CONTRACT.md section 4, "I2C" and "SPI").
//
// I2C (protocol 00), one group per transaction segment:
//   14 04 <ts us LE32 of the segment's first event>
//   [10 01 <addr byte>]   only when the segment starts at a START / repeated START
//   [11 n <data bytes>]   omitted when there are none
//   12 k <ack bitmap>     k = ceil(nbytes / 8); bit i of byte i/8 = byte i (address first); 1 = ACK
//   13 01 <status>        b0 start, b1 rstart, b2 stop, b3 timeout, b4 cont_next, b5 dropped,
//                         b6 partial, b7 cont_prev
// SPI (protocol 01), one group per CS-assertion segment:
//   23 04 <ts us LE32> 20 n <MOSI> 21 n <MISO> 22 01 <status> [24 01 <nbits of the last byte>]
//   status b0 CPHA, b1 CPOL, b2 cs_start, b3 cs_end, b4 cont_next, b5 dropped, b6 partial,
//   b7 cont_prev; 0x24 only when partial.
//
// A segment ends at STOP / CS rise (after that record), a repeated START or START /
// CS fall (before that record), an I2C timeout, a record with its dropped bit (before
// it: the loss position stays visible), a partial last byte, a full notification, or
// an idle flush (the caller's 10 ms rule). A segment cut by a full notification or an
// idle flush while the transaction / CS assertion is still open carries cont_next and
// the segment that continues it carries cont_prev (and no address TLV).
//
// Pairing invariant: every cont_next is followed by exactly one cont_prev group of the
// same protocol. The continuation keeps cont_prev even when its first record carries the
// dropped bit (cont_prev | dropped). If the next record instead (re)starts a transaction
// (START, rSTART, CS fall) after an idle flush / partial byte already claimed cont_next,
// an empty closing group with only cont_prev is written first (I2C 14 04 ts 12 00 13 01
// 80; SPI 23 04 ts 20 00 21 00 22 01 80|mode) and the new segment starts clean.
// "Open" means: a record was taken since the last STOP / timeout / CS rise, so bytes
// captured without their START / CS fall (capture started mid-transaction) also flush
// with cont_next.
//
// The open segment lives in sb_seg_asm_t between calls (its records are consumed, so the
// FPGA may free them). Callers that may have to retry a refused notification encode
// into a copy of the assembler and keep the copy only when the send succeeded.
//
// Pure C, no ESP-IDF dependency: host-tested by tests/test_link_records.c.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signalbench_link_records.h"

#define SB_TLV_I2C_ADDR       0x10u
#define SB_TLV_I2C_DATA       0x11u
#define SB_TLV_I2C_ACK        0x12u
#define SB_TLV_I2C_STATUS     0x13u
#define SB_TLV_I2C_TIMESTAMP  0x14u

#define SB_TLV_SPI_MOSI       0x20u
#define SB_TLV_SPI_MISO       0x21u
#define SB_TLV_SPI_STATUS     0x22u
#define SB_TLV_SPI_TIMESTAMP  0x23u
#define SB_TLV_SPI_NBITS      0x24u

#define SB_I2C_ST_START       0x01u
#define SB_I2C_ST_RSTART      0x02u
#define SB_I2C_ST_STOP        0x04u
#define SB_I2C_ST_TIMEOUT     0x08u
#define SB_I2C_ST_CONT_NEXT   0x10u
#define SB_I2C_ST_DROPPED     0x20u
#define SB_I2C_ST_PARTIAL     0x40u
#define SB_I2C_ST_CONT_PREV   0x80u

#define SB_SPI_ST_CPHA        0x01u
#define SB_SPI_ST_CPOL        0x02u
#define SB_SPI_ST_CS_START    0x04u
#define SB_SPI_ST_CS_END      0x08u
#define SB_SPI_ST_CONT_NEXT   0x10u
#define SB_SPI_ST_DROPPED     0x20u
#define SB_SPI_ST_PARTIAL     0x40u
#define SB_SPI_ST_CONT_PREV   0x80u
#define SB_SPI_ST_MODE_MASK   0x03u   // = spi_cfg bits 1..0 (CPOL<<1 | CPHA)

// Smallest group with one byte: I2C 14(6) + 10(3) + 12(3) + 13(3); SPI 23(6) + 20(3) +
// 21(3) + 22(3) + 24(3).
#define SB_I2C_GROUP_MIN_LEN  15u
#define SB_SPI_GROUP_MIN_LEN  18u
#define SB_SEG_FRAME_MIN_LEN  (SB_FRAME_FIXED_LEN + SB_SPI_GROUP_MIN_LEN)

// Idle flush period (contract: 10 ms with no new events).
#define SB_SEG_IDLE_FLUSH_MS  10u

// Open-segment capacity in records; a 244-byte notification holds at most ~205 I2C bytes.
#define SB_SEG_MAX_ENTRIES    240u

typedef enum {
    SB_SEG_I2C = 0,
    SB_SEG_SPI = 1,
} sb_seg_proto_t;

// One record in protocol-neutral form.
#define SB_SEG_EV_BEGIN    0x01u   // I2C START / SPI cs_start
#define SB_SEG_EV_RSTART   0x02u   // I2C repeated START
#define SB_SEG_EV_END      0x04u   // I2C STOP / SPI cs_end, after this record
#define SB_SEG_EV_TIMEOUT  0x08u   // I2C bus timeout, after this record
#define SB_SEG_EV_DROPPED  0x10u   // the FPGA lost record(s) before this one
#define SB_SEG_EV_PARTIAL  0x20u   // the byte is incomplete
#define SB_SEG_EV_BYTE     0x40u   // the record carries a byte
#define SB_SEG_EV_ACK      0x80u   // I2C: ACK on the 9th clock

typedef struct {
    uint32_t ts;
    uint8_t d0;      // I2C data / SPI MOSI
    uint8_t d1;      // SPI MISO
    uint8_t nbits;   // SPI valid bits
    uint8_t ev;      // SB_SEG_EV_*
} sb_seg_entry_t;

typedef struct {
    sb_seg_proto_t proto;
    bool active;        // a record was taken since the last STOP / timeout / CS rise
    bool cont_prev;     // the open (or next) segment continues an earlier one
    uint16_t npend;
    sb_seg_entry_t pend[SB_SEG_MAX_ENTRIES];
} sb_seg_asm_t;

void sb_seg_init(sb_seg_asm_t *a, sb_seg_proto_t proto);

// Drop the open segment and the transaction state (no subscriber, filter, resync).
// Returns the number of records dropped.
size_t sb_seg_discard(sb_seg_asm_t *a);

size_t sb_seg_pending(const sb_seg_asm_t *a);

// Record -> entry. A record carries a byte when data_valid is set, or when partial is
// set (I2C: bits received, MSB-aligned; SPI: nbits 1..7). The I2C ACK bit is used only
// with data_valid.
sb_seg_entry_t sb_seg_entry_from_i2c(const sb_i2c_record_t *r);
sb_seg_entry_t sb_seg_entry_from_spi(const sb_spi_record_t *r);

// Build one notification (protocol 00 for I2C, 01 for SPI): header, [overflow TLV],
// then segment groups. Consumes records from `recs` into the open segment and writes
// every segment that closes; stops when the notification is full or `recs` is exhausted.
// With `flush`, the open segment is written too (idle flush). spi_mode = spi_cfg bits
// 1..0 (CPOL<<1 | CPHA), copied into each SPI status byte.
// *n_packed = records consumed (they now live in the assembler or the notification).
// Returns the notification length; 0 when there is no group and no overflow to send
// (records may still have been consumed into the open segment), or when out_max is too
// small for one group (*n_packed == 0 then). The assembler must have been initialised
// for the matching protocol.
size_t sb_i2c_encode_frame(uint8_t *out, size_t out_max, sb_seg_asm_t *a,
                           const sb_i2c_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, bool flush,
                           size_t *n_packed);
size_t sb_spi_encode_frame(uint8_t *out, size_t out_max, sb_seg_asm_t *a,
                           const sb_spi_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, bool flush,
                           uint8_t spi_mode, size_t *n_packed);
