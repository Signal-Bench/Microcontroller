#pragma once

// Record pipeline: FPGA link payload -> typed record queues -> protocol v3 notifications.
//
// This is the whole decode/assemble/encode path of the records build, with no ESP-IDF
// dependency, so the firmware SPI task and the host tests (including the generator of
// validation/vectors/v3_notifications.txt) run exactly the same code.
//
// Flow per framed SPI read (owned by one task; no locking inside):
//   sb_rec_pipe_ingest()  parse the read's new payload into the queues
//   sb_rec_pipe_send()    encode and hand notifications to io->tx, in the order
//                         CAN, UART, DIO-8, counter, I2C, SPI; returns false when tx
//                         refuses one (everything not yet accepted stays queued, so the
//                         caller retries without reading: the FPGA keeps unacked data)
// The next SPI read is issued only once sb_rec_pipe_queued() == 0. I2C and SPI keep an
// open segment between reads (sb_seg_asm_t); it is written when it closes, when a
// notification fills, or after SB_SEG_IDLE_FLUSH_MS without a new record of that type.
//
// Loss accounting: records the FPGA dropped before framing (frame header `dropped`
// delta) accumulate into the Overflow TLV 0x03 of the next notification of any protocol
// that is actually sent; a link resync that lost data marks every protocol's next
// notification as lossy (header error bits).

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signalbench_link_records.h"
#include "signalbench_seg_encoder.h"

#ifndef SB_REC_PIPE_READ_BYTES
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#define SB_REC_PIPE_READ_BYTES CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES
#else
#define SB_REC_PIPE_READ_BYTES 4096
#endif
#endif

// Worst case per read: the whole read as records of one type, plus a partial record
// carried over, plus the parser's feed headroom.
#define SB_REC_Q_CAP(len, headroom) ((((size_t)SB_REC_PIPE_READ_BYTES) / (len)) + (headroom) + 2u)
#define SB_REC_CAN_CAP   SB_REC_Q_CAP(SB_CAN_REC_LEN, SB_CAN_FEED_HEADROOM)
#define SB_REC_UART_CAP  SB_REC_Q_CAP(SB_UART_REC_LEN, SB_UART_FEED_HEADROOM)
#define SB_REC_CTR_CAP   SB_REC_Q_CAP(SB_CTR_REC_LEN, SB_CTR_FEED_HEADROOM)
#define SB_REC_I2C_CAP   SB_REC_Q_CAP(SB_I2C_REC_LEN, SB_I2C_FEED_HEADROOM)
#define SB_REC_SPI_CAP   SB_REC_Q_CAP(SB_SPI_REC_LEN, SB_SPI_FEED_HEADROOM)
#define SB_REC_DIO_CAP   SB_REC_Q_CAP(SB_DIO_REC_LEN, SB_DIO_FEED_HEADROOM)

// Smallest notification the BLE path must allow (one worst-case CAN group); every other
// protocol fits in it.
#define SB_REC_PIPE_MIN_FRAME_LEN SB_CAN_FRAME_MIN_LEN
_Static_assert(SB_UART_FRAME_MIN_LEN <= SB_REC_PIPE_MIN_FRAME_LEN, "UART minimum exceeds the BLE minimum");
_Static_assert(SB_DIO_FRAME_MIN_LEN <= SB_REC_PIPE_MIN_FRAME_LEN, "DIO minimum exceeds the BLE minimum");
_Static_assert(SB_CTR_FRAME_MIN_LEN <= SB_REC_PIPE_MIN_FRAME_LEN, "counter minimum exceeds the BLE minimum");
_Static_assert(SB_SEG_FRAME_MIN_LEN <= SB_REC_PIPE_MIN_FRAME_LEN, "I2C/SPI minimum exceeds the BLE minimum");
_Static_assert(SB_REC_PIPE_MIN_FRAME_LEN <= SB_WIRE_MAX_FRAME_LEN, "minimum frame exceeds the wire limit");

typedef enum {
    SB_REC_KIND_CAN = 0,
    SB_REC_KIND_UART,
    SB_REC_KIND_DIO,
    SB_REC_KIND_CTR,
    SB_REC_KIND_I2C,
    SB_REC_KIND_SPI,
    SB_REC_KIND_COUNT,
} sb_rec_kind_t;

typedef struct {
    uint32_t sent[SB_REC_KIND_COUNT];   // records carried by accepted notifications
    uint32_t filtered;                  // records consumed by the forwarding filter (not loss)
    uint32_t no_client;                 // records discarded while no subscriber could receive them
    uint32_t overrun;                   // a queue was too small (must stay 0)
    uint32_t mtu_too_small;             // a notification could not hold one group
    uint32_t notifications;             // notifications accepted by tx
    uint32_t fpga_dropped_total;        // FPGA-dropped records seen this session
} sb_rec_pipe_stats_t;

typedef struct {
    void *ctx;
    // Hand one complete notification to BLE. true only when it was accepted (ESP_OK).
    bool (*tx)(void *ctx, const uint8_t *pkt, size_t len);
    // A subscriber can receive data (connected, notifications enabled, usable MTU).
    bool (*ready)(void *ctx);
    // Current largest notification (ATT MTU - 3, capped at 244). NULL = 244.
    size_t (*max_len)(void *ctx);
    // SET_MODE forwarding filter: may notifications of this protocol be sent?
    bool (*forwarded)(void *ctx, uint8_t protocol);
    const uint32_t *baud;               // live configured baud per UART channel [4]
    uint8_t spi_mode;                   // live spi_cfg bits 1..0 (CPOL<<1 | CPHA)
} sb_rec_pipe_io_t;

typedef struct {
    sb_link_rec_parser_t parser;
    sb_can_record_t can_q[SB_REC_CAN_CAP];
    sb_uart_record_t uart_q[SB_REC_UART_CAP];
    sb_ctr_record_t ctr_q[SB_REC_CTR_CAP];
    sb_i2c_record_t i2c_q[SB_REC_I2C_CAP];
    sb_spi_record_t spi_q[SB_REC_SPI_CAP];
    sb_dio_record_t dio_q[SB_REC_DIO_CAP];
    size_t head[SB_REC_KIND_COUNT];
    size_t count[SB_REC_KIND_COUNT];
    sb_seg_asm_t i2c_asm;
    sb_seg_asm_t spi_asm;
    sb_seg_asm_t scratch;               // encode copy, kept only when tx accepts
    uint32_t last_seg_ms[2];            // last ingest time of I2C (0) / SPI (1) records
    uint32_t drop_records;              // FPGA drops not yet reported in an Overflow TLV
    uint8_t link_dropped;               // bit (1 << protocol): loss since that protocol's last notification
    sb_rec_pipe_stats_t stats;
    uint8_t tx[SB_WIRE_MAX_FRAME_LEN];
} sb_rec_pipe_t;

void sb_rec_pipe_init(sb_rec_pipe_t *p);

// Stream position jumped (first sync, FPGA restart / ACK_REJECTED): drop a partially
// received record. lost = it jumped while already synced, so unacked data is gone.
void sb_rec_pipe_resync(sb_rec_pipe_t *p, bool lost);

// Parse one read's new payload. dropped_delta = growth of the FPGA's cumulative dropped
// record count since the previous frame; link_dropped = the frame's DROPPED status bit.
// Returns false if a queue overran (counted; the parser is reset).
bool sb_rec_pipe_ingest(sb_rec_pipe_t *p, const uint8_t *payload, size_t len,
                        uint32_t dropped_delta, bool link_dropped, uint32_t now_ms);

size_t sb_rec_pipe_queued(const sb_rec_pipe_t *p);

// Records in open I2C/SPI segments (consumed from the queues, not yet sent).
size_t sb_rec_pipe_pending(const sb_rec_pipe_t *p);

// Encode and send everything queued, plus any I2C/SPI segment idle for
// SB_SEG_IDLE_FLUSH_MS at now_ms. Returns false when io->tx refused a notification or a
// notification could not hold one group (stats.mtu_too_small); nothing unsent is lost.
// When io->ready() is false everything queued and pending is discarded (stats.no_client).
bool sb_rec_pipe_send(sb_rec_pipe_t *p, uint32_t now_ms, const sb_rec_pipe_io_t *io);

// Discard everything queued and pending (no subscriber). Counted in stats.no_client.
void sb_rec_pipe_discard(sb_rec_pipe_t *p);
