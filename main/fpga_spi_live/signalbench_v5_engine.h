#pragma once

// V5 FPGA link engine: one SPI transfer in, BLE notifications out.
//
// Owns the link v2 state (signalbench_fpga_link.h), the register controller
// (signalbench_fpga_ctl.h), the record parser and the record queue
// (signalbench_link_records.h). The firmware SPI task is a thin loop:
//
//   sb_v5_engine_build_tx(e, tx);              // control block (+ register op)
//   spi_exchange(tx, rx, read_len);
//   sb_v5_engine_on_rx(e, rx, &more);          // frame -> controller + records
//   while ((len = sb_v5_engine_next_packet(e, pkt, max, &n)) > 0 && ble_send(pkt, len))
//       sb_v5_engine_packet_sent(e, n);
//
// The next transfer (and with it the ack that lets the FPGA free records) is
// only started when the queue is empty, so BLE backpressure backs up into the
// FPGA ring. Packets come out with battery FF and this packet's error bits;
// the sender ORs in the status snapshot (sb_wire_apply_status), whose FPGA
// part comes from sb_v5_engine_status(). Pure C, host-tested
// (tests/test_v5_engine.c, tests/gen_v5_vectors.c).

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signalbench_fpga_link.h"
#include "signalbench_fpga_ctl.h"
#include "signalbench_link_records.h"

#ifndef SB_V5_MAX_READ
#define SB_V5_MAX_READ 2048u
#endif
// One read can complete at most (payload / 8) UART records, plus a record
// carried over from the previous read, plus the parser's feed headroom.
#define SB_V5_QCAP ((SB_V5_MAX_READ / SB_UART_REC_LEN) + SB_LINK_REC_FEED_HEADROOM + 2u)

typedef struct {
    uint32_t transfers;
    uint32_t frames_bad;
    uint32_t unsyncs;         // planned resyncs (restarts, CTRL)
    uint32_t records_in;
    uint32_t records_sent;
    uint32_t packets;
    uint32_t discarded;       // records consumed without a subscriber
    uint32_t overrun;         // queue too small: must stay 0
    uint32_t mtu_too_small;
    uint32_t fpga_dropped_total;
} sb_v5_engine_stats_t;

typedef struct {
    sb_fpga_link_t link;
    sb_fctl_t ctl;
    sb_link_rec_parser_t parser;
    sb_rec_t q[SB_V5_QCAP];
    size_t q_head;
    size_t q_n;
    size_t read_len;
    uint32_t last_dropped;    // FPGA cumulative dropped at the last frame
    uint32_t overflow;        // FPGA drops not yet reported in an Overflow TLV
    bool link_dropped;        // loss since the previous packet
    bool frame_seen;
    uint32_t bad_streak;      // consecutive failed frames
    uint16_t last_ovf;        // overflow value in the last encoded packet
    uint8_t last_kind;
    sb_v5_engine_stats_t stats;
} sb_v5_engine_t;

#define SB_V5_BAD_STREAK_UNAVAILABLE 8u   // FPGA errors 80 after this many failed frames in a row

void sb_v5_engine_init(sb_v5_engine_t *e, size_t read_len);

// Fill tx[0..read_len) with the next control block (ack + one register op).
void sb_v5_engine_build_tx(sb_v5_engine_t *e, uint8_t *tx);

// Process the MISO bytes of the transfer. Returns true if the frame was good.
// *more (optional): the FPGA probably has more data (or a resync is pending):
// read again at once.
bool sb_v5_engine_on_rx(sb_v5_engine_t *e, const uint8_t *rx, bool *more);

size_t sb_v5_engine_queued(const sb_v5_engine_t *e);

// Encode the next packet from the queue (does not consume). 0 = nothing to
// send (or the output is too small for one record: counted in mtu_too_small).
size_t sb_v5_engine_next_packet(sb_v5_engine_t *e, uint8_t *out, size_t out_max, size_t *n_records);
// The packet from next_packet was accepted: consume its n_records.
void sb_v5_engine_packet_sent(sb_v5_engine_t *e, size_t n_records);
// No subscriber: drop everything queued (counted in stats.discarded).
void sb_v5_engine_discard(sb_v5_engine_t *e);

// Status snapshot for the BLE header (merged FPGA-errors bits, MCU spec M9):
//   01 bad link frame (sync/length/CRC)   cumulative since boot
//   02 RATE_ERR    04 BUS_STUCK    40 FRAME_ERR   live, from the latest frame's capture status
//   08 corrupt control block / unexpected ACK_REJECTED   cumulative
//   10 FPGA dropped records: STATUS.DROPPED (live) or a nonzero FPGA drop count
//   20 unexpected link discontinuity      cumulative
//   80 no good frame yet, or SB_V5_BAD_STREAK_UNAVAILABLE failed frames in a row
// mcu_errors: 02 when the record parser lost alignment or the queue overran.
void sb_v5_engine_status(const sb_v5_engine_t *e, uint8_t *fpga_errors, uint8_t *mcu_errors);

// The UART baud labelling TLV 50 (the wanted UART_BAUD).
uint32_t sb_v5_engine_uart_baud(const sb_v5_engine_t *e);
