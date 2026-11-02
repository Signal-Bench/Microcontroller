#include "signalbench_v5_engine.h"

#include <string.h>

void sb_v5_engine_init(sb_v5_engine_t *e, size_t read_len)
{
    memset(e, 0, sizeof(*e));
    e->read_len = read_len;
    sb_fpga_link_init(&e->link);
    sb_fctl_init(&e->ctl);
    sb_link_rec_parser_init(&e->parser);
}

void sb_v5_engine_build_tx(sb_v5_engine_t *e, uint8_t *tx)
{
    sb_fpga_regop_t op;

    sb_fctl_next_op(&e->ctl, &op);
    sb_fpga_link_build_ctrl(&e->link, &op, tx, e->read_len);
    e->stats.transfers++;
}

static void compact(sb_v5_engine_t *e)
{
    if (e->q_head != 0u) {
        if (e->q_n > 0u) {
            memmove(&e->q[0], &e->q[e->q_head], e->q_n * sizeof(e->q[0]));
        }
        e->q_head = 0u;
    }
}

bool sb_v5_engine_on_rx(sb_v5_engine_t *e, const uint8_t *rx, bool *more)
{
    sb_fpga_link_frame_t f;

    if (more != NULL) {
        *more = false;
    }
    if (sb_fpga_link_process(&e->link, rx, e->read_len, &f) != SB_FPGA_LINK_OK) {
        e->stats.frames_bad++;
        e->bad_streak++;
        if (sb_fctl_on_bad_frame(&e->ctl) & SB_FCTL_EV_EXPECT_REJECT) {
            sb_fpga_link_expect_reject(&e->link);
        }
        return false;
    }
    e->bad_streak = 0u;
    e->frame_seen = true;

    const uint32_t ev = sb_fctl_on_frame(&e->ctl, &f);
    if (ev & SB_FCTL_EV_UNSYNC) {
        // Restart (or CTRL): this frame's samples are not acknowledged; the
        // next frame tells whether the stream continued or started again.
        sb_fpga_link_rewind_unsync(&e->link);
        e->stats.unsyncs++;
        if (more != NULL) {
            *more = true;
        }
        return true;
    }

    if (f.jumped) {
        // The stream position changed (restart / reboot): a held partial
        // record no longer continues, and the FPGA drop counter restarts.
        sb_link_rec_parser_reset(&e->parser);
        e->last_dropped = f.dropped;
    } else if (f.resynced) {
        e->last_dropped = f.dropped;   // first frame: baseline
    } else {
        const uint32_t delta = f.dropped - e->last_dropped;   // mod 2^32
        e->last_dropped = f.dropped;
        if (delta != 0u) {
            e->overflow += delta;
            e->stats.fpga_dropped_total += delta;
            e->link_dropped = true;
        }
    }
    if (f.lost || (f.status & SB_FPGA_LINK_ST_DROPPED) != 0u) {
        e->link_dropped = true;
    }

    compact(e);
    const size_t before = e->q_n;
    const size_t used = sb_link_rec_feed(&e->parser, f.payload, f.payload_len, e->q, SB_V5_QCAP, &e->q_n);
    e->stats.records_in += (uint32_t)(e->q_n - before);
    if (used < f.payload_len) {
        e->stats.overrun++;   // cannot happen with SB_V5_QCAP; counted if it does
        sb_link_rec_parser_reset(&e->parser);
    }
    if (more != NULL) {
        *more = f.full;
    }
    return true;
}

size_t sb_v5_engine_queued(const sb_v5_engine_t *e)
{
    return e->q_n;
}

uint32_t sb_v5_engine_uart_baud(const sb_v5_engine_t *e)
{
    return sb_fctl_want(&e->ctl, SB_FREG_UART_BAUD);
}

size_t sb_v5_engine_next_packet(sb_v5_engine_t *e, uint8_t *out, size_t out_max, size_t *n_records)
{
    size_t n = 0u;

    if (n_records != NULL) {
        *n_records = 0u;
    }
    if (e->q_n == 0u) {
        return 0u;
    }
    const sb_rec_t *first = &e->q[e->q_head];
    const bool has_ovf_tlv = first->kind == SB_REC_CAN || first->kind == SB_REC_UART;
    const uint16_t ovf = has_ovf_tlv ? (uint16_t)((e->overflow > 0xFFFFu) ? 0xFFFFu : e->overflow) : 0u;
    const size_t len = sb_rec_encode_packet(out, out_max, sb_v5_engine_uart_baud(e), first, e->q_n,
                                            ovf, e->link_dropped, &n);
    if (len == 0u || n == 0u) {
        e->stats.mtu_too_small++;
        return 0u;
    }
    e->last_ovf = ovf;
    e->last_kind = first->kind;
    if (n_records != NULL) {
        *n_records = n;
    }
    return len;
}

void sb_v5_engine_packet_sent(sb_v5_engine_t *e, size_t n_records)
{
    if (n_records > e->q_n) {
        n_records = e->q_n;
    }
    e->q_head += n_records;
    e->q_n -= n_records;
    e->stats.records_sent += (uint32_t)n_records;
    e->stats.packets++;
    e->link_dropped = false;
    e->overflow = (e->last_ovf >= e->overflow) ? 0u : (e->overflow - e->last_ovf);
    e->last_ovf = 0u;
    if (e->q_n == 0u) {
        e->q_head = 0u;
    }
}

void sb_v5_engine_discard(sb_v5_engine_t *e)
{
    e->stats.discarded += (uint32_t)e->q_n;
    e->q_n = 0u;
    e->q_head = 0u;
}

void sb_v5_engine_status(const sb_v5_engine_t *e, uint8_t *fpga_errors, uint8_t *mcu_errors)
{
    const sb_fpga_link_stats_t *ls = &e->link.stats;
    uint8_t f = 0u;
    uint8_t m = 0u;

    if (ls->bad_sync != 0u || ls->bad_len != 0u || ls->bad_crc != 0u) f |= SB_FPGA_ERROR_LINK_FRAME;
    if (ls->ctrl_bad != 0u || ls->ack_rejected != 0u) f |= SB_FPGA_ERROR_CONTROL;
    if (ls->fpga_dropped != 0u) f |= SB_FPGA_ERROR_DROPPED;
    if (ls->resyncs != 0u) f |= SB_FPGA_ERROR_LINK_OTHER;
    if (e->ctl.state_valid) {
        const uint8_t cap = e->ctl.cap_status;
        if (cap & SB_FSTATUS_RATE_ERR) f |= SB_FPGA_ERROR_RATE;
        if (cap & SB_FSTATUS_BUS_STUCK) f |= SB_FPGA_ERROR_BUS_STUCK;
        if (cap & SB_FSTATUS_FRAME_ERR) f |= SB_FPGA_ERROR_CAPTURE;
        if (cap & SB_FSTATUS_DROPPED) f |= SB_FPGA_ERROR_DROPPED;
    }
    if (!e->frame_seen || e->bad_streak >= SB_V5_BAD_STREAK_UNAVAILABLE) f |= SB_FPGA_ERROR_UNKNOWN;
    if (e->parser.stats.resyncs != 0u || e->stats.overrun != 0u) m |= SB_MCU_ERROR_RECORDS;
    if (fpga_errors != NULL) *fpga_errors = f;
    if (mcu_errors != NULL) *mcu_errors = m;
}
