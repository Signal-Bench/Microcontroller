#include "signalbench_rec_pipeline.h"

#include <string.h>

static const uint8_t k_kind_protocol[SB_REC_KIND_COUNT] = {
    [SB_REC_KIND_CAN] = SB_CAN_TRANSPORT,
    [SB_REC_KIND_UART] = SB_UART_TRANSPORT,
    [SB_REC_KIND_DIO] = SB_DIO_TRANSPORT,
    [SB_REC_KIND_CTR] = SB_DIO_TRANSPORT,
    [SB_REC_KIND_I2C] = SB_I2C_TRANSPORT,
    [SB_REC_KIND_SPI] = SB_SPI_TRANSPORT,
};

#define LINK_DROPPED_ALL 0x1Fu   // protocols 0..4

void sb_rec_pipe_init(sb_rec_pipe_t *p)
{
    if (p == NULL) {
        return;
    }
    memset(p, 0, sizeof(*p));
    p->was_ready = true;
    sb_link_rec_parser_init(&p->parser);
    sb_seg_init(&p->i2c_asm, SB_SEG_I2C);
    sb_seg_init(&p->spi_asm, SB_SEG_SPI);
}

void sb_rec_pipe_resync(sb_rec_pipe_t *p, bool lost)
{
    if (p == NULL) {
        return;
    }
    sb_link_rec_parser_reset(&p->parser);
    if (lost) {
        p->link_dropped = LINK_DROPPED_ALL;
    }
}

void sb_rec_pipe_set_ready(sb_rec_pipe_t *p, bool ready)
{
    if (p == NULL) {
        return;
    }
    if (ready && !p->was_ready) {
        // New subscriber (or the old one back): loss from before is not its loss.
        p->stats.loss_unreported += p->drop_records + ((p->link_dropped != 0u) ? 1u : 0u);
        p->drop_records = 0u;
        p->link_dropped = 0u;
    }
    p->was_ready = ready;
}

void sb_rec_pipe_mode_changed(sb_rec_pipe_t *p)
{
    if (p != NULL) {
        p->link_dropped = 0u;
    }
}

bool sb_rec_pipe_has_work(const sb_rec_pipe_t *p)
{
    return p != NULL && (sb_rec_pipe_queued(p) != 0u || sb_rec_pipe_pending(p) != 0u || p->drop_records != 0u);
}

size_t sb_rec_pipe_queued(const sb_rec_pipe_t *p)
{
    size_t n = 0u;
    if (p != NULL) {
        for (size_t k = 0u; k < SB_REC_KIND_COUNT; k++) {
            n += p->count[k];
        }
    }
    return n;
}

size_t sb_rec_pipe_pending(const sb_rec_pipe_t *p)
{
    return (p != NULL) ? sb_seg_pending(&p->i2c_asm) + sb_seg_pending(&p->spi_asm) : 0u;
}

bool sb_rec_pipe_ingest(sb_rec_pipe_t *p, const uint8_t *payload, size_t len,
                        uint32_t dropped_delta, bool link_dropped, uint32_t now_ms)
{
    if (p == NULL || (payload == NULL && len > 0u) || sb_rec_pipe_queued(p) != 0u) {
        // The caller reads only once every queue is empty; anything else is a bug.
        if (p != NULL) {
            p->stats.overrun++;
        }
        return false;
    }
    if (dropped_delta != 0u) {
        p->drop_records += dropped_delta;
        p->stats.fpga_dropped_total += dropped_delta;
        p->link_dropped = LINK_DROPPED_ALL;
    }
    if (link_dropped) {
        p->link_dropped = LINK_DROPPED_ALL;
    }

    sb_link_rec_out_t out = {
        .can = p->can_q,   .can_cap = SB_REC_CAN_CAP,
        .uart = p->uart_q, .uart_cap = SB_REC_UART_CAP,
        .ctr = p->ctr_q,   .ctr_cap = SB_REC_CTR_CAP,
        .i2c = p->i2c_q,   .i2c_cap = SB_REC_I2C_CAP,
        .spi = p->spi_q,   .spi_cap = SB_REC_SPI_CAP,
        .dio = p->dio_q,   .dio_cap = SB_REC_DIO_CAP,
    };
    const size_t used = sb_link_rec_feed(&p->parser, payload, len, &out);
    for (size_t k = 0u; k < SB_REC_KIND_COUNT; k++) {
        p->head[k] = 0u;
    }
    p->count[SB_REC_KIND_CAN] = out.can_n;
    p->count[SB_REC_KIND_UART] = out.uart_n;
    p->count[SB_REC_KIND_DIO] = out.dio_n;
    p->count[SB_REC_KIND_CTR] = out.ctr_n;
    p->count[SB_REC_KIND_I2C] = out.i2c_n;
    p->count[SB_REC_KIND_SPI] = out.spi_n;
    if (out.i2c_n > 0u) {
        p->last_seg_ms[0] = now_ms;
    }
    if (out.spi_n > 0u) {
        p->last_seg_ms[1] = now_ms;
    }
    if (used < len) {
        // Cannot happen with the capacities above; count it if it does.
        p->stats.overrun++;
        sb_link_rec_parser_reset(&p->parser);
        return false;
    }
    return true;
}

void sb_rec_pipe_discard(sb_rec_pipe_t *p)
{
    if (p == NULL) {
        return;
    }
    p->stats.no_client += (uint32_t)sb_rec_pipe_queued(p);
    for (size_t k = 0u; k < SB_REC_KIND_COUNT; k++) {
        p->count[k] = 0u;
    }
    p->stats.no_client += (uint32_t)sb_seg_discard(&p->i2c_asm);
    p->stats.no_client += (uint32_t)sb_seg_discard(&p->spi_asm);
    // No subscriber: the next ready send is a (re)connect and clears stale loss.
    p->was_ready = false;
}

static size_t out_max_of(const sb_rec_pipe_io_t *io)
{
    size_t m = SB_WIRE_MAX_FRAME_LEN;
    if (io->max_len != NULL) {
        const size_t v = io->max_len(io->ctx);
        if (v < m) {
            m = v;
        }
    }
    return m;
}

static uint16_t overflow_value(const sb_rec_pipe_t *p)
{
    return (p->drop_records > 0xFFFFu) ? 0xFFFFu : (uint16_t)p->drop_records;
}

// Encode one notification of `kind` from the queue head. *seg_commit tells the caller
// to adopt p->scratch as the assembler (I2C/SPI). Returns the length (0 = none).
static size_t encode_kind(sb_rec_pipe_t *p, sb_rec_kind_t kind, size_t out_max, uint16_t ovf,
                          bool flush, const sb_rec_pipe_io_t *io, size_t *packed)
{
    const size_t h = p->head[kind];
    const size_t c = p->count[kind];
    const bool ld = (p->link_dropped & (uint8_t)(1u << k_kind_protocol[kind])) != 0u;

    switch (kind) {
    case SB_REC_KIND_CAN:
        return sb_can_encode_frame(p->tx, out_max, &p->can_q[h], c, ovf, ld, packed);
    case SB_REC_KIND_UART:
        return sb_uart_encode_frame(p->tx, out_max, io->baud, &p->uart_q[h], c, ovf, ld, packed);
    case SB_REC_KIND_DIO:
        return sb_dio_encode_frame(p->tx, out_max, &p->dio_q[h], c, ovf, ld, packed);
    case SB_REC_KIND_CTR:
        return sb_ctr_encode_frame(p->tx, out_max, &p->ctr_q[h], c, ovf, ld, packed);
    case SB_REC_KIND_I2C:
        p->scratch = p->i2c_asm;
        return sb_i2c_encode_frame(p->tx, out_max, &p->scratch, &p->i2c_q[h], c, ovf, ld, flush, packed);
    case SB_REC_KIND_SPI:
        p->scratch = p->spi_asm;
        return sb_spi_encode_frame(p->tx, out_max, &p->scratch, &p->spi_q[h], c, ovf, ld, flush,
                                   io->spi_mode, packed);
    case SB_REC_KIND_COUNT:
    default:
        *packed = 0u;
        return 0u;
    }
}

// Header + Overflow TLV only (no records to carry the pending drops).
static size_t encode_overflow_only(uint8_t *out, size_t out_max, uint8_t protocol, uint16_t ovf)
{
    const size_t len = SB_WIRE_HEADER_LEN + SB_WIRE_OVERFLOW_TLV_LEN;
    if (ovf == 0u || out_max < len) {
        return 0u;
    }
    out[SB_WIRE_HEADER_LEN] = SB_WIRE_TLV_OVERFLOW;
    out[SB_WIRE_HEADER_LEN + 1u] = 2u;
    out[SB_WIRE_HEADER_LEN + 2u] = (uint8_t)(ovf & 0xFFu);
    out[SB_WIRE_HEADER_LEN + 3u] = (uint8_t)(ovf >> 8);
    if (!sb_wire_write_header(out, len, protocol, (uint8_t)(SB_WIRE_FLAG_OVERFLOW | SB_WIRE_FLAG_DROPPED))) {
        return 0u;
    }
    out[SB_WIRE_FPGA_ERR_OFFSET] |= SB_FPGA_ERROR_DROPPED;
    return len;
}

static void commit(sb_rec_pipe_t *p, sb_rec_kind_t kind, size_t packed)
{
    p->head[kind] += packed;
    p->count[kind] -= packed;
    if (kind == SB_REC_KIND_I2C) {
        p->i2c_asm = p->scratch;
    } else if (kind == SB_REC_KIND_SPI) {
        p->spi_asm = p->scratch;
    }
}

bool sb_rec_pipe_send(sb_rec_pipe_t *p, uint32_t now_ms, const sb_rec_pipe_io_t *io)
{
    static const sb_rec_kind_t order[SB_REC_KIND_COUNT] = {
        SB_REC_KIND_CAN, SB_REC_KIND_UART, SB_REC_KIND_DIO,
        SB_REC_KIND_CTR, SB_REC_KIND_I2C, SB_REC_KIND_SPI,
    };

    if (p == NULL || io == NULL || io->tx == NULL || io->baud == NULL) {
        return false;
    }
    if (io->ready != NULL && !io->ready(io->ctx)) {
        // Subscriber went away / never there: discard, the FPGA data is acked anyway.
        sb_rec_pipe_discard(p);
        return true;
    }
    const uint32_t notifications_before = p->stats.notifications;

    if (io->spi_mode != p->spi_mode) {
        // A confirmed SET_SPI_CFG changed CPOL/CPHA: the open SPI segment was captured
        // under the old mode, so write it with that mode before anything newer.
        if (sb_seg_pending(&p->spi_asm) > 0u && io->forwarded != NULL &&
            !io->forwarded(io->ctx, SB_SPI_TRANSPORT)) {
            p->stats.filtered += (uint32_t)sb_seg_discard(&p->spi_asm);
        } else if (sb_seg_pending(&p->spi_asm) > 0u) {
            const uint16_t ovf = overflow_value(p);
            const bool ld = (p->link_dropped & (uint8_t)(1u << SB_SPI_TRANSPORT)) != 0u;
            size_t packed = 0u;
            p->scratch = p->spi_asm;
            const size_t len = sb_spi_encode_frame(p->tx, out_max_of(io), &p->scratch, NULL, 0u, ovf, ld,
                                                   true, p->spi_mode, &packed);
            if (len == 0u) {
                p->stats.mtu_too_small++;
                return false;
            }
            if (!io->tx(io->ctx, p->tx, len)) {
                return false;                  // retried as is, still under the old mode
            }
            p->spi_asm = p->scratch;
            p->stats.notifications++;
            p->drop_records = (ovf >= p->drop_records) ? 0u : (p->drop_records - ovf);
            p->link_dropped &= (uint8_t)~(1u << SB_SPI_TRANSPORT);
        }
        p->spi_mode = (uint8_t)(io->spi_mode & SB_SPI_ST_MODE_MASK);
    }

    for (size_t oi = 0u; oi < SB_REC_KIND_COUNT; oi++) {
        const sb_rec_kind_t kind = order[oi];
        const uint8_t protocol = k_kind_protocol[kind];
        sb_seg_asm_t *seg = (kind == SB_REC_KIND_I2C) ? &p->i2c_asm :
                            (kind == SB_REC_KIND_SPI) ? &p->spi_asm : NULL;
        const bool flush = seg != NULL &&
                           (uint32_t)(now_ms - p->last_seg_ms[kind == SB_REC_KIND_I2C ? 0 : 1]) >=
                               SB_SEG_IDLE_FLUSH_MS;

        if (p->count[kind] == 0u && (seg == NULL || !flush || sb_seg_pending(seg) == 0u)) {
            continue;
        }
        if (io->forwarded != NULL && !io->forwarded(io->ctx, protocol)) {
            // Intentional filtering consumes the records without marking capture loss.
            p->stats.filtered += (uint32_t)p->count[kind];
            p->count[kind] = 0u;
            if (seg != NULL) {
                p->stats.filtered += (uint32_t)sb_seg_discard(seg);
            }
            // The loss mark would otherwise surface on this protocol's first notification
            // after the filter changes, long after (and unrelated to) the loss.
            p->link_dropped &= (uint8_t)~(1u << protocol);
            continue;
        }
        for (;;) {
            size_t packed = 0u;
            const uint16_t ovf = overflow_value(p);
            const size_t len = encode_kind(p, kind, out_max_of(io), ovf, flush, io, &packed);

            if (len == 0u) {
                if (seg != NULL && packed > 0u) {
                    commit(p, kind, packed);   // absorbed into the open segment
                    if (p->count[kind] == 0u) break;
                    continue;
                }
                if (p->count[kind] == 0u) {
                    break;                     // segment flush with nothing to write
                }
                p->stats.mtu_too_small++;
                return false;
            }
            if (!io->tx(io->ctx, p->tx, len)) {
                return false;                  // nothing committed: retried as is
            }
            commit(p, kind, packed);
            p->stats.sent[kind] += (uint32_t)packed;
            p->stats.notifications++;
            p->drop_records = (ovf >= p->drop_records) ? 0u : (p->drop_records - ovf);
            p->link_dropped &= (uint8_t)~(1u << protocol);
            if (p->count[kind] == 0u && (seg == NULL || !flush || sb_seg_pending(seg) == 0u)) {
                break;
            }
        }
    }

    if (p->drop_records != 0u && p->stats.notifications == notifications_before &&
        sb_rec_pipe_pending(p) == 0u) {
        // Drops with nothing to ride on (no records reached the ESP, or all were filtered).
        const uint8_t sel = (io->selected != NULL) ? io->selected(io->ctx) : SB_BUS_NONE;
        const uint8_t protocol = (sel <= SB_UART_TRANSPORT) ? sel : (uint8_t)SB_BUS_NONE;
        const uint16_t ovf = overflow_value(p);
        const size_t len = encode_overflow_only(p->tx, out_max_of(io), protocol, ovf);
        if (len == 0u) {
            p->stats.mtu_too_small++;
            return false;
        }
        if (!io->tx(io->ctx, p->tx, len)) {
            return false;
        }
        p->stats.notifications++;
        p->stats.overflow_only++;
        p->drop_records = (ovf >= p->drop_records) ? 0u : (p->drop_records - ovf);
        if (protocol <= SB_UART_TRANSPORT) {
            p->link_dropped &= (uint8_t)~(1u << protocol);
        }
    }
    return true;
}
