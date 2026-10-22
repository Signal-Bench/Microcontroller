#include "signalbench_link_records.h"

#include <string.h>

#define SB_FRAME_HDR_LEN SB_WIRE_HEADER_LEN
#define SB_FRAME_FLAG_OVERFLOW 0x01u
#define SB_FRAME_FLAG_DROPPED  0x02u

static uint32_t get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

void sb_link_rec_parser_init(sb_link_rec_parser_t *p)
{
    if (p != NULL) {
        memset(p, 0, sizeof(*p));
    }
}

void sb_link_rec_parser_reset(sb_link_rec_parser_t *p)
{
    if (p != NULL) {
        p->fill = 0u;
        p->locked = false;
    }
}

bool sb_can_rec_decode(const uint8_t rec[SB_CAN_REC_LEN], sb_can_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_CAN_REC_START || rec[SB_CAN_REC_LEN - 1u] != SB_CAN_REC_END) {
        return false;
    }
    out->flags = rec[1];
    out->id = get_be32(&rec[2]) & 0x1FFFFFFFu;
    out->dropped = (rec[6] & SB_CAN_REC_DROPPED) != 0u;
    out->dlc = (uint8_t)(rec[6] & SB_CAN_REC_DLC_MASK);
    memcpy(out->data, &rec[7], SB_CAN_MAX_DATA);
    out->timestamp = get_be32(&rec[15]);
    return true;
}

bool sb_uart_rec_decode(const uint8_t rec[SB_UART_REC_LEN], sb_uart_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_UART_REC_START || rec[SB_UART_REC_LEN - 1u] != SB_UART_REC_END) {
        return false;
    }
    out->chan = (uint8_t)(rec[1] >> SB_UART_REC_CHAN_SHIFT);
    out->framing_err = (rec[1] & SB_UART_REC_FERR) != 0u;
    out->brk = (rec[1] & SB_UART_REC_BRK) != 0u;
    out->dropped = (rec[1] & SB_UART_REC_DROPPED) != 0u;
    out->data = rec[2];
    out->timestamp = get_be32(&rec[3]);
    return true;
}

bool sb_ctr_rec_decode(const uint8_t rec[SB_CTR_REC_LEN], sb_ctr_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_CTR_REC_START || rec[SB_CTR_REC_LEN - 1u] != SB_CTR_REC_END) {
        return false;
    }
    out->level = (rec[1] & SB_CTR_REC_LEVEL) != 0u;
    out->dropped = (rec[1] & SB_CTR_REC_DROPPED) != 0u;
    out->rise = get_be32(&rec[2]);
    out->timestamp = get_be32(&rec[6]);
    out->glitch = rec[10];
    return true;
}

// Length selected by a start marker; 0 = not a start marker.
static uint8_t rec_len_for(uint8_t start)
{
    switch (start) {
    case SB_CAN_REC_START:
        return (uint8_t)SB_CAN_REC_LEN;
    case SB_UART_REC_START:
        return (uint8_t)SB_UART_REC_LEN;
    case SB_CTR_REC_START:
        return (uint8_t)SB_CTR_REC_LEN;
    default:
        return 0u;
    }
}

// End marker matching a start marker (only called after rec_len_for() != 0).
static uint8_t rec_end_for(uint8_t start)
{
    switch (start) {
    case SB_CAN_REC_START:
        return (uint8_t)SB_CAN_REC_END;
    case SB_UART_REC_START:
        return (uint8_t)SB_UART_REC_END;
    default:
        return (uint8_t)SB_CTR_REC_END;
    }
}

static void lose_lock(sb_link_rec_parser_t *p)
{
    if (p->locked) {
        p->locked = false;
        p->stats.resyncs++;
    }
}

static void consume_front(sb_link_rec_parser_t *p, uint8_t n)
{
    p->fill = (uint8_t)(p->fill - n);
    if (p->fill > 0u) {
        memmove(p->buf, &p->buf[n], p->fill);
    }
}

// Discard buf[0] and then everything up to the next start marker.
static void drop_to_next_marker(sb_link_rec_parser_t *p)
{
    uint8_t drop = 1u;

    while (drop < p->fill && rec_len_for(p->buf[drop]) == 0u) {
        drop++;
    }
    p->stats.skipped_bytes += drop;
    consume_front(p, drop);
}

// Turn as much of buf into records as possible.
static void process(sb_link_rec_parser_t *p, sb_link_rec_out_t *out)
{
    while (p->fill > 0u) {
        const uint8_t len = rec_len_for(p->buf[0]);

        if (len == 0u) {
            lose_lock(p);
            drop_to_next_marker(p);
            continue;
        }
        if (p->fill < len) {
            break;
        }
        if (p->buf[len - 1u] != rec_end_for(p->buf[0])) {
            lose_lock(p);
            drop_to_next_marker(p);
            continue;
        }
        if (len == SB_CAN_REC_LEN) {
            if (out->can_n >= out->can_cap) {
                break;
            }
            (void)sb_can_rec_decode(p->buf, &out->can[out->can_n++]);
            p->stats.can_records++;
        } else if (len == SB_UART_REC_LEN) {
            if (out->uart_n >= out->uart_cap) {
                break;
            }
            (void)sb_uart_rec_decode(p->buf, &out->uart[out->uart_n++]);
            p->stats.uart_records++;
        } else {
            if (out->ctr_n >= out->ctr_cap) {
                break;
            }
            (void)sb_ctr_rec_decode(p->buf, &out->ctr[out->ctr_n++]);
            p->stats.ctr_records++;
        }
        p->locked = true;
        consume_front(p, len);
    }
}

// Records of one type that one input byte can complete at most: one, or (after a
// resync inside a buffered window of up to SB_LINK_REC_MAX_LEN bytes) up to
// MAX_LEN / LEN + 1.
#define FEED_CAN_HEADROOM  1u
#define FEED_UART_HEADROOM ((SB_LINK_REC_MAX_LEN / SB_UART_REC_LEN) + 1u)
#define FEED_CTR_HEADROOM  ((SB_LINK_REC_MAX_LEN / SB_CTR_REC_LEN) + 1u)

size_t sb_link_rec_feed(sb_link_rec_parser_t *p, const uint8_t *data, size_t len, sb_link_rec_out_t *out)
{
    size_t i = 0u;

    if (p == NULL || out == NULL || (data == NULL && len > 0u) ||
        (out->can == NULL && out->can_cap > 0u) || (out->uart == NULL && out->uart_cap > 0u) ||
        (out->ctr == NULL && out->ctr_cap > 0u)) {
        return 0u;
    }
    out->can_n = 0u;
    out->uart_n = 0u;
    out->ctr_n = 0u;

    while (i < len &&
           (out->can_cap - out->can_n) >= FEED_CAN_HEADROOM &&
           (out->uart_cap - out->uart_n) >= FEED_UART_HEADROOM &&
           (out->ctr_cap - out->ctr_n) >= FEED_CTR_HEADROOM) {
        const uint8_t b = data[i++];

        if (p->fill == 0u && rec_len_for(b) == 0u) {
            // Only a start marker can begin a record.
            lose_lock(p);
            p->stats.skipped_bytes++;
            continue;
        }
        p->buf[p->fill++] = b;
        process(p, out);
    }
    return i;
}

uint8_t sb_can_rec_data_len(const sb_can_record_t *r)
{
    if (r == NULL || (r->flags & SB_CAN_REC_FLAG_RTR) != 0u) {
        return 0u;
    }
    return (r->dlc > SB_CAN_MAX_DATA) ? (uint8_t)SB_CAN_MAX_DATA : r->dlc;
}

size_t sb_can_group_len(const sb_can_record_t *r)
{
    return sb_can_rec_data_len(r);
}

size_t sb_can_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                           const sb_can_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    if (n_packed == NULL) return 0u;
    *n_packed = 0u;
    if (out == NULL || (recs == NULL && n != 0u) || out_max < SB_FRAME_HDR_LEN ||
        (n == 0u && overflow_records == 0u && !link_dropped)) return 0u;
    if (out_max > SB_WIRE_MAX_FRAME_LEN) out_max = SB_WIRE_MAX_FRAME_LEN;
    size_t len = SB_FRAME_HDR_LEN;
    size_t packed = 0u;
    uint8_t flags = (overflow_records || link_dropped) ? SB_FRAME_FLAG_DROPPED : 0u;
    uint8_t fpga_errors = 0u;
    while (packed < n) {
        const sb_can_record_t *r = &recs[packed];
        const size_t count = sb_can_rec_data_len(r);
        if (len + count > out_max) break;
        memcpy(out + len, r->data, count);
        len += count;
        if (r->dropped) flags |= SB_FRAME_FLAG_DROPPED;
        if ((r->flags & 0x07u) != 0u) fpga_errors |= SB_FPGA_ERROR_CAPTURE;
        packed++;
    }
    if (packed == 0u && n != 0u) return 0u;
    if (!sb_wire_write_header(out, len, SB_CAN_TRANSPORT, flags, seq)) return 0u;
    out[1] |= fpga_errors | (flags ? SB_FPGA_ERROR_DROPPED : 0u);
    *n_packed = packed;
    return len;
}

size_t sb_uart_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                            const uint32_t baud[SB_UART_CHANNELS],
                            const sb_uart_record_t *recs, size_t n,
                            uint16_t overflow_records, size_t *n_packed)
{
    (void)baud; // Channel/baud/timestamps are internal and never sent in values.
    if (n_packed == NULL) return 0u;
    *n_packed = 0u;
    if (out == NULL || (recs == NULL && n != 0u) || out_max < SB_FRAME_HDR_LEN ||
        (n == 0u && overflow_records == 0u)) return 0u;
    if (out_max > SB_WIRE_MAX_FRAME_LEN) out_max = SB_WIRE_MAX_FRAME_LEN;
    size_t len = SB_FRAME_HDR_LEN;
    size_t used = 0u;
    uint8_t flags = overflow_records ? SB_FRAME_FLAG_DROPPED : 0u;
    uint8_t fpga_errors = 0u;
    while (used < n && len < out_max) {
        const sb_uart_record_t *r = &recs[used++];
        out[len++] = r->data;
        if (r->dropped) flags |= SB_FRAME_FLAG_DROPPED;
        if (r->framing_err || r->brk) fpga_errors |= SB_FPGA_ERROR_CAPTURE;
    }
    if (used == 0u && n != 0u) return 0u;
    if (!sb_wire_write_header(out, len, SB_UART_TRANSPORT, flags, seq)) return 0u;
    out[1] |= fpga_errors | (flags ? SB_FPGA_ERROR_DROPPED : 0u);
    *n_packed = used;
    return len;
}

size_t sb_ctr_encode_frame(uint8_t *out, size_t out_max, uint16_t seq,
                           const sb_ctr_record_t *recs, size_t n,
                           bool link_dropped, size_t *n_packed)
{
    if (n_packed == NULL) return 0u;
    *n_packed = 0u;
    if (out == NULL || recs == NULL || n == 0u || out_max < SB_CTR_FRAME_MIN_LEN) return 0u;
    if (out_max > SB_WIRE_MAX_FRAME_LEN) out_max = SB_WIRE_MAX_FRAME_LEN;
    size_t len = SB_FRAME_HDR_LEN;
    size_t packed = 0u;
    uint8_t flags = link_dropped ? SB_FRAME_FLAG_DROPPED : 0u;
    while (packed < n && len < out_max) {
        const sb_ctr_record_t *r = &recs[packed++];
        // One sampled digital state, bit 1 = P1.10; no edge-count metadata.
        out[len++] = r->level ? SB_DIO_PROBE2_MASK : 0u;
        if (r->dropped) flags |= SB_FRAME_FLAG_DROPPED;
    }
    if (!sb_wire_write_header(out, len, SB_DIO_TRANSPORT, flags, seq)) return 0u;
    if (flags) out[1] |= SB_FPGA_ERROR_DROPPED;
    *n_packed = packed;
    return len;
}
