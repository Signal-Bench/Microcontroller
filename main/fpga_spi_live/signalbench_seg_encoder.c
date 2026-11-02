#include "signalbench_seg_encoder.h"

#include <string.h>

#define TS_TLV_LEN      6u   // type, length, u32
#define STATUS_TLV_LEN  3u

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)(v >> 24);
}

void sb_seg_init(sb_seg_asm_t *a, sb_seg_proto_t proto)
{
    if (a != NULL) {
        memset(a, 0, sizeof(*a));
        a->proto = proto;
    }
}

size_t sb_seg_discard(sb_seg_asm_t *a)
{
    if (a == NULL) {
        return 0u;
    }
    const size_t n = a->npend;
    a->npend = 0u;
    a->active = false;
    a->cont_prev = false;
    return n;
}

size_t sb_seg_pending(const sb_seg_asm_t *a)
{
    return (a != NULL) ? a->npend : 0u;
}

sb_seg_entry_t sb_seg_entry_from_i2c(const sb_i2c_record_t *r)
{
    sb_seg_entry_t e = {0};
    if (r == NULL) {
        return e;
    }
    const uint8_t f = r->flags;
    const bool valid = (f & SB_I2C_REC_F_VALID) != 0u;
    const bool partial = (f & SB_I2C_REC_F_PARTIAL) != 0u;

    e.ts = r->timestamp;
    e.d0 = r->data;
    e.nbits = 8u;
    e.ev = (uint8_t)(((f & SB_I2C_REC_F_START) != 0u ? SB_SEG_EV_BEGIN : 0u) |
                     ((f & SB_I2C_REC_F_RSTART) != 0u ? SB_SEG_EV_RSTART : 0u) |
                     ((f & SB_I2C_REC_F_STOP) != 0u ? SB_SEG_EV_END : 0u) |
                     ((f & SB_I2C_REC_F_TIMEOUT) != 0u ? SB_SEG_EV_TIMEOUT : 0u) |
                     ((f & SB_REC_DROPPED) != 0u ? SB_SEG_EV_DROPPED : 0u) |
                     (partial ? SB_SEG_EV_PARTIAL : 0u) |
                     ((valid || partial) ? SB_SEG_EV_BYTE : 0u) |
                     ((valid && (f & SB_I2C_REC_F_ACK) != 0u) ? SB_SEG_EV_ACK : 0u));
    return e;
}

sb_seg_entry_t sb_seg_entry_from_spi(const sb_spi_record_t *r)
{
    sb_seg_entry_t e = {0};
    if (r == NULL) {
        return e;
    }
    const uint8_t f = r->flags;
    const bool partial = (f & SB_SPI_REC_F_PARTIAL) != 0u && r->nbits >= 1u && r->nbits <= 7u;
    const bool byte = (f & SB_SPI_REC_F_VALID) != 0u || partial;

    e.ts = r->timestamp;
    e.d0 = r->mosi;
    e.d1 = r->miso;
    e.nbits = byte ? (partial ? r->nbits : 8u) : 0u;
    e.ev = (uint8_t)(((f & SB_SPI_REC_F_CS_START) != 0u ? SB_SEG_EV_BEGIN : 0u) |
                     ((f & SB_SPI_REC_F_CS_END) != 0u ? SB_SEG_EV_END : 0u) |
                     ((f & SB_REC_DROPPED) != 0u ? SB_SEG_EV_DROPPED : 0u) |
                     (partial ? SB_SEG_EV_PARTIAL : 0u) |
                     (byte ? SB_SEG_EV_BYTE : 0u));
    return e;
}

// ---------------------------------------------------------------------------
// Group geometry over the first m pending entries
// ---------------------------------------------------------------------------

static size_t seg_bytes(const sb_seg_asm_t *a, size_t m)
{
    size_t nb = 0u;
    for (size_t i = 0u; i < m; i++) {
        if ((a->pend[i].ev & SB_SEG_EV_BYTE) != 0u) {
            nb++;
        }
    }
    return nb;
}

// A continuation (cont_prev) never starts at a START: a START / CS fall that follows a
// cont_next segment is preceded by an empty closing group (emit_close), so the two never
// share a segment.
static bool seg_starts_at_start(const sb_seg_asm_t *a, size_t m)
{
    return m > 0u && !a->cont_prev && (a->pend[0].ev & (SB_SEG_EV_BEGIN | SB_SEG_EV_RSTART)) != 0u;
}

static bool seg_has_addr(const sb_seg_asm_t *a, size_t m)
{
    return a->proto == SB_SEG_I2C && seg_starts_at_start(a, m) && (a->pend[0].ev & SB_SEG_EV_BYTE) != 0u;
}

// Last byte-carrying entry among the first m, or NULL.
static const sb_seg_entry_t *seg_last_byte(const sb_seg_asm_t *a, size_t m)
{
    for (size_t i = m; i > 0u; i--) {
        if ((a->pend[i - 1u].ev & SB_SEG_EV_BYTE) != 0u) {
            return &a->pend[i - 1u];
        }
    }
    return NULL;
}

static bool seg_partial(const sb_seg_asm_t *a, size_t m)
{
    const sb_seg_entry_t *last = seg_last_byte(a, m);
    return last != NULL && (last->ev & SB_SEG_EV_PARTIAL) != 0u;
}

static size_t group_len(const sb_seg_asm_t *a, size_t m)
{
    const size_t nb = seg_bytes(a, m);

    if (a->proto == SB_SEG_I2C) {
        const size_t has_addr = seg_has_addr(a, m) ? 1u : 0u;
        const size_t nd = nb - has_addr;
        return TS_TLV_LEN + (has_addr != 0u ? 3u : 0u) + (nd > 0u ? 2u + nd : 0u) +
               2u + ((nb + 7u) / 8u) + STATUS_TLV_LEN;
    }
    return TS_TLV_LEN + (2u + nb) + (2u + nb) + STATUS_TLV_LEN + (seg_partial(a, m) ? 3u : 0u);
}

// Write the group for the first m pending entries, then drop them. cont_next: the
// transaction continues in a later segment (which then carries cont_prev).
static size_t emit(sb_seg_asm_t *a, size_t m, bool cont_next, uint8_t spi_mode,
                   uint8_t *out, bool *dropped)
{
    const sb_seg_entry_t *first = &a->pend[0];
    const sb_seg_entry_t *last = &a->pend[m - 1u];
    const bool at_start = seg_starts_at_start(a, m);
    const bool partial = seg_partial(a, m);
    const bool drop = (first->ev & SB_SEG_EV_DROPPED) != 0u;
    size_t k = 0u;

    if (a->proto == SB_SEG_I2C) {
        const bool has_addr = seg_has_addr(a, m);
        size_t start_data = 0u;
        uint8_t status = 0u;

        out[k++] = SB_TLV_I2C_TIMESTAMP;
        out[k++] = 4u;
        put_le32(&out[k], first->ts);
        k += 4u;
        if (has_addr) {
            out[k++] = SB_TLV_I2C_ADDR;
            out[k++] = 1u;
            out[k++] = first->d0;
            start_data = 1u;
        }
        const size_t nb = seg_bytes(a, m);
        const size_t nd = nb - (has_addr ? 1u : 0u);
        if (nd > 0u) {
            out[k++] = SB_TLV_I2C_DATA;
            out[k++] = (uint8_t)nd;
            for (size_t i = start_data; i < m; i++) {
                if ((a->pend[i].ev & SB_SEG_EV_BYTE) != 0u) {
                    out[k++] = a->pend[i].d0;
                }
            }
        }
        const size_t kb = (nb + 7u) / 8u;
        out[k++] = SB_TLV_I2C_ACK;
        out[k++] = (uint8_t)kb;
        memset(&out[k], 0, kb);
        size_t bit = 0u;
        for (size_t i = 0u; i < m; i++) {
            if ((a->pend[i].ev & SB_SEG_EV_BYTE) != 0u) {
                if ((a->pend[i].ev & SB_SEG_EV_ACK) != 0u) {
                    out[k + bit / 8u] |= (uint8_t)(1u << (bit % 8u));
                }
                bit++;
            }
        }
        k += kb;
        if (at_start && (first->ev & SB_SEG_EV_BEGIN) != 0u) status |= SB_I2C_ST_START;
        if (at_start && (first->ev & SB_SEG_EV_RSTART) != 0u) status |= SB_I2C_ST_RSTART;
        if ((last->ev & SB_SEG_EV_END) != 0u) status |= SB_I2C_ST_STOP;
        if ((last->ev & SB_SEG_EV_TIMEOUT) != 0u) status |= SB_I2C_ST_TIMEOUT;
        if (cont_next) status |= SB_I2C_ST_CONT_NEXT;
        if (drop) status |= SB_I2C_ST_DROPPED;
        if (partial) status |= SB_I2C_ST_PARTIAL;
        if (a->cont_prev) status |= SB_I2C_ST_CONT_PREV;
        out[k++] = SB_TLV_I2C_STATUS;
        out[k++] = 1u;
        out[k++] = status;
    } else {
        const size_t nb = seg_bytes(a, m);
        uint8_t status = (uint8_t)(spi_mode & SB_SPI_ST_MODE_MASK);

        out[k++] = SB_TLV_SPI_TIMESTAMP;
        out[k++] = 4u;
        put_le32(&out[k], first->ts);
        k += 4u;
        out[k++] = SB_TLV_SPI_MOSI;
        out[k++] = (uint8_t)nb;
        for (size_t i = 0u; i < m; i++) {
            if ((a->pend[i].ev & SB_SEG_EV_BYTE) != 0u) out[k++] = a->pend[i].d0;
        }
        out[k++] = SB_TLV_SPI_MISO;
        out[k++] = (uint8_t)nb;
        for (size_t i = 0u; i < m; i++) {
            if ((a->pend[i].ev & SB_SEG_EV_BYTE) != 0u) out[k++] = a->pend[i].d1;
        }
        if (at_start) status |= SB_SPI_ST_CS_START;
        if ((last->ev & SB_SEG_EV_END) != 0u) status |= SB_SPI_ST_CS_END;
        if (cont_next) status |= SB_SPI_ST_CONT_NEXT;
        if (drop) status |= SB_SPI_ST_DROPPED;
        if (partial) status |= SB_SPI_ST_PARTIAL;
        if (a->cont_prev) status |= SB_SPI_ST_CONT_PREV;
        out[k++] = SB_TLV_SPI_STATUS;
        out[k++] = 1u;
        out[k++] = status;
        if (partial) {
            out[k++] = SB_TLV_SPI_NBITS;
            out[k++] = 1u;
            out[k++] = seg_last_byte(a, m)->nbits;
        }
    }

    if (drop) {
        *dropped = true;
    }
    a->npend = (uint16_t)(a->npend - m);
    if (a->npend > 0u) {
        memmove(&a->pend[0], &a->pend[m], (size_t)a->npend * sizeof(a->pend[0]));
    }
    a->cont_prev = cont_next;
    return k;
}

// Closing group of an owed continuation: a segment was written with cont_next (idle flush
// or partial byte while the transaction / CS assertion was open) and the next record
// (re)starts a transaction (START, rSTART, CS fall) instead of continuing it. The status
// byte already sent cannot be taken back, so the continuation is closed by an empty group
// carrying only cont_prev: every cont_next has exactly one matching cont_prev, and the
// new segment still starts clean (START/rSTART bit, I2C address TLV, no cont_prev).
//   I2C: 14 04 <ts> 12 00 13 01 80        SPI: 23 04 <ts> 20 00 21 00 22 01 <80|mode>
// ts = the restarting record's timestamp (where the earlier transaction was seen to end).
#define I2C_CLOSE_GROUP_LEN  (TS_TLV_LEN + 2u + STATUS_TLV_LEN)
#define SPI_CLOSE_GROUP_LEN  (TS_TLV_LEN + 2u + 2u + STATUS_TLV_LEN)

static size_t close_group_len(const sb_seg_asm_t *a)
{
    return (a->proto == SB_SEG_I2C) ? I2C_CLOSE_GROUP_LEN : SPI_CLOSE_GROUP_LEN;
}

static size_t emit_close(sb_seg_asm_t *a, uint32_t ts, uint8_t spi_mode, uint8_t *out)
{
    size_t k = 0u;

    if (a->proto == SB_SEG_I2C) {
        out[k++] = SB_TLV_I2C_TIMESTAMP;
        out[k++] = 4u;
        put_le32(&out[k], ts);
        k += 4u;
        out[k++] = SB_TLV_I2C_ACK;
        out[k++] = 0u;
        out[k++] = SB_TLV_I2C_STATUS;
        out[k++] = 1u;
        out[k++] = SB_I2C_ST_CONT_PREV;
    } else {
        out[k++] = SB_TLV_SPI_TIMESTAMP;
        out[k++] = 4u;
        put_le32(&out[k], ts);
        k += 4u;
        out[k++] = SB_TLV_SPI_MOSI;
        out[k++] = 0u;
        out[k++] = SB_TLV_SPI_MISO;
        out[k++] = 0u;
        out[k++] = SB_TLV_SPI_STATUS;
        out[k++] = 1u;
        out[k++] = (uint8_t)(SB_SPI_ST_CONT_PREV | (spi_mode & SB_SPI_ST_MODE_MASK));
    }
    a->cont_prev = false;
    a->active = false;
    return k;
}

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static sb_seg_entry_t entry_at(const sb_seg_asm_t *a, const void *recs, size_t i)
{
    return (a->proto == SB_SEG_I2C) ? sb_seg_entry_from_i2c(&((const sb_i2c_record_t *)recs)[i])
                                    : sb_seg_entry_from_spi(&((const sb_spi_record_t *)recs)[i]);
}

static size_t seg_encode_frame(uint8_t *out, size_t out_max, sb_seg_asm_t *a,
                               const void *recs, size_t n,
                               uint16_t overflow_records, bool link_dropped, bool flush,
                               uint8_t spi_mode, size_t *n_packed)
{
    size_t consumed = 0u;
    size_t groups = 0u;
    bool full = false;
    bool dropped = false;
    uint8_t flags = 0u;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || a == NULL || (recs == NULL && n > 0u) || out_max < SB_SEG_FRAME_MIN_LEN ||
        a->npend > SB_SEG_MAX_ENTRIES) {
        return 0u;
    }
    if (out_max > SB_WIRE_MAX_FRAME_LEN) {
        out_max = SB_WIRE_MAX_FRAME_LEN;
    }

    size_t len = SB_WIRE_HEADER_LEN;
    if (overflow_records != 0u) {
        out[len++] = SB_WIRE_TLV_OVERFLOW;
        out[len++] = 2u;
        put_le16(&out[len], overflow_records);
        len += 2u;
        flags |= (uint8_t)(SB_WIRE_FLAG_OVERFLOW | SB_WIRE_FLAG_DROPPED);
    }
    if (link_dropped) {
        flags |= SB_WIRE_FLAG_DROPPED;
    }

    // A segment carried from an earlier call may not fit this notification (Overflow
    // TLV now present, smaller MTU): split it at the largest prefix that fits.
    if (a->npend > 0u && len + group_len(a, a->npend) > out_max) {
        size_t m = a->npend - 1u;
        while (m > 0u && len + group_len(a, m) > out_max) {
            m--;
        }
        if (m > 0u) {
            len += emit(a, m, true, spi_mode, &out[len], &dropped);
            groups++;
        }
        full = true;
    }

    while (!full && consumed < n) {
        const sb_seg_entry_t e = entry_at(a, recs, consumed);
        const bool boundary = (e.ev & (SB_SEG_EV_BEGIN | SB_SEG_EV_RSTART | SB_SEG_EV_DROPPED)) != 0u;

        if (a->npend > 0u && boundary) {
            // START / repeated START / CS fall / loss: the open segment ends before e.
            len += emit(a, a->npend, false, spi_mode, &out[len], &dropped);
            groups++;
        }
        if (a->npend >= SB_SEG_MAX_ENTRIES) {
            // Unreachable while the fit rule below holds; never overrun pend.
            len += emit(a, a->npend, true, spi_mode, &out[len], &dropped);
            groups++;
        }
        if (a->npend == 0u && a->cont_prev && (e.ev & (SB_SEG_EV_BEGIN | SB_SEG_EV_RSTART)) != 0u) {
            // A cont_next segment is owed its continuation, but e restarts: close it.
            if (len + close_group_len(a) > out_max) {
                full = true;
                break;
            }
            len += emit_close(a, e.ts, spi_mode, &out[len]);
            groups++;
        }
        // Otherwise a continuation keeps cont_prev even when e carries the dropped bit:
        // records were lost inside the open transaction, which the segment still continues
        // (status cont_prev | dropped).
        a->pend[a->npend] = e;
        if (len + group_len(a, (size_t)a->npend + 1u) > out_max) {
            if (a->npend > 0u) {
                // Notification full: the segment continues with e in the next one.
                len += emit(a, a->npend, true, spi_mode, &out[len], &dropped);
                groups++;
            }
            full = true;
            break;
        }
        a->npend++;
        consumed++;
        // Open until STOP / timeout / CS rise. Any record opens it, not only START / CS
        // fall: a capture that starts in the middle of a transaction / CS assertion has
        // pending bytes without a start, and an idle flush of those must say cont_next so
        // the rest (and its STOP / CS rise) arrives as a cont_prev continuation.
        a->active = true;
        if ((e.ev & (SB_SEG_EV_END | SB_SEG_EV_TIMEOUT)) != 0u) {
            len += emit(a, a->npend, false, spi_mode, &out[len], &dropped);
            groups++;
            a->active = false;
        } else if ((e.ev & SB_SEG_EV_PARTIAL) != 0u) {
            // An incomplete byte is always a segment's last byte.
            len += emit(a, a->npend, a->active, spi_mode, &out[len], &dropped);
            groups++;
        }
    }

    if (!full && flush && a->npend > 0u) {
        len += emit(a, a->npend, a->active, spi_mode, &out[len], &dropped);
        groups++;
    }

    *n_packed = consumed;
    if (groups == 0u && overflow_records == 0u) {
        return 0u;
    }
    if (dropped) {
        flags |= SB_WIRE_FLAG_DROPPED;
    }
    if (!sb_wire_write_header(out, len, a->proto == SB_SEG_I2C ? SB_I2C_TRANSPORT : SB_SPI_TRANSPORT,
                              flags)) {
        return 0u;
    }
    if (flags != 0u) {
        out[SB_WIRE_FPGA_ERR_OFFSET] |= SB_FPGA_ERROR_DROPPED;
    }
    return len;
}

size_t sb_i2c_encode_frame(uint8_t *out, size_t out_max, sb_seg_asm_t *a,
                           const sb_i2c_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, bool flush,
                           size_t *n_packed)
{
    if (a != NULL && a->proto != SB_SEG_I2C) {
        if (n_packed != NULL) *n_packed = 0u;
        return 0u;
    }
    return seg_encode_frame(out, out_max, a, recs, n, overflow_records, link_dropped, flush, 0u, n_packed);
}

size_t sb_spi_encode_frame(uint8_t *out, size_t out_max, sb_seg_asm_t *a,
                           const sb_spi_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, bool flush,
                           uint8_t spi_mode, size_t *n_packed)
{
    if (a != NULL && a->proto != SB_SEG_SPI) {
        if (n_packed != NULL) *n_packed = 0u;
        return 0u;
    }
    return seg_encode_frame(out, out_max, a, recs, n, overflow_records, link_dropped, flush, spi_mode, n_packed);
}
