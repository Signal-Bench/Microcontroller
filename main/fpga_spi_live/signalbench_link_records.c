#include "signalbench_link_records.h"

#include <string.h>

#define FRAME_HDR_LEN SB_WIRE_HEADER_LEN

static uint32_t get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)(v >> 24);
}

// ---------------------------------------------------------------------------
// Record table: start byte -> length, end byte, kind. One row per record type;
// a byte that is not in the table is never a start byte (no default branch).
// ---------------------------------------------------------------------------

typedef enum {
    REC_CAN = 0,
    REC_UART,
    REC_CTR,
    REC_I2C,
    REC_SPI,
    REC_DIO,
} rec_kind_t;

typedef struct {
    uint8_t start;
    uint8_t len;
    uint8_t end;
    rec_kind_t kind;
} rec_desc_t;

static const rec_desc_t k_rec_table[] = {
    { SB_CAN_REC_START,  (uint8_t)SB_CAN_REC_LEN,  SB_CAN_REC_END,  REC_CAN  },
    { SB_UART_REC_START, (uint8_t)SB_UART_REC_LEN, SB_UART_REC_END, REC_UART },
    { SB_CTR_REC_START,  (uint8_t)SB_CTR_REC_LEN,  SB_CTR_REC_END,  REC_CTR  },
    { SB_I2C_REC_START,  (uint8_t)SB_I2C_REC_LEN,  SB_I2C_REC_END,  REC_I2C  },
    { SB_SPI_REC_START,  (uint8_t)SB_SPI_REC_LEN,  SB_SPI_REC_END,  REC_SPI  },
    { SB_DIO_REC_START,  (uint8_t)SB_DIO_REC_LEN,  SB_DIO_REC_END,  REC_DIO  },
};
#define REC_TABLE_N (sizeof(k_rec_table) / sizeof(k_rec_table[0]))

static const rec_desc_t *rec_desc_for(uint8_t start)
{
    for (size_t i = 0u; i < REC_TABLE_N; i++) {
        if (k_rec_table[i].start == start) {
            return &k_rec_table[i];
        }
    }
    return NULL;
}

uint8_t sb_link_rec_len_for(uint8_t start)
{
    const rec_desc_t *d = rec_desc_for(start);
    return (d != NULL) ? d->len : 0u;
}

uint8_t sb_link_rec_end_for(uint8_t start)
{
    const rec_desc_t *d = rec_desc_for(start);
    return (d != NULL) ? d->end : 0u;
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

// ---------------------------------------------------------------------------
// Per-record decoders (each checks its own start and end byte)
// ---------------------------------------------------------------------------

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
    out->dropped = (rec[1] & SB_REC_DROPPED) != 0u;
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
    out->dropped = (rec[1] & SB_REC_DROPPED) != 0u;
    out->rise = get_be32(&rec[2]);
    out->timestamp = get_be32(&rec[6]);
    out->glitch = rec[10];
    return true;
}

bool sb_i2c_rec_decode(const uint8_t rec[SB_I2C_REC_LEN], sb_i2c_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_I2C_REC_START || rec[SB_I2C_REC_LEN - 1u] != SB_I2C_REC_END) {
        return false;
    }
    out->flags = rec[1];
    out->data = rec[2];
    out->timestamp = get_be32(&rec[3]);
    return true;
}

bool sb_spi_rec_decode(const uint8_t rec[SB_SPI_REC_LEN], sb_spi_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_SPI_REC_START || rec[SB_SPI_REC_LEN - 1u] != SB_SPI_REC_END) {
        return false;
    }
    out->flags = rec[1];
    out->mosi = rec[2];
    out->miso = rec[3];
    out->timestamp = get_be32(&rec[4]);
    out->nbits = rec[8];
    return true;
}

bool sb_dio_rec_decode(const uint8_t rec[SB_DIO_REC_LEN], sb_dio_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_DIO_REC_START || rec[SB_DIO_REC_LEN - 1u] != SB_DIO_REC_END) {
        return false;
    }
    out->flags = rec[1];
    out->levels = rec[2];
    out->changed = rec[3];
    out->timestamp = get_be32(&rec[4]);
    return true;
}

// ---------------------------------------------------------------------------
// Demultiplexing parser
// ---------------------------------------------------------------------------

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

// Discard buf[0] and then everything up to the next start byte.
static void drop_to_next_marker(sb_link_rec_parser_t *p)
{
    uint8_t drop = 1u;

    while (drop < p->fill && rec_desc_for(p->buf[drop]) == NULL) {
        drop++;
    }
    p->stats.skipped_bytes += drop;
    consume_front(p, drop);
}

// Store one complete, end-checked record. false = its queue is full (keep it buffered).
static bool emit_record(sb_link_rec_parser_t *p, const rec_desc_t *d, sb_link_rec_out_t *out)
{
    switch (d->kind) {
    case REC_CAN:
        if (out->can_n >= out->can_cap) return false;
        (void)sb_can_rec_decode(p->buf, &out->can[out->can_n++]);
        p->stats.can_records++;
        return true;
    case REC_UART:
        if (out->uart_n >= out->uart_cap) return false;
        (void)sb_uart_rec_decode(p->buf, &out->uart[out->uart_n++]);
        p->stats.uart_records++;
        return true;
    case REC_CTR:
        if (out->ctr_n >= out->ctr_cap) return false;
        (void)sb_ctr_rec_decode(p->buf, &out->ctr[out->ctr_n++]);
        p->stats.ctr_records++;
        return true;
    case REC_I2C:
        if (out->i2c_n >= out->i2c_cap) return false;
        (void)sb_i2c_rec_decode(p->buf, &out->i2c[out->i2c_n++]);
        p->stats.i2c_records++;
        return true;
    case REC_SPI:
        if (out->spi_n >= out->spi_cap) return false;
        (void)sb_spi_rec_decode(p->buf, &out->spi[out->spi_n++]);
        p->stats.spi_records++;
        return true;
    case REC_DIO:
        if (out->dio_n >= out->dio_cap) return false;
        (void)sb_dio_rec_decode(p->buf, &out->dio[out->dio_n++]);
        p->stats.dio_records++;
        return true;
    default:
        return false;   // unreachable: every table row has a handled kind
    }
}

// Turn as much of buf into records as possible.
static void process(sb_link_rec_parser_t *p, sb_link_rec_out_t *out)
{
    while (p->fill > 0u) {
        const rec_desc_t *d = rec_desc_for(p->buf[0]);

        if (d == NULL) {
            lose_lock(p);
            drop_to_next_marker(p);
            continue;
        }
        if (p->fill < d->len) {
            break;
        }
        if (p->buf[d->len - 1u] != d->end) {
            lose_lock(p);
            drop_to_next_marker(p);
            continue;
        }
        if (!emit_record(p, d, out)) {
            break;
        }
        p->locked = true;
        consume_front(p, d->len);
    }
}

static bool room(size_t cap, size_t n, size_t headroom)
{
    return n <= cap && (cap - n) >= headroom;
}

size_t sb_link_rec_feed(sb_link_rec_parser_t *p, const uint8_t *data, size_t len, sb_link_rec_out_t *out)
{
    size_t i = 0u;

    if (p == NULL || out == NULL || (data == NULL && len > 0u) ||
        (out->can == NULL && out->can_cap > 0u) || (out->uart == NULL && out->uart_cap > 0u) ||
        (out->ctr == NULL && out->ctr_cap > 0u) || (out->i2c == NULL && out->i2c_cap > 0u) ||
        (out->spi == NULL && out->spi_cap > 0u) || (out->dio == NULL && out->dio_cap > 0u)) {
        return 0u;
    }
    out->can_n = 0u;
    out->uart_n = 0u;
    out->ctr_n = 0u;
    out->i2c_n = 0u;
    out->spi_n = 0u;
    out->dio_n = 0u;

    while (i < len &&
           room(out->can_cap, out->can_n, SB_CAN_FEED_HEADROOM) &&
           room(out->uart_cap, out->uart_n, SB_UART_FEED_HEADROOM) &&
           room(out->ctr_cap, out->ctr_n, SB_CTR_FEED_HEADROOM) &&
           room(out->i2c_cap, out->i2c_n, SB_I2C_FEED_HEADROOM) &&
           room(out->spi_cap, out->spi_n, SB_SPI_FEED_HEADROOM) &&
           room(out->dio_cap, out->dio_n, SB_DIO_FEED_HEADROOM)) {
        const uint8_t b = data[i++];

        if (p->fill == 0u && rec_desc_for(b) == NULL) {
            // Only a start byte can begin a record.
            lose_lock(p);
            p->stats.skipped_bytes++;
            continue;
        }
        p->buf[p->fill++] = b;
        process(p, out);
    }
    return i;
}

// ---------------------------------------------------------------------------
// Shared encoder pieces
// ---------------------------------------------------------------------------

// Clamp out_max to the wire limit and write the Overflow TLV. Returns the length so far.
static size_t frame_begin(uint8_t *out, size_t *out_max, uint16_t overflow, uint8_t *flags)
{
    size_t len = FRAME_HDR_LEN;

    if (*out_max > SB_WIRE_MAX_FRAME_LEN) {
        *out_max = SB_WIRE_MAX_FRAME_LEN;
    }
    if (overflow != 0u) {
        out[len++] = SB_WIRE_TLV_OVERFLOW;
        out[len++] = 2u;
        put_le16(&out[len], overflow);
        len += 2u;
        *flags |= (uint8_t)(SB_WIRE_FLAG_OVERFLOW | SB_WIRE_FLAG_DROPPED);
    }
    return len;
}

// Header; FPGA error 0x10 when anything was lost.
static bool frame_end(uint8_t *out, size_t len, uint8_t protocol, uint8_t flags)
{
    if (!sb_wire_write_header(out, len, protocol, flags)) {
        return false;
    }
    if (flags != 0u) {
        out[SB_WIRE_FPGA_ERR_OFFSET] |= SB_FPGA_ERROR_DROPPED;
    }
    return true;
}

// ---------------------------------------------------------------------------
// CAN
// ---------------------------------------------------------------------------

uint8_t sb_can_rec_data_len(const sb_can_record_t *r)
{
    if (r == NULL || (r->flags & SB_CAN_REC_FLAG_RTR) != 0u) {
        return 0u;
    }
    return (r->dlc > SB_CAN_MAX_DATA) ? (uint8_t)SB_CAN_MAX_DATA : r->dlc;
}

size_t sb_can_group_len(const sb_can_record_t *r)
{
    const uint8_t dlen = sb_can_rec_data_len(r);
    return SB_CAN_GROUP_MIN_LEN + ((dlen > 0u) ? (2u + (size_t)dlen) : 0u);
}

static size_t put_can_group(uint8_t *p, const sb_can_record_t *r, bool link_dropped)
{
    const uint8_t dlen = sb_can_rec_data_len(r);
    size_t k = 0u;

    p[k++] = SB_TLV_CAN_ID;
    p[k++] = 4u;
    put_le32(&p[k], r->id);
    k += 4u;

    p[k++] = SB_TLV_CAN_DLC;
    p[k++] = 1u;
    p[k++] = (r->dlc > SB_CAN_MAX_DATA) ? (uint8_t)SB_CAN_MAX_DATA : r->dlc;

    if (dlen > 0u) {
        p[k++] = SB_TLV_CAN_DATA;
        p[k++] = dlen;
        memcpy(&p[k], r->data, dlen);
        k += dlen;
    }

    p[k++] = SB_TLV_CAN_STATUS;
    p[k++] = 2u;
    p[k++] = r->flags;
    p[k++] = (uint8_t)((r->dropped ? SB_CAN_STATUS_REC_DROPPED : 0u) |
                       (link_dropped ? SB_CAN_STATUS_LINK_DROPPED : 0u));

    p[k++] = SB_TLV_CAN_TIMESTAMP;
    p[k++] = 4u;
    put_le32(&p[k], r->timestamp);
    k += 4u;
    return k;
}

size_t sb_can_encode_frame(uint8_t *out, size_t out_max,
                           const sb_can_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    size_t packed = 0u;
    uint8_t flags = 0u;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || (recs == NULL && n > 0u) || out_max < SB_CAN_FRAME_MIN_LEN ||
        (n == 0u && overflow_records == 0u)) {
        return 0u;
    }

    size_t len = frame_begin(out, &out_max, overflow_records, &flags);
    if (link_dropped) {
        flags |= SB_WIRE_FLAG_DROPPED;
    }

    // out_max >= SB_CAN_FRAME_MIN_LEN guarantees at least one record fits
    // even with the Overflow TLV present.
    while (packed < n) {
        const size_t g = sb_can_group_len(&recs[packed]);
        if (len + g > out_max) {
            break;
        }
        len += put_can_group(&out[len], &recs[packed], link_dropped);
        if (recs[packed].dropped) {
            flags |= SB_WIRE_FLAG_DROPPED;
        }
        packed++;
    }

    if (!frame_end(out, len, SB_CAN_TRANSPORT, flags)) {
        return 0u;
    }
    for (size_t i = 0u; i < packed; i++) {
        if ((recs[i].flags & 0x07u) != 0u) {
            out[SB_WIRE_FPGA_ERR_OFFSET] |= SB_FPGA_ERROR_CAPTURE;
        }
    }

    *n_packed = packed;
    return len;
}

// ---------------------------------------------------------------------------
// UART runs
// ---------------------------------------------------------------------------

static uint8_t uart_status_of(const sb_uart_record_t *first, const sb_uart_record_t *last)
{
    return (uint8_t)((last->framing_err ? SB_UART_STATUS_FERR : 0u) |
                     (last->brk ? SB_UART_STATUS_BRK : 0u) |
                     (first->dropped ? SB_UART_STATUS_DROPPED : 0u));
}

static size_t uart_group_len(size_t nbytes, uint8_t status)
{
    return SB_UART_GROUP_OVERHEAD + nbytes + ((status != 0u) ? SB_UART_STATUS_TLV_LEN : 0u);
}

// May `next` extend the run whose last record is `prev`?
static bool uart_continues(const sb_uart_record_t *prev, const sb_uart_record_t *next, uint32_t baud)
{
    if (next->chan != prev->chan || prev->framing_err || prev->brk || next->dropped) {
        return false;
    }
    if (baud == 0u) {
        return true;   // unknown baud: no gap rule
    }
    // Start-to-start delta (us) > (GAP + 1) byte times, 1 byte time = 10 bits / baud.
    // delta * baud > (GAP + 1) * 10 * 1e6, in 64-bit (delta up to 2^32 us).
    const uint64_t delta = (uint64_t)(uint32_t)(next->timestamp - prev->timestamp);
    return (delta * (uint64_t)baud) <= ((uint64_t)(SB_UART_RUN_GAP_BYTES + 1u) * 10u * 1000000u);
}

size_t sb_uart_encode_frame(uint8_t *out, size_t out_max,
                            const uint32_t baud[SB_UART_CHANNELS],
                            const sb_uart_record_t *recs, size_t n,
                            uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    size_t used = 0u;
    uint8_t flags = link_dropped ? SB_WIRE_FLAG_DROPPED : 0u;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || baud == NULL || (recs == NULL && n > 0u) || out_max < SB_UART_FRAME_MIN_LEN ||
        (n == 0u && overflow_records == 0u)) {
        return 0u;
    }

    size_t len = frame_begin(out, &out_max, overflow_records, &flags);

    while (used < n) {
        const sb_uart_record_t *first = &recs[used];
        const uint32_t b = (first->chan < SB_UART_CHANNELS) ? baud[first->chan] : 0u;
        size_t count = 1u;

        if (len + uart_group_len(1u, uart_status_of(first, first)) > out_max) {
            break;   // frame full
        }
        while ((used + count) < n && count < SB_UART_MAX_RUN &&
               uart_continues(&recs[used + count - 1u], &recs[used + count], b) &&
               (len + uart_group_len(count + 1u, uart_status_of(first, &recs[used + count]))) <= out_max) {
            count++;
        }
        const sb_uart_record_t *last = &recs[used + count - 1u];
        const uint8_t status = uart_status_of(first, last);

        out[len++] = SB_TLV_UART_CHANNEL;
        out[len++] = 1u;
        out[len++] = first->chan;
        out[len++] = SB_TLV_UART_BAUD_ID;
        out[len++] = 4u;
        put_le32(&out[len], b);
        len += 4u;
        out[len++] = SB_TLV_UART_TIMESTAMP;
        out[len++] = 4u;
        put_le32(&out[len], first->timestamp);
        len += 4u;
        out[len++] = SB_TLV_UART_DATA_ID;
        out[len++] = (uint8_t)count;
        for (size_t k = 0u; k < count; k++) {
            out[len++] = recs[used + k].data;
        }
        if (status != 0u) {
            out[len++] = SB_TLV_UART_STATUS;
            out[len++] = 1u;
            out[len++] = status;
        }
        if (first->dropped) {
            flags |= SB_WIRE_FLAG_DROPPED;
        }
        used += count;
    }

    if (!frame_end(out, len, SB_UART_TRANSPORT, flags)) {
        return 0u;
    }
    for (size_t i = 0u; i < used; i++) {
        if (recs[i].framing_err || recs[i].brk) {
            out[SB_WIRE_FPGA_ERR_OFFSET] |= SB_FPGA_ERROR_CAPTURE;
        }
    }

    *n_packed = used;
    return len;
}

// ---------------------------------------------------------------------------
// DIO-8 samples (TLV 0x30) and the mode-0 PROBE2 counter (TLV 0x31), protocol 02
// ---------------------------------------------------------------------------

size_t sb_dio_encode_frame(uint8_t *out, size_t out_max,
                           const sb_dio_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    size_t packed = 0u;
    uint8_t flags = link_dropped ? SB_WIRE_FLAG_DROPPED : 0u;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || (recs == NULL && n > 0u) || out_max < SB_DIO_FRAME_MIN_LEN ||
        (n == 0u && overflow_records == 0u)) {
        return 0u;
    }
    size_t len = frame_begin(out, &out_max, overflow_records, &flags);
    while (packed < n && (len + 2u + SB_DIO_SAMPLE_LEN) <= out_max) {
        const sb_dio_record_t *r = &recs[packed++];
        const bool dropped = (r->flags & SB_REC_DROPPED) != 0u;
        out[len++] = SB_TLV_DIO_SAMPLE;
        out[len++] = (uint8_t)SB_DIO_SAMPLE_LEN;
        out[len++] = (uint8_t)(((r->flags & SB_DIO_REC_F_HEARTBEAT) != 0u ? SB_DIO_FLAG_HEARTBEAT : 0u) |
                               (dropped ? SB_DIO_FLAG_DROPPED : 0u));
        out[len++] = r->levels;
        out[len++] = r->changed;
        put_le32(&out[len], r->timestamp);
        len += 4u;
        if (dropped) {
            flags |= SB_WIRE_FLAG_DROPPED;
        }
    }
    if (!frame_end(out, len, SB_DIO_TRANSPORT, flags)) {
        return 0u;
    }
    *n_packed = packed;
    return len;
}

size_t sb_ctr_encode_frame(uint8_t *out, size_t out_max,
                           const sb_ctr_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    size_t packed = 0u;
    uint8_t flags = link_dropped ? SB_WIRE_FLAG_DROPPED : 0u;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || (recs == NULL && n > 0u) || out_max < SB_CTR_FRAME_MIN_LEN ||
        (n == 0u && overflow_records == 0u)) {
        return 0u;
    }
    size_t len = frame_begin(out, &out_max, overflow_records, &flags);
    while (packed < n && (len + 2u + SB_DIO_COUNTER_LEN) <= out_max) {
        const sb_ctr_record_t *r = &recs[packed++];
        out[len++] = SB_TLV_DIO_COUNTER;
        out[len++] = (uint8_t)SB_DIO_COUNTER_LEN;
        out[len++] = (uint8_t)((r->level ? SB_CTR_FLAG_LEVEL : 0u) | (r->dropped ? SB_CTR_FLAG_DROPPED : 0u));
        out[len++] = r->glitch;
        put_le32(&out[len], r->rise);
        len += 4u;
        put_le32(&out[len], r->timestamp);
        len += 4u;
        if (r->dropped) {
            flags |= SB_WIRE_FLAG_DROPPED;
        }
    }
    if (!frame_end(out, len, SB_DIO_TRANSPORT, flags)) {
        return 0u;
    }
    *n_packed = packed;
    return len;
}
