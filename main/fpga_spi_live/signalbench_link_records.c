#include "signalbench_link_records.h"

#include <string.h>

#define PKT_FLAG_OVERFLOW 0x01u
#define PKT_FLAG_DROPPED  0x02u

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
// Decoders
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
    out->line = (rec[1] & SB_UART_REC_LINE_TX) ? 1u : 0u;
    out->framing_err = (rec[1] & SB_UART_REC_FERR) != 0u;
    out->brk = (rec[1] & SB_UART_REC_BRK) != 0u;
    out->dropped = (rec[1] & SB_UART_REC_DROPPED) != 0u;
    out->parity_err = (rec[1] & SB_UART_REC_PARITY) != 0u;
    out->data = (uint16_t)(rec[2] | ((rec[1] & SB_UART_REC_BIT8) ? 0x100u : 0u));
    out->timestamp = get_be32(&rec[3]);
    return true;
}

// IDC2 is the PLL pin. The FPGA forces bit 1 to 0; mask it here too.
#define SB_DIO_IDC2_BIT 0x02u

// FPGA ACK (record bytes 12-13, big-endian): bit 8 = address ACK,
// bit 7 = data byte 0 ... bit 0 = data byte 7.
// BLE / sb_i2c_record_t.ack: bit 8 = address ACK, bit k = data byte k.
static uint16_t i2c_ack_from_fpga(uint16_t fpga)
{
    uint16_t ble = (uint16_t)(fpga & 0x0100u);
    for (unsigned k = 0; k < 8u; k++) {
        if ((fpga & (uint16_t)(1u << (7u - k))) != 0u) {
            ble = (uint16_t)(ble | (uint16_t)(1u << k));
        }
    }
    return ble;
}

bool sb_dio_rec_decode(const uint8_t rec[SB_DIO_REC_LEN], sb_dio_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_DIO_REC_START || rec[SB_DIO_REC_LEN - 1u] != SB_DIO_REC_END) {
        return false;
    }
    out->levels = (uint8_t)(rec[1] & (uint8_t)~SB_DIO_IDC2_BIT);
    out->edges = (uint8_t)(rec[2] & (uint8_t)~SB_DIO_IDC2_BIT);
    out->timestamp = get_be32(&rec[3]);
    return true;
}

bool sb_i2c_rec_decode(const uint8_t rec[SB_I2C_REC_LEN], sb_i2c_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_I2C_REC_START || rec[SB_I2C_REC_LEN - 1u] != SB_I2C_REC_END) {
        return false;
    }
    out->flags = rec[1];
    out->addr = (uint8_t)(rec[2] & 0x7Fu);
    out->len = (rec[3] > SB_I2C_MAX_DATA) ? (uint8_t)SB_I2C_MAX_DATA : rec[3];
    memcpy(out->data, &rec[4], SB_I2C_MAX_DATA);
    out->ack = i2c_ack_from_fpga((uint16_t)(((uint16_t)rec[12] << 8) | rec[13]));
    out->timestamp = get_be32(&rec[14]);
    return true;
}

bool sb_spi_rec_decode(const uint8_t rec[SB_SPI_REC_LEN], sb_spi_record_t *out)
{
    if (rec == NULL || out == NULL ||
        rec[0] != SB_SPI_REC_START || rec[SB_SPI_REC_LEN - 1u] != SB_SPI_REC_END) {
        return false;
    }
    out->flags = rec[1];
    out->count = (rec[2] > SB_SPI_MAX_DATA) ? (uint8_t)SB_SPI_MAX_DATA : rec[2];
    memcpy(out->mosi, &rec[3], SB_SPI_MAX_DATA);
    memcpy(out->miso, &rec[11], SB_SPI_MAX_DATA);
    out->timestamp = get_be32(&rec[19]);
    return true;
}

// ---------------------------------------------------------------------------
// Parser
// ---------------------------------------------------------------------------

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

uint8_t sb_link_rec_len_for(uint8_t start)
{
    switch (start) {
    case SB_CAN_REC_START:  return (uint8_t)SB_CAN_REC_LEN;
    case SB_UART_REC_START: return (uint8_t)SB_UART_REC_LEN;
    case SB_DIO_REC_START:  return (uint8_t)SB_DIO_REC_LEN;
    case SB_I2C_REC_START:  return (uint8_t)SB_I2C_REC_LEN;
    case SB_SPI_REC_START:  return (uint8_t)SB_SPI_REC_LEN;
    default:                return 0u;
    }
}

// Decode buf (length already checked) into *r. False if the end marker is wrong.
static bool decode_any(const uint8_t *buf, sb_rec_t *r)
{
    switch (buf[0]) {
    case SB_CAN_REC_START:
        r->kind = SB_REC_CAN;
        return sb_can_rec_decode(buf, &r->u.can);
    case SB_UART_REC_START:
        r->kind = SB_REC_UART;
        return sb_uart_rec_decode(buf, &r->u.uart);
    case SB_DIO_REC_START:
        r->kind = SB_REC_DIO;
        return sb_dio_rec_decode(buf, &r->u.dio);
    case SB_I2C_REC_START:
        r->kind = SB_REC_I2C;
        return sb_i2c_rec_decode(buf, &r->u.i2c);
    case SB_SPI_REC_START:
        r->kind = SB_REC_SPI;
        return sb_spi_rec_decode(buf, &r->u.spi);
    default:
        return false;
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

    while (drop < p->fill && sb_link_rec_len_for(p->buf[drop]) == 0u) {
        drop++;
    }
    p->stats.skipped_bytes += drop;
    consume_front(p, drop);
}

static void process(sb_link_rec_parser_t *p, sb_rec_t *out, size_t cap, size_t *n)
{
    while (p->fill > 0u) {
        const uint8_t len = sb_link_rec_len_for(p->buf[0]);

        if (len == 0u) {
            lose_lock(p);
            drop_to_next_marker(p);
            continue;
        }
        if (p->fill < len) {
            break;
        }
        if (*n >= cap) {
            break;
        }
        if (!decode_any(p->buf, &out[*n])) {
            lose_lock(p);
            drop_to_next_marker(p);
            continue;
        }
        p->stats.records[out[*n].kind]++;
        (*n)++;
        p->locked = true;
        consume_front(p, len);
    }
}

size_t sb_link_rec_feed(sb_link_rec_parser_t *p, const uint8_t *data, size_t len,
                        sb_rec_t *out, size_t cap, size_t *n)
{
    size_t i = 0u;

    if (p == NULL || n == NULL || (data == NULL && len > 0u) || (out == NULL && cap > 0u) || *n > cap) {
        return 0u;
    }
    while (i < len && (cap - *n) >= SB_LINK_REC_FEED_HEADROOM) {
        const uint8_t b = data[i++];

        if (p->fill == 0u && sb_link_rec_len_for(b) == 0u) {
            // Only a start marker can begin a record.
            lose_lock(p);
            p->stats.skipped_bytes++;
            continue;
        }
        p->buf[p->fill++] = b;
        process(p, out, cap, n);
    }
    return i;
}

uint8_t sb_rec_transport(uint8_t kind)
{
    switch (kind) {
    case SB_REC_CAN:  return SB_CAN_TRANSPORT;
    case SB_REC_UART: return SB_UART_TRANSPORT;
    case SB_REC_DIO:  return SB_DIO_TRANSPORT;
    case SB_REC_I2C:  return SB_I2C_TRANSPORT;
    case SB_REC_SPI:  return SB_SPI_TRANSPORT;
    default:          return SB_BUS_NONE;
    }
}

// ---------------------------------------------------------------------------
// Shared packet helpers
// ---------------------------------------------------------------------------

static size_t cap_out(size_t out_max)
{
    return (out_max > SB_WIRE_MAX_FRAME_LEN) ? SB_WIRE_MAX_FRAME_LEN : out_max;
}

static size_t put_overflow(uint8_t *out, size_t len, uint16_t overflow_records, uint8_t *flags)
{
    if (overflow_records != 0u) {
        out[len++] = SB_TLV_OVERFLOW;
        out[len++] = 2u;
        put_le16(&out[len], overflow_records);
        len += 2u;
        *flags |= (uint8_t)(PKT_FLAG_OVERFLOW | PKT_FLAG_DROPPED);
    }
    return len;
}

// Header, then the packet-specific FPGA error bits.
static size_t finish(uint8_t *out, size_t len, uint8_t transport, uint8_t flags, bool capture_err)
{
    if (!sb_wire_write_header(out, len, transport, flags, 0u)) {
        return 0u;
    }
    if (flags != 0u) {
        out[1] |= SB_FPGA_ERROR_DROPPED;
    }
    if (capture_err) {
        out[1] |= SB_FPGA_ERROR_CAPTURE;
    }
    return len;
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

#define AT(T, base, stride, i) ((const T *)(const void *)((const uint8_t *)(base) + (i) * (stride)))

static size_t can_encode(uint8_t *out, size_t out_max, const void *recs, size_t stride, size_t n,
                         uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    size_t len = SB_WIRE_HEADER_LEN;
    size_t packed = 0u;
    uint8_t flags = 0u;
    bool capture_err = false;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || (recs == NULL && n > 0u) || out_max < SB_CAN_FRAME_MIN_LEN ||
        (n == 0u && overflow_records == 0u)) {
        return 0u;
    }
    out_max = cap_out(out_max);
    len = put_overflow(out, len, overflow_records, &flags);
    if (link_dropped) {
        flags |= PKT_FLAG_DROPPED;
    }
    while (packed < n) {
        const sb_can_record_t *r = AT(sb_can_record_t, recs, stride, packed);
        if (len + sb_can_group_len(r) > out_max) {
            break;
        }
        len += put_can_group(&out[len], r, link_dropped);
        if (r->dropped) {
            flags |= PKT_FLAG_DROPPED;
        }
        if ((r->flags & SB_CAN_REC_ERR_MASK) != 0u) {
            capture_err = true;
        }
        packed++;
    }
    len = finish(out, len, SB_CAN_TRANSPORT, flags, capture_err);
    if (len != 0u) {
        *n_packed = packed;
    }
    return len;
}

size_t sb_can_encode_frame(uint8_t *out, size_t out_max,
                           const sb_can_record_t *recs, size_t n,
                           uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    return can_encode(out, out_max, recs, sizeof(*recs), n, overflow_records, link_dropped, n_packed);
}

// ---------------------------------------------------------------------------
// UART runs
// ---------------------------------------------------------------------------

static bool uart_ends_run(const sb_uart_record_t *r)
{
    return r->framing_err || r->brk || r->parity_err;
}

static uint8_t uart_status_of(const sb_uart_record_t *first, const sb_uart_record_t *last, bool link_dropped)
{
    return (uint8_t)((last->framing_err ? SB_UART_STATUS_FERR : 0u) |
                     (last->brk ? SB_UART_STATUS_BRK : 0u) |
                     (last->parity_err ? SB_UART_STATUS_PARITY : 0u) |
                     ((first->dropped || link_dropped) ? SB_UART_STATUS_DROPPED : 0u));
}

static size_t uart_group_len(size_t nbytes, bool bit8, uint8_t status)
{
    return SB_UART_GROUP_OVERHEAD + nbytes + (bit8 ? (2u + (nbytes + 7u) / 8u) : 0u) +
           ((status != 0u) ? SB_UART_STATUS_TLV_LEN : 0u);
}

// May `next` extend the run whose last record is `prev`?
static bool uart_continues(const sb_uart_record_t *prev, const sb_uart_record_t *next, uint32_t baud)
{
    if (next->line != prev->line || uart_ends_run(prev) || next->dropped) {
        return false;
    }
    if (baud == 0u) {
        return true;   // unknown baud: no gap rule
    }
    // Start-to-start delta (us) > (GAP + 1) byte times, 1 byte time = 10 bits / baud.
    const uint64_t delta = (uint64_t)(uint32_t)(next->timestamp - prev->timestamp);
    return (delta * (uint64_t)baud) <= ((uint64_t)(SB_UART_RUN_GAP_BYTES + 1u) * 10u * 1000000u);
}

#define UREC(i) AT(sb_uart_record_t, recs, stride, (i))

static size_t uart_encode(uint8_t *out, size_t out_max, uint32_t baud, const void *recs, size_t stride,
                          size_t n, uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    size_t len = SB_WIRE_HEADER_LEN;
    size_t used = 0u;
    uint8_t flags = 0u;
    bool capture_err = false;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || (recs == NULL && n > 0u) || out_max < SB_UART_FRAME_MIN_LEN ||
        (n == 0u && overflow_records == 0u)) {
        return 0u;
    }
    out_max = cap_out(out_max);
    len = put_overflow(out, len, overflow_records, &flags);
    if (link_dropped) {
        flags |= PKT_FLAG_DROPPED;
    }

    while (used < n) {
        // link_dropped applies to the first run of the packet only.
        const bool ld = link_dropped && used == 0u;
        const sb_uart_record_t *first = UREC(used);
        size_t count = 1u;
        bool bit8 = (first->data & 0x100u) != 0u;

        if (len + uart_group_len(1u, bit8, uart_status_of(first, first, ld)) > out_max) {
            break;   // packet full
        }
        while ((used + count) < n && count < SB_UART_MAX_RUN) {
            const sb_uart_record_t *next = UREC(used + count);
            const bool nbit8 = bit8 || (next->data & 0x100u) != 0u;
            if (!uart_continues(UREC(used + count - 1u), next, baud) ||
                len + uart_group_len(count + 1u, nbit8, uart_status_of(first, next, ld)) > out_max) {
                break;
            }
            bit8 = nbit8;
            count++;
        }
        const sb_uart_record_t *last = UREC(used + count - 1u);
        const uint8_t status = uart_status_of(first, last, ld);

        out[len++] = SB_TLV_UART_LINE;
        out[len++] = 1u;
        out[len++] = first->line;
        out[len++] = SB_TLV_UART_BAUD_ID;
        out[len++] = 4u;
        put_le32(&out[len], baud);
        len += 4u;
        out[len++] = SB_TLV_UART_TIMESTAMP;
        out[len++] = 4u;
        put_le32(&out[len], first->timestamp);
        len += 4u;
        out[len++] = SB_TLV_UART_DATA_ID;
        out[len++] = (uint8_t)count;
        for (size_t k = 0u; k < count; k++) {
            out[len++] = (uint8_t)(UREC(used + k)->data & 0xFFu);
        }
        if (bit8) {
            const size_t m = (count + 7u) / 8u;
            out[len++] = SB_TLV_UART_BIT8;
            out[len++] = (uint8_t)m;
            memset(&out[len], 0, m);
            for (size_t k = 0u; k < count; k++) {
                if (UREC(used + k)->data & 0x100u) {
                    out[len + k / 8u] |= (uint8_t)(1u << (k % 8u));
                }
            }
            len += m;
        }
        if (status != 0u) {
            out[len++] = SB_TLV_UART_STATUS;
            out[len++] = 1u;
            out[len++] = status;
        }
        for (size_t k = 0u; k < count; k++) {
            if (UREC(used + k)->dropped) {
                flags |= PKT_FLAG_DROPPED;
            }
            if (uart_ends_run(UREC(used + k))) {
                capture_err = true;
            }
        }
        used += count;
    }

    len = finish(out, len, SB_UART_TRANSPORT, flags, capture_err);
    if (len != 0u) {
        *n_packed = used;
    }
    return len;
}

size_t sb_uart_encode_frame(uint8_t *out, size_t out_max, uint32_t baud,
                            const sb_uart_record_t *recs, size_t n,
                            uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    return uart_encode(out, out_max, baud, recs, sizeof(*recs), n, overflow_records, link_dropped, n_packed);
}

// ---------------------------------------------------------------------------
// DIO
// ---------------------------------------------------------------------------

static size_t dio_encode(uint8_t *out, size_t out_max, const void *recs, size_t stride, size_t n,
                         bool link_dropped, size_t *n_packed)
{
    size_t len = SB_WIRE_HEADER_LEN;
    size_t packed = 0u;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || recs == NULL || n == 0u || out_max < SB_WIRE_HEADER_LEN + SB_DIO_GROUP_LEN) {
        return 0u;
    }
    out_max = cap_out(out_max);
    while (packed < n && len + SB_DIO_GROUP_LEN <= out_max) {
        const sb_dio_record_t *r = AT(sb_dio_record_t, recs, stride, packed);
        packed++;
        out[len++] = SB_TLV_DIO_LEVELS;
        out[len++] = 1u;
        out[len++] = r->levels;
        out[len++] = SB_TLV_DIO_EDGES;
        out[len++] = 1u;
        out[len++] = r->edges;
        out[len++] = SB_TLV_DIO_TIMESTAMP;
        out[len++] = 4u;
        put_le32(&out[len], r->timestamp);
        len += 4u;
    }
    len = finish(out, len, SB_DIO_TRANSPORT, link_dropped ? PKT_FLAG_DROPPED : 0u, false);
    if (len != 0u) {
        *n_packed = packed;
    }
    return len;
}

size_t sb_dio_encode_frame(uint8_t *out, size_t out_max,
                           const sb_dio_record_t *recs, size_t n,
                           bool link_dropped, size_t *n_packed)
{
    return dio_encode(out, out_max, recs, sizeof(*recs), n, link_dropped, n_packed);
}

// ---------------------------------------------------------------------------
// I2C
// ---------------------------------------------------------------------------

static size_t i2c_group_len(const sb_i2c_record_t *r)
{
    return SB_I2C_GROUP_MIN_LEN + ((r->len > 0u) ? (2u + (size_t)r->len) : 0u);
}

static size_t i2c_encode(uint8_t *out, size_t out_max, const void *recs, size_t stride, size_t n,
                         bool link_dropped, size_t *n_packed)
{
    size_t len = SB_WIRE_HEADER_LEN;
    size_t packed = 0u;
    uint8_t flags = link_dropped ? PKT_FLAG_DROPPED : 0u;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || recs == NULL || n == 0u || out_max < SB_WIRE_HEADER_LEN + SB_I2C_GROUP_MAX_LEN) {
        return 0u;
    }
    out_max = cap_out(out_max);
    while (packed < n && len + i2c_group_len(AT(sb_i2c_record_t, recs, stride, packed)) <= out_max) {
        const sb_i2c_record_t *r = AT(sb_i2c_record_t, recs, stride, packed);
        packed++;
        const bool dropped = (r->flags & SB_I2C_REC_DROPPED) != 0u;
        out[len++] = SB_TLV_I2C_ADDR;
        out[len++] = 1u;
        out[len++] = (uint8_t)((r->addr << 1) | ((r->flags & SB_I2C_REC_RW) ? 1u : 0u));
        if (r->len > 0u) {
            out[len++] = SB_TLV_I2C_DATA;
            out[len++] = r->len;
            memcpy(&out[len], r->data, r->len);
            len += r->len;
        }
        out[len++] = SB_TLV_I2C_ACK;
        out[len++] = 2u;
        put_le16(&out[len], (uint16_t)(r->ack & 0x01FFu));
        len += 2u;
        out[len++] = SB_TLV_I2C_STATUS;
        out[len++] = 1u;
        out[len++] = (uint8_t)((r->flags & (SB_I2C_STATUS_RSTART | SB_I2C_STATUS_STOP |
                                            SB_I2C_STATUS_TIMEOUT | SB_I2C_STATUS_CONT)) |
                               ((dropped || link_dropped) ? SB_I2C_STATUS_DROPPED : 0u));
        out[len++] = SB_TLV_I2C_TIMESTAMP;
        out[len++] = 4u;
        put_le32(&out[len], r->timestamp);
        len += 4u;
        if (dropped) {
            flags |= PKT_FLAG_DROPPED;
        }
    }
    len = finish(out, len, SB_I2C_TRANSPORT, flags, false);
    if (len != 0u) {
        *n_packed = packed;
    }
    return len;
}

size_t sb_i2c_encode_frame(uint8_t *out, size_t out_max,
                           const sb_i2c_record_t *recs, size_t n,
                           bool link_dropped, size_t *n_packed)
{
    return i2c_encode(out, out_max, recs, sizeof(*recs), n, link_dropped, n_packed);
}

// ---------------------------------------------------------------------------
// SPI
// ---------------------------------------------------------------------------

static size_t spi_encode(uint8_t *out, size_t out_max, const void *recs, size_t stride, size_t n,
                         bool link_dropped, size_t *n_packed)
{
    size_t len = SB_WIRE_HEADER_LEN;
    size_t packed = 0u;
    uint8_t flags = link_dropped ? PKT_FLAG_DROPPED : 0u;

    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (out == NULL || recs == NULL || n == 0u || out_max < SB_WIRE_HEADER_LEN + SB_SPI_GROUP_MAX_LEN) {
        return 0u;
    }
    out_max = cap_out(out_max);
    while (packed < n &&
           len + SB_SPI_GROUP_MIN_LEN + 2u * (size_t)AT(sb_spi_record_t, recs, stride, packed)->count <= out_max) {
        const sb_spi_record_t *r = AT(sb_spi_record_t, recs, stride, packed);
        packed++;
        const bool dropped = (r->flags & SB_SPI_REC_DROPPED) != 0u;
        out[len++] = SB_TLV_SPI_MOSI;
        out[len++] = r->count;
        memcpy(&out[len], r->mosi, r->count);
        len += r->count;
        out[len++] = SB_TLV_SPI_MISO;
        out[len++] = r->count;
        memcpy(&out[len], r->miso, r->count);
        len += r->count;
        out[len++] = SB_TLV_SPI_STATUS;
        out[len++] = 1u;
        out[len++] = (uint8_t)((r->flags & (SB_SPI_STATUS_CS_END | SB_SPI_STATUS_CONT)) |
                               ((dropped || link_dropped) ? SB_SPI_STATUS_DROPPED : 0u));
        out[len++] = SB_TLV_SPI_TIMESTAMP;
        out[len++] = 4u;
        put_le32(&out[len], r->timestamp);
        len += 4u;
        if (dropped) {
            flags |= PKT_FLAG_DROPPED;
        }
    }
    len = finish(out, len, SB_SPI_TRANSPORT, flags, false);
    if (len != 0u) {
        *n_packed = packed;
    }
    return len;
}

size_t sb_spi_encode_frame(uint8_t *out, size_t out_max,
                           const sb_spi_record_t *recs, size_t n,
                           bool link_dropped, size_t *n_packed)
{
    return spi_encode(out, out_max, recs, sizeof(*recs), n, link_dropped, n_packed);
}

// ---------------------------------------------------------------------------
// Mixed queue
// ---------------------------------------------------------------------------

size_t sb_rec_encode_packet(uint8_t *out, size_t out_max, uint32_t uart_baud,
                            const sb_rec_t *recs, size_t n,
                            uint16_t overflow_records, bool link_dropped, size_t *n_packed)
{
    if (n_packed == NULL) {
        return 0u;
    }
    *n_packed = 0u;
    if (recs == NULL || n == 0u) {
        return 0u;
    }
    const uint8_t kind = recs[0].kind;
    size_t run = 1u;
    while (run < n && recs[run].kind == kind) {
        run++;
    }
    const size_t st = sizeof(sb_rec_t);
    switch (kind) {
    case SB_REC_CAN:
        return can_encode(out, out_max, &recs[0].u.can, st, run, overflow_records, link_dropped, n_packed);
    case SB_REC_UART:
        return uart_encode(out, out_max, uart_baud, &recs[0].u.uart, st, run, overflow_records, link_dropped,
                           n_packed);
    case SB_REC_DIO:
        return dio_encode(out, out_max, &recs[0].u.dio, st, run, link_dropped, n_packed);
    case SB_REC_I2C:
        return i2c_encode(out, out_max, &recs[0].u.i2c, st, run, link_dropped, n_packed);
    case SB_REC_SPI:
        return spi_encode(out, out_max, &recs[0].u.spi, st, run, link_dropped, n_packed);
    default:
        return 0u;
    }
}
