/* mcu-adversary independent spec model; see adv_model.h */
#include "adv_model.h"

#include <stdio.h>
#include <string.h>

int adv_pass, adv_fail;

int adv_summary(const char *name) {
    printf("%s: %d passed, %d failed\n", name, adv_pass, adv_fail);
    return adv_fail ? 1 : 0;
}

void adv_hex(const char *label, const uint8_t *b, size_t n) {
    printf("  %s (%zu):", label, n);
    for (size_t i = 0; i < n; i++) printf(" %02X", b[i]);
    printf("\n");
}

bool adv_mem_eq(const char *what, const uint8_t *got, size_t got_n,
                const uint8_t *exp, size_t exp_n) {
    bool ok = got_n == exp_n && memcmp(got, exp, got_n) == 0;
    ADV_CHECK(ok, "%s: bytes differ", what);
    if (!ok) {
        adv_hex("got", got, got_n);
        adv_hex("exp", exp, exp_n);
    }
    return ok;
}

uint16_t adv_crc16(const uint8_t *p, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

/* ---------- link v2 ---------- */
void adv_ctrl_encode(uint8_t out[ADV_CTRL_LEN], uint32_t ack, uint16_t read_len,
                     uint8_t flags, uint8_t addr, uint32_t value) {
    out[0] = ADV_CTRL_MAGIC_V2;
    adv_put_le32(out + 1, ack);
    out[5] = read_len & 0xFF;
    out[6] = read_len >> 8;
    out[7] = flags;
    out[8] = addr;
    adv_put_le32(out + 9, value);
    uint16_t c = adv_crc16(out, 13);
    out[13] = c >> 8; /* big-endian, as v1 (assumption, see Spec problems) */
    out[14] = c & 0xFF;
}

bool adv_ctrl_decode(const uint8_t *m, size_t n, adv_ctrl_t *c) {
    memset(c, 0, sizeof *c);
    if (n < ADV_CTRL_LEN) return false;
    c->magic = m[0];
    c->ack = adv_le32(m + 1);
    c->read_len = adv_le16(m + 5);
    c->flags = m[7];
    c->addr = m[8];
    c->value = adv_le32(m + 9);
    uint16_t crc = adv_crc16(m, 13);
    c->crc_ok = m[0] == ADV_CTRL_MAGIC_V2 && m[13] == (crc >> 8) && m[14] == (crc & 0xFF);
    return true;
}

size_t adv_frame_build(uint8_t *out, size_t read_len, uint32_t start,
                       const uint16_t *samples, uint16_t count, uint32_t dropped,
                       uint8_t link_status, uint8_t cap_status, uint8_t reg_addr,
                       uint32_t reg_value) {
    memset(out, 0xFF, read_len);
    if (read_len < ADV_FRAME_OVH) return 0;
    out[0] = 0xA5;
    out[1] = 0x5A;
    out[2] = 0x02;
    memset(out + 3, 0, 13);
    adv_put_le32(out + 16, start);
    out[20] = count & 0xFF;
    out[21] = count >> 8;
    adv_put_le32(out + 22, dropped);
    out[26] = link_status;
    out[27] = cap_status;
    out[28] = reg_addr;
    adv_put_le32(out + 29, reg_value);
    size_t p = ADV_FRAME_HDR;
    for (uint16_t i = 0; i < count; i++) {
        out[p++] = samples[i] & 0xFF;
        out[p++] = samples[i] >> 8;
    }
    uint16_t c = adv_crc16(out, p);
    out[p++] = c >> 8;
    out[p++] = c & 0xFF;
    return p;
}

/* ---------- FPGA model ---------- */
static void def_reg(adv_fpga_t *f, uint8_t a, uint32_t v, bool w) {
    f->reg_exists[a] = true;
    f->reg_writable[a] = w;
    f->regs[a] = v;
}

void adv_fpga_init(adv_fpga_t *f) {
    memset(f, 0, sizeof *f);
    def_reg(f, R_ID, 0x5B, false);
    def_reg(f, R_VERSION, 0x05, false);
    def_reg(f, R_CTRL, 0, true);
    def_reg(f, R_STATUS, 0, false);
    def_reg(f, R_PROTO_SEL, 0xFF, true);
    def_reg(f, R_ERR_CNT, 0, false);
    def_reg(f, R_REC_BYTES, 0, false);
    def_reg(f, R_UART_BAUD, 115200, true);
    def_reg(f, R_UART_FORMAT, 8, true); /* 8N1 */
    def_reg(f, R_UART_SRC, 0, true);
    def_reg(f, R_CAN_BRP, 3, true);
    def_reg(f, R_SPI_MODE, 0, true);
    def_reg(f, R_SPI_RATE, 0, true);
    def_reg(f, R_I2C_RATE, 0, true);
    def_reg(f, R_TRIG, 0, true);
    def_reg(f, R_TRIG_LEN, 0, true);
    f->state = ST_IDLE;
}

static void save_flushed(adv_fpga_t *f);
void adv_fpga_reboot(adv_fpga_t *f) {
    save_flushed(f);
    uint8_t *fl = f->flushed;
    size_t nf = f->nflushed, cap = f->flushed_cap;
    int rc = f->restart_count;
    adv_fpga_init(f);
    f->flushed = fl;
    f->nflushed = nf;
    f->flushed_cap = cap;
    f->restart_count = rc;
}

uint8_t adv_fpga_status_low(const adv_fpga_t *f) {
    return (uint8_t)((f->state & 7) | (f->restarted ? STATUS_RESTARTED : 0) | f->err_flags);
}

static uint32_t buffered(const adv_fpga_t *f) { return f->wr - f->rd; }

bool adv_fpga_push_record(adv_fpga_t *f, const uint8_t *rec, size_t len) {
    size_t ns = len / 2;
    if (buffered(f) + ns > ADV_RING_SAMPLES) {
        f->dropped_records++;
        f->dropped_since_frame = true;
        return false;
    }
    for (size_t k = 0; k < ns; k++) {
        f->ring[(f->wr + k) % ADV_RING_SAMPLES] = (uint16_t)(rec[2 * k] | (rec[2 * k + 1] << 8));
        f->is_start[(f->wr + k) % ADV_RING_SAMPLES] = k == 0;
    }
    f->wr += (uint32_t)ns;
    return true;
}

uint8_t adv_rec_buf[1 << 17];
size_t adv_rec_len;

void adv_fpga_record(adv_fpga_t *f, const uint8_t *rec, size_t len) {
    memcpy(adv_rec_buf + adv_rec_len, rec, len);
    adv_rec_len += len;
    f->regs[R_REC_BYTES] = (uint32_t)adv_rec_len;
}

static void flush_offset0(adv_fpga_t *f) {
    f->rd = f->wr = f->sent_hi = 0;
}

static void save_flushed(adv_fpga_t *f) {
    if (f->flushed) {
        /* include the record that straddles rd (its acked front half never makes
           a whole record at the MCU) */
        uint32_t s0 = f->rd;
        if (f->rd != f->wr)
            for (int k = 0; k < 16 && !f->is_start[s0 % ADV_RING_SAMPLES]; k++) s0--;
        for (uint32_t o = s0; o != f->wr && f->nflushed + 2 <= f->flushed_cap; o++) {
            uint16_t s = f->ring[o % ADV_RING_SAMPLES];
            f->flushed[f->nflushed++] = s & 0xFF;
            f->flushed[f->nflushed++] = s >> 8;
        }
    }
}

static void restart(adv_fpga_t *f) {
    save_flushed(f);
    flush_offset0(f);
    f->restarted = true;
    f->restart_count++;
    f->err_flags = 0; /* RATE_ERR cleared on restart (§12) */
    if (f->state == ST_RECORDING) f->state = ST_ARMED;
}

static void reg_write(adv_fpga_t *f, uint8_t a, uint32_t v) {
    uint32_t old = f->regs[a];
    f->writes_applied++;
    if (a == R_CTRL) {
        f->regs[a] = v;
        switch (v) {
        case CTRL_STREAM:
            if (f->state == ST_IDLE) f->state = ST_STREAMING;
            break;
        case CTRL_ARM:
            if (f->state == ST_IDLE || f->state == ST_STREAMING) {
                f->state = ST_ARMED;
                adv_rec_len = 0;
                f->regs[R_REC_BYTES] = 0;
            }
            break;
        case CTRL_STOP:
            if (f->state == ST_RECORDING) { f->state = ST_DONE; break; } /* §6: record ends, DONE */
            if (f->state == ST_DONE || f->state == ST_DOWNLOADING) { flush_offset0(f); adv_rec_len = 0; f->regs[R_REC_BYTES] = 0; }
            f->state = ST_IDLE;
            break;
        case CTRL_DOWNLOAD:
            if (f->state == ST_DONE) {
                f->state = ST_DOWNLOADING;
                flush_offset0(f);
                adv_fpga_push_record(f, adv_rec_buf, adv_rec_len);
            }
            break;
        }
        return;
    }
    if (f->mangle_addr && a == f->mangle_addr) v ^= 1;
    f->regs[a] = v;
    bool setting = a == R_PROTO_SEL || (a >= 0x10 && a <= 0x4F);
    bool trig = a == R_TRIG || a == R_TRIG_LEN;
    if (old == v) return; /* same value: no-op, no restart */
    if (setting) {
        if (f->state == ST_STREAMING || f->state == ST_ARMED || f->state == ST_RECORDING)
            restart(f);
        else if (f->state == ST_DONE || f->state == ST_DOWNLOADING) {
            flush_offset0(f);
            f->state = ST_IDLE;
        }
    } else if (trig) {
        if (f->state == ST_ARMED || f->state == ST_RECORDING) restart(f);
    }
}

void adv_fpga_transfer(adv_fpga_t *f, const uint8_t *mosi, uint8_t *miso, size_t n) {
    adv_ctrl_t c;
    f->transfers++;
    if (f->dead) {
        memset(miso, 0xFF, n);
        return;
    }
    bool have = adv_ctrl_decode(mosi, n, &c);
    if (f->ctrl_bad_next > 0) {
        f->ctrl_bad_next--;
        c.crc_ok = false; /* control block corrupted on MOSI */
    }
    uint8_t ls = 0, raddr = 0;
    uint32_t rval = 0;
    if (!have || !c.crc_ok) {
        ls |= ADV_LS_CTRL_BAD;
        f->ctrl_bad++;
    } else {
        if (c.flags & ADV_FLAG_ACK_VALID) {
            uint32_t span = f->sent_hi - f->rd;
            uint32_t d = c.ack - f->rd;
            if (d <= span) {
                f->rd = c.ack;
                ls |= ADV_LS_ACK_APPLIED;
            } else {
                ls |= ADV_LS_ACK_REJECTED;
                f->ack_rejected++;
            }
        }
        raddr = c.addr;
        if ((c.flags & (ADV_FLAG_REG_WRITE | ADV_FLAG_REG_READ)) && f->force_bad_addr) {
            ls |= ADV_LS_REG_BAD_ADDR;
        } else if (c.flags & ADV_FLAG_REG_WRITE) {
            if (f->reg_exists[c.addr] && f->reg_writable[c.addr]) {
                reg_write(f, c.addr, c.value);
                ls |= ADV_LS_REG_OK;
                rval = f->regs[c.addr];
            } else {
                ls |= ADV_LS_REG_BAD_ADDR;
            }
        } else if (c.flags & ADV_FLAG_REG_READ) {
            if (f->reg_exists[c.addr]) {
                ls |= ADV_LS_REG_OK;
                if (c.addr == R_STATUS) {
                    rval = adv_fpga_status_low(f) | ((uint32_t)(f->regs[R_PROTO_SEL] & 0xFF) << 8);
                    f->restarted = false; /* sticky until read */
                } else {
                    rval = f->regs[c.addr];
                }
            } else {
                ls |= ADV_LS_REG_BAD_ADDR;
            }
        }
    }
    if (f->state == ST_DOWNLOADING && f->rd == f->wr && (ls & ADV_LS_ACK_APPLIED)) {
        f->state = ST_IDLE;
        adv_rec_len = 0;
    }
    if (f->dropped_since_frame) ls |= ADV_LS_DROPPED;
    f->dropped_since_frame = false;

    uint16_t count = 0;
    static uint16_t tmp[ADV_RING_SAMPLES];
    if (!(ls & ADV_LS_CTRL_BAD) && n >= ADV_FRAME_OVH) {
        uint32_t room = (uint32_t)(n - ADV_FRAME_OVH) / 2;
        uint32_t b = buffered(f);
        uint32_t k = b < room ? b : room;
        if (k > ADV_MAX_FRAME_SAMPLES) k = ADV_MAX_FRAME_SAMPLES;
        count = (uint16_t)k;
    }
    for (uint16_t i = 0; i < count; i++) tmp[i] = f->ring[(f->rd + i) % ADV_RING_SAMPLES];
    uint32_t start = f->rd;
    if (count && (uint32_t)(start + count - f->rd) > (uint32_t)(f->sent_hi - f->rd))
        f->sent_hi = start + count;
    size_t fl = adv_frame_build(miso, n, start, tmp, count, f->dropped_records, ls,
                                adv_fpga_status_low(f), raddr, rval);
    if (f->corrupt_next_frames > 0 && fl >= 2) {
        f->corrupt_next_frames--;
        miso[fl - 1] ^= 0x01;
    }
    if (f->corrupt_next_payload > 0 && count > 0) {
        f->corrupt_next_payload--;
        miso[ADV_FRAME_HDR] ^= 0x10;
    }
    if (f->corrupt_next_sync > 0) {
        f->corrupt_next_sync--;
        miso[0] = 0xA4;
    }
    if (f->truncate_next_frames > 0 && n >= ADV_FRAME_OVH) {
        f->truncate_next_frames--;
        uint16_t bogus = (uint16_t)((n - ADV_FRAME_OVH) / 2 + 5); /* fits a 24 B overhead, not 35 */
        miso[20] = bogus & 0xFF;
        miso[21] = bogus >> 8;
    }
}

/* ---------- records ---------- */
void adv_can_rec(uint8_t o[CAN_REC_LEN], const adv_can_t *c) {
    memset(o, 0, CAN_REC_LEN);
    o[0] = 0xAA;
    o[1] = (uint8_t)((c->ide << 7) | (c->rtr << 6) | (c->overload << 5) | (c->ack_ok << 4) |
                     (c->crc_ok << 3) | (c->err & 7));
    adv_put_be32(o + 2, c->id & 0x1FFFFFFF);
    o[6] = (uint8_t)((c->dropped << 7) | (c->dlc & 0x0F));
    memcpy(o + 7, c->data, 8);
    adv_put_be32(o + 15, c->ts);
    o[19] = 0x55;
}

void adv_uart_rec(uint8_t o[UART_REC_LEN], const adv_uart_t *u) {
    o[0] = 0xC5;
    o[1] = (uint8_t)((u->tx << 7) | (u->framing << 5) | (u->brk << 4) | (u->dropped << 3) |
                     (u->parity_err << 2) | (u->bit8 << 0));
    o[2] = u->data;
    adv_put_be32(o + 3, u->ts);
    o[7] = 0x5A;
}

void adv_dio_rec(uint8_t o[DIO_REC_LEN], const adv_dio_t *d) {
    o[0] = 0xD1;
    o[1] = d->levels;
    o[2] = d->edges;
    adv_put_be32(o + 3, d->ts);
    o[7] = 0x1D;
}

/* BLE ack (bit k = data byte k) -> FPGA record (bit 7 = data byte 0). */
static uint16_t i2c_ack_to_fpga(uint16_t ble) {
    uint16_t fpga = (uint16_t)(ble & 0x0100u);
    for (unsigned k = 0; k < 8u; k++) {
        if ((ble & (uint16_t)(1u << k)) != 0u) fpga = (uint16_t)(fpga | (uint16_t)(1u << (7u - k)));
    }
    return fpga;
}

void adv_i2c_rec(uint8_t o[I2C_REC_LEN], const adv_i2c_t *r) {
    memset(o, 0, I2C_REC_LEN);
    o[0] = 0xB2;
    o[1] = (uint8_t)((r->rw << 7) | (r->rstart << 6) | (r->stop << 5) | (r->timeout << 4) |
                     (r->dropped << 3) | (r->cont << 2));
    o[2] = r->addr & 0x7F;
    o[3] = r->len;
    memcpy(o + 4, r->data, 8);
    uint16_t fpga_ack = i2c_ack_to_fpga(r->ack);
    o[12] = (fpga_ack >> 8) & 0x01;
    o[13] = fpga_ack & 0xFF;
    adv_put_be32(o + 14, r->ts);
    o[18] = 0;
    o[19] = 0x2B;
}

void adv_spi_rec(uint8_t o[SPI_REC_LEN], const adv_spi_t *r) {
    memset(o, 0, SPI_REC_LEN);
    o[0] = 0xA6;
    o[1] = (uint8_t)((r->cs_end << 7) | (r->cont << 6) | (r->dropped << 3));
    o[2] = r->count;
    memcpy(o + 3, r->mosi, 8);
    memcpy(o + 11, r->miso, 8);
    adv_put_be32(o + 19, r->ts);
    o[23] = 0x6A;
}

/* ---------- expected TLVs ---------- */
size_t adv_tlv_can(uint8_t *o, const adv_can_t *c, bool link_dropped) {
    size_t p = 0;
    uint8_t dlc = c->dlc > 8 ? 8 : c->dlc;
    o[p++] = 0x40; o[p++] = 4; adv_put_le32(o + p, c->id & 0x1FFFFFFF); p += 4;
    o[p++] = 0x41; o[p++] = 1; o[p++] = dlc;
    if (!c->rtr && dlc) {
        o[p++] = 0x42; o[p++] = dlc;
        memcpy(o + p, c->data, dlc); p += dlc;
    }
    o[p++] = 0x43; o[p++] = 2;
    o[p++] = (uint8_t)((c->ide << 7) | (c->rtr << 6) | (c->overload << 5) | (c->ack_ok << 4) |
                       (c->crc_ok << 3) | (c->err & 7));
    o[p++] = (uint8_t)((c->dropped ? 1 : 0) | (link_dropped ? 2 : 0));
    o[p++] = 0x44; o[p++] = 4; adv_put_le32(o + p, c->ts); p += 4;
    return p;
}

size_t adv_tlv_dio(uint8_t *o, const adv_dio_t *d) {
    size_t p = 0;
    o[p++] = 0x30; o[p++] = 1; o[p++] = d->levels;
    o[p++] = 0x31; o[p++] = 1; o[p++] = d->edges;
    o[p++] = 0x32; o[p++] = 4; adv_put_le32(o + p, d->ts); p += 4;
    return p;
}

/* ---------- BLE ---------- */
bool adv_ble_parse(const uint8_t *p, size_t n, adv_ble_t *o, const char **why) {
    const char *w = NULL;
    if (n < ADV_BLE_HDR) w = "shorter than 5-byte header";
    else if (p[4] != n - ADV_BLE_HDR) w = "byte 4 != notification length - 5";
    else if (p[4] > ADV_BLE_MAX_PAYLOAD) w = "payload > 239";
    else if (p[0] > 100 && p[0] != 0xFF) w = "battery not 0-100/FF";
    else if (p[3] > 4 && p[3] != 0xFF) w = "protocol not 00-04/FF";
    if (why) *why = w;
    if (w) return false;
    o->battery = p[0];
    o->fpga_err = p[1];
    o->mcu_err = p[2];
    o->proto = p[3];
    o->len = p[4];
    o->payload = p + 5;
    return true;
}

int adv_tlv_split(const uint8_t *p, size_t n, adv_tlv_t *out, int max) {
    size_t i = 0;
    int k = 0;
    while (i < n) {
        if (i + 2 > n) return -1;
        uint8_t t = p[i], l = p[i + 1];
        if (i + 2 + l > n) return -1;
        if (k < max) {
            out[k].tag = t;
            out[k].len = l;
            out[k].val = p + i + 2;
        }
        k++;
        i += 2 + (size_t)l;
    }
    return k;
}
