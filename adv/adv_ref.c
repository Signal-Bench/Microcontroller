/*
 * mcu-adversary: REFERENCE implementation of adv_mcu.h, written from the spec
 * by the adversary. Used only to prove the tests themselves are right (a
 * correct implementation passes, a mutated expectation fails). The real
 * target is adv_glue.c, which maps adv_mcu.h onto the builder's firmware.
 */
#include <stdio.h>
#include <string.h>

#include "adv_mcu.h"
#include <stdlib.h>

/* planted bugs (ADV_BUG=n) to prove the tests catch real implementation faults */
static int bug(void) {
    static int b = -1;
    if (b < 0) { const char *e = getenv("ADV_BUG"); b = e ? atoi(e) : 0; }
    return b;
}

/* ================= link ================= */
static struct {
    bool synced;
    uint32_t expected;
    int op_kind; /* 0 none, 1 write, 2 read */
    uint8_t op_addr;
    uint32_t op_val;
    int op_result;
    uint32_t op_out;
    uint8_t err;
    bool prev_restarted;
    bool restart_expected;
    uint8_t last_state;
    bool have_state;
    bool internal;          /* current op is a reconciliation write */
    int saved_result;
    uint32_t want_proto;    /* link-level wanted state (for reconciliation) */
    bool want_stream;
    int recon_stage;
    bool hold;              /* CTRL op outcome unknown: send nothing until a good frame */
    bool sent_op;
} L;

static size_t L_bnd;
void ad_link_init(void) { memset(&L, 0, sizeof L); L_bnd = 0; }

void ad_link_ctrl(uint8_t *mosi, size_t read_len) {
    uint8_t fl = L.synced ? ADV_FLAG_ACK_VALID : 0;
    uint8_t a = 0;
    uint32_t v = 0;
    L.sent_op = false;
    if (!L.hold) {
        if (L.op_kind == 1) fl |= ADV_FLAG_REG_WRITE, a = L.op_addr, v = L.op_val, L.sent_op = true;
        if (L.op_kind == 2) fl |= ADV_FLAG_REG_READ, a = L.op_addr, L.sent_op = true;
    }
    memset(mosi, 0, read_len);
    if (read_len >= ADV_CTRL_LEN) adv_ctrl_encode(mosi, L.expected, (uint16_t)read_len, fl, a, v);
}

bool ad_link_rx(const uint8_t *m, size_t n, uint8_t *data, size_t *dn) {
    if (n < ADV_FRAME_OVH || m[0] != 0xA5 || m[1] != 0x5A || m[2] != 0x02) {
        L.err |= 0x01;
        if (L.sent_op && L.op_kind == 1 && L.op_addr == R_CTRL && bug() != 11) L.hold = true;
        return false;
    }
    uint16_t cnt = adv_le16(m + 20);
    if ((bug() == 8 ? 24u : (unsigned)ADV_FRAME_OVH) + 2u * cnt > n) {
        L.err |= 0x01;
        if (L.sent_op && L.op_kind == 1 && L.op_addr == R_CTRL && bug() != 11) L.hold = true;
        return false;
    }
    uint16_t crc = adv_crc16(m, 33 + 2u * cnt);
    if (bug() != 7 && (m[33 + 2 * cnt] != (crc >> 8) || m[34 + 2 * cnt] != (crc & 0xFF))) {
        L.err |= 0x01;
        if (L.sent_op && L.op_kind == 1 && L.op_addr == R_CTRL && bug() != 11) L.hold = true;
        return false;
    }
    uint32_t start = adv_le32(m + 16);
    uint8_t ls = m[26], cs = m[27];
    uint8_t prev_state = L.last_state;
    L.last_state = cs & 7;
    L.have_state = true;
    if (L.hold) {
        L.hold = false;
        uint8_t st = L.last_state, v0 = (uint8_t)L.op_val;
        bool took = st != prev_state &&
                    ((v0 == CTRL_STOP && (st == ST_IDLE || st == ST_DONE)) || (v0 == CTRL_STREAM && st == ST_STREAMING) ||
                     (v0 == CTRL_ARM && (st == ST_ARMED || st == ST_RECORDING)) ||
                     (v0 == CTRL_DOWNLOAD && (st == ST_DOWNLOADING || st == ST_IDLE)));
        if (took && L.op_kind) {
            L.op_kind = 0;
            if (L.internal) { L.internal = false; L.op_result = L.saved_result; }
            else L.op_result = 1;
            L.synced = false; /* a CTRL write: resync once, as after REG_OK */
            L.restart_expected = true;
            return true;
        }
    }
    if (cs & STATUS_RATE_ERR) L.err |= 0x02;
    if (cs & STATUS_BUS_STUCK) L.err |= 0x04;
    if ((cs & STATUS_DROPPED) || (ls & ADV_LS_DROPPED)) L.err |= 0x10;
    if (cs & STATUS_FRAME_ERR) L.err |= 0x40;
    if (ls & ADV_LS_CTRL_BAD) L.err |= 0x08;
    bool resync_after = false;
    if ((ls & ADV_LS_ACK_REJECTED) && bug() != 2) {
        if (!L.restart_expected) L.err |= 0x08;
        L.synced = false;
    }
    if (L.op_kind && !(ls & ADV_LS_CTRL_BAD) && (ls & (ADV_LS_REG_OK | ADV_LS_REG_BAD_ADDR)) &&
        m[28] == L.op_addr) {
        uint32_t v = adv_le32(m + 29);
        if (ls & ADV_LS_REG_BAD_ADDR) L.op_result = -1;
        else if (L.op_kind == 1) {
            L.op_result = v == L.op_val ? 1 : -1;
            if (L.op_result == 1 && bug() != 3) {
                resync_after = true; /* a write may have restarted: resync once */
                L.restart_expected = true;
            }
        } else {
            L.op_result = 1;
        }
        L.op_out = v;
        L.op_kind = 0;
        if (L.internal) {
            L.internal = false;
            L.op_result = L.saved_result;
        } else if (L.op_result == 1 && L.op_addr == R_PROTO_SEL) {
            L.want_proto = L.op_val;
        } else if (L.op_result == 1 && L.op_addr == R_CTRL) {
            L.want_stream = L.op_val == CTRL_STREAM;
        }
    }
    /* reconciliation (M2): FPGA lost its state -> rewrite protocol, then STREAM */
    if (!L.op_kind && L.want_stream && L.last_state == ST_IDLE && bug() != 10) {
        L.internal = true;
        L.saved_result = L.op_result;
        L.op_kind = 1;
        L.op_addr = R_PROTO_SEL;
        L.op_val = L.want_proto;
        L.want_stream = false; /* re-armed when PROTO_SEL is confirmed below */
        L.recon_stage = 1;
    } else if (!L.op_kind && L.recon_stage == 1) {
        L.internal = true;
        L.saved_result = L.op_result;
        L.op_kind = 1;
        L.op_addr = R_CTRL;
        L.op_val = CTRL_STREAM;
        L.recon_stage = 2;
    } else if (!L.op_kind && L.recon_stage == 2) {
        L.internal = true; /* verify the active protocol (STATUS bits 15:8) */
        L.saved_result = L.op_result;
        L.op_kind = 2;
        L.op_addr = R_STATUS;
        L.recon_stage = 3;
    } else if (!L.op_kind && L.recon_stage == 3) {
        if (((L.op_out >> 8) & 0xFF) == L.want_proto) {
            L.want_stream = true;
            L.recon_stage = 0;
        } else {
            L.internal = true;
            L.saved_result = L.op_result;
            L.op_kind = 1;
            L.op_addr = R_PROTO_SEL;
            L.op_val = L.want_proto;
            L.recon_stage = 1;
        }
    }
    bool rs = cs & STATUS_RESTARTED;
    if (rs && (!L.prev_restarted || bug() == 4) && bug() != 3) {
        resync_after = true;
        L.restart_expected = true;
    }
    L.prev_restarted = rs;
    if (resync_after) {
        /* A frame that confirms a (possibly restarting) write or first shows
           RESTARTED: don't consume its samples; ACK_VALID is cleared next, so
           the FPGA resends them and expected = start comes from that frame.
           Consuming them here and resyncing afterwards duplicates data when the
           restart happened on an earlier transfer whose reply was lost (S15). */
        L.synced = false;
        return true;
    }
    if (!L.synced) {
        /* stream position jumps: drop a partial record already delivered */
        if (start != L.expected) {
            if (*dn < L_bnd) L_bnd = 0;
            for (;;) {
                size_t rl = L_bnd < *dn ? (data[L_bnd] == 0xAA ? 20u : data[L_bnd] == 0xC5 ? 8u : 0u) : 0u;
                if (!rl || L_bnd + rl > *dn) break;
                L_bnd += rl;
            }
            *dn = L_bnd;
        }
        L.expected = start;
        L.synced = true;
        L.restart_expected = false; /* one-shot */
    }
    uint32_t d = L.expected - start;
    if (bug() == 1) d = L.expected > start ? L.expected - start : 0;
    if ((int32_t)d < 0 && bug() != 1) {
        L.err |= 0x20;
        d = 0;
        L.expected = start;
    }
    if (d < cnt) {
        for (uint32_t i = d; i < cnt; i++) {
            data[(*dn)++] = m[33 + 2 * i];
            data[(*dn)++] = m[34 + 2 * i];
        }
        L.expected = start + cnt;
    }
    return true;
}

void ad_link_reg_write(uint8_t a, uint32_t v) {
    L.op_kind = 1, L.op_addr = a, L.op_val = v, L.op_result = 0;
}
void ad_link_stream(bool on) { ad_link_reg_write(R_CTRL, on ? CTRL_STREAM : CTRL_STOP); }
void ad_link_reg_read(uint8_t a) { L.op_kind = 2, L.op_addr = a, L.op_result = 0; }
int ad_link_reg_result(uint32_t *v) {
    if (L.op_result && v) *v = L.op_out;
    return L.op_result;
}
uint8_t ad_link_ble_fpga_err(void) { return L.err; }

/* ================= records -> BLE ================= */
static struct {
    uint8_t proto;
    uint32_t baud;
    uint8_t buf[64];
    size_t nb;
    uint32_t resyncs;
    uint8_t groups[1 << 16];
    size_t ng;
    struct { size_t off, len; uint8_t err; } g[4096];
    int ngr;
    struct { int line; uint8_t st, d; uint32_t ts; } u[8192];
    int nu;
} R;

void ad_rec_init(uint8_t proto, uint32_t baud) {
    memset(&R, 0, sizeof R);
    R.proto = proto;
    R.baud = baud;
}

static void g_begin(void) {
    R.g[R.ngr].off = R.ng;
    R.g[R.ngr].len = 0;
    R.g[R.ngr].err = 0;
}
static void g_end(uint8_t err) {
    R.g[R.ngr].len = R.ng - R.g[R.ngr].off;
    R.g[R.ngr].err = err;
    R.ngr++;
}

static int rec_len(uint8_t mk) {
    switch (mk) {
    case 0xAA: return 20;
    case 0xC5: return 8;
    case 0xD1: return 8;
    case 0xB2: return 20;
    case 0xA6: return 24;
    }
    return 0;
}
static uint8_t end_mk(uint8_t mk) {
    switch (mk) {
    case 0xAA: return 0x55;
    case 0xC5: return 0x5A;
    case 0xD1: return 0x1D;
    case 0xB2: return 0x2B;
    case 0xA6: return 0x6A;
    }
    return 0;
}
static uint8_t my_marker(void) {
    switch (R.proto) {
    case P_CAN: return 0xAA;
    case P_UART: return 0xC5;
    case P_DIO: return 0xD1;
    case P_I2C: return 0xB2;
    case P_SPI: return 0xA6;
    }
    return 0;
}

static void emit(const uint8_t *r) {
    uint8_t *o = R.groups + R.ng;
    size_t p = 0;
    switch (r[0]) {
    case 0xAA: {
        adv_can_t c = {0};
        c.ide = r[1] >> 7 & 1; c.rtr = r[1] >> 6 & 1; c.overload = r[1] >> 5 & 1;
        c.ack_ok = r[1] >> 4 & 1; c.crc_ok = r[1] >> 3 & 1; c.err = r[1] & 7;
        c.id = adv_be32(r + 2) & 0x1FFFFFFF; c.dropped = r[6] >> 7; c.dlc = r[6] & 15;
        memcpy(c.data, r + 7, 8); c.ts = adv_be32(r + 15);
        g_begin();
        p = adv_tlv_can(o, &c, false);
        if (bug() == 5) adv_put_be32(o + 2, c.id);
        R.ng += p;
        g_end((c.err ? 0x40 : 0) | (c.dropped ? 0x10 : 0));
        return;
    }
    case 0xD1: {
        adv_dio_t d = {r[1] & 0xFD, r[2] & 0xFD, adv_be32(r + 3)};
        g_begin();
        R.ng += adv_tlv_dio(o, &d);
        g_end(0);
        return;
    }
    case 0xB2: {
        if (r[3] > 8 || r[18] != 0) { R.resyncs++; return; }
        g_begin();
        o[p++] = 0x20; o[p++] = 1; o[p++] = (uint8_t)((r[2] & 0x7F) << 1 | r[1] >> 7);
        if (r[3]) { o[p++] = 0x21; o[p++] = r[3]; memcpy(o + p, r + 4, r[3]); p += r[3]; }
        { /* FPGA bit 7 = data byte 0 ... bit 0 = data byte 7; BLE bit k = data byte k */
            uint16_t fpga_ack = (uint16_t)(((uint16_t)(r[12] & 1) << 8) | r[13]);
            uint16_t ble_ack = (uint16_t)(fpga_ack & 0x0100u);
            for (unsigned k = 0; k < 8u; k++)
                if (fpga_ack & (uint16_t)(1u << (7u - k))) ble_ack = (uint16_t)(ble_ack | (uint16_t)(1u << k));
            o[p++] = 0x22; o[p++] = 2; o[p++] = (uint8_t)ble_ack; o[p++] = (uint8_t)(ble_ack >> 8);
        }
        uint8_t st = (uint8_t)((r[1] >> 6 & 1) | (r[1] >> 5 & 1) << 1 | (r[1] >> 4 & 1) << 2 | (r[1] >> 2 & 1) << 3 | (r[1] >> 3 & 1) << 4);
        o[p++] = 0x23; o[p++] = 1; o[p++] = st;
        o[p++] = 0x24; o[p++] = 4; adv_put_le32(o + p, adv_be32(r + 14)); p += 4;
        R.ng += p;
        g_end((r[1] & 0x08) ? 0x10 : 0);
        return;
    }
    case 0xA6: {
        if (r[2] > 8) { R.resyncs++; return; }
        g_begin();
        o[p++] = 0x60; o[p++] = r[2]; memcpy(o + p, r + 3, r[2]); p += r[2];
        o[p++] = 0x61; o[p++] = r[2]; memcpy(o + p, r + 11, r[2]); p += r[2];
        o[p++] = 0x62; o[p++] = 1; o[p++] = (uint8_t)((r[1] >> 7 & 1) | (r[1] >> 6 & 1) << 1 | (r[1] >> 3 & 1) << 2);
        o[p++] = 0x63; o[p++] = 4; adv_put_le32(o + p, adv_be32(r + 19)); p += 4;
        R.ng += p;
        g_end((r[1] & 0x08) ? 0x10 : 0);
        return;
    }
    case 0xC5: {
        R.u[R.nu].line = r[1] >> 7;
        R.u[R.nu].st = (uint8_t)((r[1] >> 5 & 1) | (r[1] >> 4 & 1) << 1 | (r[1] >> 3 & 1) << 2 | (r[1] >> 2 & 1) << 3);
        R.u[R.nu].d = r[2];
        R.u[R.nu].ts = adv_be32(r + 3);
        R.nu++;
        return;
    }
    }
}

void ad_rec_feed(const uint8_t *b, size_t n) {
    for (size_t i = 0; i < n; i++) {
        R.buf[R.nb++] = b[i];
        for (;;) {
            if (R.nb == 0) break;
            if (R.buf[0] != my_marker()) {
                memmove(R.buf, R.buf + 1, --R.nb);
                R.resyncs++;
                continue;
            }
            int L2 = rec_len(R.buf[0]);
            if ((int)R.nb < L2) break;
            if (R.buf[L2 - 1] != end_mk(R.buf[0])) {
                memmove(R.buf, R.buf + 1, --R.nb);
                R.resyncs++;
                continue;
            }
            emit(R.buf);
            R.nb -= (size_t)L2;
            memmove(R.buf, R.buf + L2, R.nb);
        }
    }
}

static int new_pkt(ad_pkt_t *pk, int *np, int max, ad_pkt_t **cur, size_t *pl, uint8_t *err) {
    if (*cur) { (*cur)->b[1] = *err; (*cur)->b[4] = (uint8_t)*pl; (*cur)->n = 5 + *pl; }
    if (*np >= max) return 0;
    *cur = &pk[(*np)++];
    *pl = 0;
    *err = 0;
    (*cur)->b[0] = 100; (*cur)->b[2] = 0; (*cur)->b[3] = R.proto;
    return 1;
}

int ad_rec_flush(ad_pkt_t *pk, int max) {
    int np = 0;
    size_t pl = 0;
    uint8_t err = 0;
    ad_pkt_t *cur = NULL;
    if (R.proto == P_UART) {
        int i = 0;
        while (i < R.nu) {
            bool fl = R.u[i].st != 0;
            size_t need = 17 + (fl ? 3 : 0);
            if (!cur || pl + need > ADV_BLE_MAX_PAYLOAD)
                if (!new_pkt(pk, &np, max, &cur, &pl, &err)) return np;
            uint8_t *o = cur->b + 5 + pl;
            o[0] = 0x52; o[1] = 1; o[2] = (uint8_t)R.u[i].line;
            o[3] = 0x50; o[4] = 4; adv_put_le32(o + 5, R.baud);
            o[9] = 0x54; o[10] = 4; adv_put_le32(o + 11, R.u[i].ts);
            o[15] = 0x51; o[16] = 1; o[17] = R.u[i].d;
            size_t p = 18;
            if (fl) {
                o[p++] = 0x53; o[p++] = 1; o[p++] = R.u[i].st;
                if (R.u[i].st & 0x0B) err |= 0x40;
                if (R.u[i].st & 0x04) err |= 0x10;
                i++;
            } else {
                int line = R.u[i].line;
                i++;
                while (i < R.nu && !R.u[i].st && (R.u[i].line == line || bug() == 6) && pl + p < ADV_BLE_MAX_PAYLOAD) {
                    o[p++] = R.u[i].d;
                    o[16]++;
                    i++;
                }
            }
            pl += p;
        }
        R.nu = 0;
    } else {
        for (int i = 0; i < R.ngr; i++) {
            size_t gl = R.g[i].len;
            if (!cur || pl + gl > ADV_BLE_MAX_PAYLOAD)
                if (!new_pkt(pk, &np, max, &cur, &pl, &err)) return np;
            memcpy(cur->b + 5 + pl, R.groups + R.g[i].off, gl);
            pl += gl;
            err |= R.g[i].err;
        }
    }
    if (cur) { cur->b[1] = err; cur->b[4] = (uint8_t)pl; cur->n = 5 + pl; }
    R.ngr = 0;
    R.ng = 0;
    return np;
}

uint32_t ad_rec_resyncs(void) { return R.resyncs; }

/* ================= commands ================= */
static adv_fpga_t *CF;
static struct {
    uint32_t want_proto, want_baud;
    bool baud_set;
    uint32_t src, brp, i2c, spi, fmt;
    int want_state; /* ST_IDLE / ST_STREAMING / ST_ARMED */
} W;
static uint8_t cm[512], cmi[512], cdata[1 << 17];
static size_t cdn;

void ad_cmd_init(adv_fpga_t *f) {
    CF = f;
    ad_link_init();
    memset(&W, 0, sizeof W);
    W.want_proto = 0xFF;
    W.want_baud = 115200;
    W.brp = 3;
    W.fmt = 8;
}

static void one_xfer(void) {
    ad_link_ctrl(cm, sizeof cm);
    adv_fpga_transfer(CF, cm, cmi, sizeof cm);
    if (cdn > sizeof cdata - 4096) cdn = 0;
    ad_link_rx(cmi, sizeof cm, cdata, &cdn);
}

static int reg_op(int kind, uint8_t a, uint32_t v, uint32_t *out) {
    if (kind == 1) ad_link_reg_write(a, v);
    else ad_link_reg_read(a);
    for (int i = 0; i < 50; i++) {
        one_xfer();
        int r = ad_link_reg_result(out);
        if (r) return r;
    }
    L.op_kind = 0;
    return -1;
}

static void reconcile(void) {
    if (!L.have_state || bug() == 10) return;
    uint8_t st = L.last_state;
    if (W.want_state == ST_STREAMING && st != ST_STREAMING) {
        reg_op(1, R_PROTO_SEL, W.want_proto, NULL);
        if (W.baud_set) reg_op(1, R_UART_BAUD, W.want_baud, NULL);
        reg_op(1, R_CTRL, CTRL_STREAM, NULL);
    } else if (W.want_state == ST_IDLE && st == ST_STREAMING) {
        reg_op(1, R_CTRL, CTRL_STOP, NULL);
    }
}

void ad_cmd_run_link(int n) {
    for (int i = 0; i < n; i++) {
        one_xfer();
        reconcile();
    }
}

static bool cutoff_ok(void) {
    double ble = 0, link = 0;
    switch (W.want_proto) {
    case P_CAN: { double r = 24e6 / 12.0 / (W.brp + 1); ble = 2.04 * r; link = 1.40 * r; break; }
    case P_UART: {
        uint32_t db = W.fmt & 15, par = ((W.fmt >> 4) & 7) ? 1 : 0, st = (W.fmt & 0x80) ? 2 : 1;
        double k = 10.0 / (1 + db + par + st), lines = W.src == 1 ? 1 : 2;
        ble = 0.865 * lines * W.want_baud * k; link = 6.4 * lines * W.want_baud * k; break; }
    case P_I2C: ble = 2.51 * W.i2c; link = 1.93 * W.i2c; break;
    case P_SPI: ble = 3.63 * W.spi; link = 3.0 * W.spi; break;
    default: break;
    }
    return ble < 2e6 && link < 2.8e6;
}

static int check_setting(uint8_t a, uint32_t v) {
    switch (a) {
    case R_UART_BAUD: return v >= 300 && v <= (W.src == 0 ? 250000u : 1500000u);
    case R_UART_FORMAT: return v <= 0xFF && (v & 15) >= 5 && (v & 15) <= 9 && ((v >> 4) & 7) <= 4;
    case R_UART_SRC: return v <= 2 && !(v == 0 && W.want_baud > 250000);
    case R_CAN_BRP: return v >= 1 && v <= 0xFF;
    case R_SPI_MODE: return v <= 0x0F;
    case R_SPI_RATE: case R_I2C_RATE: return 1;
    default: return 0;
    }
}
static void remember(uint8_t a, uint32_t v) {
    switch (a) {
    case R_UART_BAUD: W.want_baud = v; W.baud_set = true; break;
    case R_UART_FORMAT: W.fmt = v; break;
    case R_UART_SRC: W.src = v; break;
    case R_CAN_BRP: W.brp = v; break;
    case R_SPI_RATE: W.spi = v; break;
    case R_I2C_RATE: W.i2c = v; break;
    }
}

size_t ad_cmd(const uint8_t *c, size_t n, uint8_t *rep, size_t max) {
    (void)max;
    uint8_t op = c[0], rid = n > 1 ? c[1] : 0;
    const uint8_t *a = c + 2;
    size_t na = n >= 2 ? n - 2 : 0;
    if (n == 1) { op = 0x02; rid = 0; a = c; na = 1; }
    rep[0] = op | 0x80;
    rep[1] = rid;
    size_t rn = 3;
    int s = 0;
    uint32_t v;
#define NEED(k) if (na != (k)) { s = 2; break; }
    switch (op) {
    case 0x01: NEED(0); memset(rep + 3, 0, 8); rn = 11; break;
    case 0x02: NEED(1);
        if (a[0] > 4) { s = 3; break; }
        s = reg_op(1, R_PROTO_SEL, a[0], NULL) == 1 ? 0 : 6;
        if (!s) W.want_proto = a[0];
        break;
    case 0x03: NEED(1);
        if (a[0] > 1 || (a[0] == 1 && !cutoff_ok())) { s = 3; break; }
        s = reg_op(1, R_CTRL, a[0] ? CTRL_STREAM : CTRL_STOP, NULL) == 1 ? 0 : 6;
        if (!s) W.want_state = a[0] ? ST_STREAMING : ST_IDLE;
        break;
    case 0x04: NEED(5) {
        uint32_t b = adv_le32(a + 1);
        uint32_t hi = (W.src == 0 && bug() != 9) ? 250000 : 1500000;
        if (a[0] > 3 || b < 300 || b > hi) { s = 3; break; }
        s = reg_op(1, R_UART_BAUD, b, NULL) == 1 ? 0 : 6;
        if (!s) W.want_baud = b, W.baud_set = true;
        break; }
    case 0x08: NEED(5) {
        uint32_t v8 = adv_le32(a + 1);
        if (!check_setting(a[0], v8)) { s = 3; break; }
        s = reg_op(1, a[0], v8, NULL) == 1 ? 0 : 6;
        if (!s) remember(a[0], v8);
        break; }
    case 0x09: NEED(1)
        if (!(a[0] >= 0x10 && a[0] <= 0x51 && CF->reg_exists[a[0]]) && a[0] != R_PROTO_SEL) { s = 3; break; }
        s = reg_op(2, a[0], 0, &v) == 1 ? 0 : 6;
        if (!s) { adv_put_le32(rep + 3, v); rn = 7; }
        break;
    case 0x0A: {
        if (na < 1 || na > 5) { s = 2; break; }
        uint8_t tl = a[0];
        uint32_t tg = 0;
        for (size_t i = 1; i < na; i++) tg |= (uint32_t)a[i] << (8 * (i - 1));
        uint8_t ln = tl & 7;
        bool ok = !(tl & ~0x17u);
        switch (W.want_proto) {
        case P_CAN: ok = ok && ln <= 1 && !(tg & 0x60000000u) && ((tg & 0x80000000u) || tg <= 0x7FF); break;
        case P_I2C: ok = ok && ln <= 1 && tg <= 0x7F; break;
        case P_SPI: case P_UART: ok = ok && ln <= 4; break;
        default: ok = false;
        }
        if (!ok) { s = 3; break; }
        s = reg_op(1, R_TRIG, tg, NULL) == 1 && reg_op(1, R_TRIG_LEN, tl, NULL) == 1 ? 0 : 6;
        break; }
    case 0x05: NEED(1);
        s = reg_op(2, R_UART_BAUD, 0, &v) == 1 ? 0 : 6;
        if (!s) { adv_put_le32(rep + 3, v); rn = 7; }
        break;
    case 0x0B: NEED(0); s = reg_op(1, R_CTRL, CTRL_ARM, NULL) == 1 ? 0 : 6; if (!s) W.want_state = ST_ARMED; break;
    case 0x0C: NEED(0); s = reg_op(1, R_CTRL, CTRL_STOP, NULL) == 1 ? 0 : 6; if (!s) W.want_state = ST_IDLE; break;
    case 0x0E: NEED(0); s = reg_op(1, R_CTRL, CTRL_DOWNLOAD, NULL) == 1 ? 0 : 6; if (!s) W.want_state = ST_IDLE; break;
    case 0x0D: NEED(0) {
        uint32_t st = 0, rb = 0;
        if (reg_op(2, R_STATUS, 0, &st) != 1 || reg_op(2, R_REC_BYTES, 0, &rb) != 1) { s = 6; break; }
        rep[3] = st & 0xFF; rep[4] = (st >> 8) & 0xFF; adv_put_le32(rep + 5, rb); rn = 9;
        break; }
    default: s = 1;
    }
    rep[2] = (uint8_t)s;
    if (s) rn = 3;
    return rn;
}

/* end-to-end hooks are firmware-only; the reference does not model the BLE sender */
void ad_link_ble(bool on) { (void)on; }
int ad_link_packets(ad_pkt_t *p, int max) { (void)p; (void)max; return 0; }
int ad_cmd_packets(ad_pkt_t *p, int max) { (void)p; (void)max; return 0; }
void ad_status(uint8_t *f, uint8_t *m) { *f = L.err; *m = 0; }
