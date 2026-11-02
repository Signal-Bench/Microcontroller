/*
 * mcu-adversary: record parser + BLE TLV encoder black-box tests
 * (FPGA §7, §7b, §8; MCU M7, M9; STATUS_TLV_PACKET_FORMAT.md).
 * Records are built by the adversary's own encoders; expected TLV bytes come
 * from the spec, not from the builder's code.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adv_mcu.h"

static int mutate;
static ad_pkt_t P[AD_MAX_PKTS];
static uint8_t stream[1 << 16];
static size_t nstream;
static uint8_t tlvs[1 << 16];
static size_t ntlvs;

/* Validate every packet header, check protocol, concatenate payloads. */
static int collect(uint8_t proto, const char *what, uint8_t *fpga_or, uint8_t *mcu_or) {
    int n = ad_rec_flush(P, AD_MAX_PKTS);
    ntlvs = 0;
    if (fpga_or) *fpga_or = 0;
    if (mcu_or) *mcu_or = 0;
    for (int i = 0; i < n; i++) {
        adv_ble_t h;
        const char *why;
        bool ok = adv_ble_parse(P[i].b, P[i].n, &h, &why);
        ADV_CHECK(ok, "%s: packet %d header invalid: %s", what, i, why ? why : "");
        if (!ok) {
            adv_hex("packet", P[i].b, P[i].n);
            continue;
        }
        ADV_CHECK(P[i].n <= 244, "%s: packet %d is %zu bytes (> 244)", what, i, P[i].n);
        ADV_CHECK(h.proto == proto, "%s: packet %d protocol %02X want %02X", what, i, h.proto, proto);
        adv_tlv_t t[128];
        int k = adv_tlv_split(h.payload, h.len, t, 128);
        ADV_CHECK(k >= 0, "%s: packet %d payload is not whole TLVs (group split?)", what, i);
        memcpy(tlvs + ntlvs, h.payload, h.len);
        ntlvs += h.len;
        if (fpga_or) *fpga_or |= h.fpga_err;
        if (mcu_or && h.mcu_err != 0xFF) *mcu_or |= h.mcu_err;
    }
    return n;
}

/* first-TLV tag of each packet must be a group start */
static void check_group_starts(const char *what, int npk, uint8_t start_tag) {
    for (int i = 0; i < npk; i++) {
        if (P[i].n <= 5) continue;
        uint8_t t0 = P[i].b[5];
        ADV_CHECK(t0 == start_tag || t0 == 0x03,
                  "%s: packet %d payload starts with tag %02X, want group start %02X", what, i, t0,
                  start_tag);
    }
}

/* drop optional 03 Overflow TLVs */
static size_t strip_overflow(uint8_t *b, size_t n) {
    size_t i = 0, o = 0;
    while (i + 2 <= n) {
        size_t l = 2 + b[i + 1];
        if (b[i] != 0x03) {
            memmove(b + o, b + i, l);
            o += l;
        }
        i += l;
    }
    return o;
}

/* ---------------- CAN ---------------- */
static void t_can(void) {
    adv_can_t cases[24];
    int nc = 0;
    memset(cases, 0, sizeof cases);
    for (int dlc = 0; dlc <= 8; dlc++) { /* 11-bit, DLC 0-8 */
        adv_can_t *c = &cases[nc++];
        c->id = 0x7FF - dlc;
        c->dlc = dlc;
        c->ack_ok = c->crc_ok = true;
        for (int i = 0; i < 8; i++) c->data[i] = (uint8_t)(0xA0 + dlc * 8 + i);
        c->ts = 1000u * dlc;
    }
    { adv_can_t *c = &cases[nc++]; c->ide = true; c->id = 0x1FFFFFFF; c->dlc = 8; c->ack_ok = c->crc_ok = 1; c->ts = 0xFFFFFFFF; for (int i = 0; i < 8; i++) c->data[i] = 0xAA; }
    { adv_can_t *c = &cases[nc++]; c->ide = true; c->id = 0x123; c->dlc = 2; c->data[0] = 0x55; c->data[1] = 0xAA; c->ts = 0x01000000; }
    { adv_can_t *c = &cases[nc++]; c->rtr = true; c->id = 0x10; c->dlc = 4; c->ts = 7; }      /* RTR: no 42 */
    { adv_can_t *c = &cases[nc++]; c->id = 0x11; c->dlc = 15; for (int i = 0; i < 8; i++) c->data[i] = (uint8_t)i; } /* clamp */
    { adv_can_t *c = &cases[nc++]; c->id = 0x12; c->dlc = 1; c->err = 2; c->data[0] = 0x5A; }  /* CRC error */
    { adv_can_t *c = &cases[nc++]; c->id = 0x13; c->dlc = 1; c->dropped = true; c->data[0] = 1; }
    { adv_can_t *c = &cases[nc++]; c->id = 0x14; c->dlc = 0; c->overload = true; c->err = 6; }

    /* each record alone: exact group bytes */
    for (int i = 0; i < nc; i++) {
        ad_rec_init(P_CAN, 0);
        adv_can_rec(stream, &cases[i]);
        ad_rec_feed(stream, CAN_REC_LEN);
        uint8_t fe, me;
        char what[64];
        snprintf(what, sizeof what, "CAN case %d (id %X ide %d dlc %d)", i, cases[i].id,
                 cases[i].ide, cases[i].dlc);
        collect(P_CAN, what, &fe, &me);
        uint8_t exp[64];
        size_t ne = adv_tlv_can(exp, &cases[i], false);
        if (mutate == 1 && i == 0) exp[2] ^= 1;
        ntlvs = strip_overflow(tlvs, ntlvs);
        adv_mem_eq(what, tlvs, ntlvs, exp, ne);
        bool cap_err = cases[i].err != 0;
        ADV_CHECK(!!(fe & 0x40) == cap_err, "%s: FPGA-errors bit 40 %s (byte %02X)", what,
                  cap_err ? "must be set for a CAN error code" : "must be clear", fe);
        if (cases[i].dropped)
            ADV_CHECK((fe & 0x10) || (me & 0x40), "%s: dropped record must show loss (fpga %02X mcu %02X)",
                      what, fe, me);
    }

    /* batching: 40 DLC-8 records -> 8 groups per packet, none split, order kept */
    ad_rec_init(P_CAN, 0);
    uint8_t exp[4096];
    size_t ne = 0;
    nstream = 0;
    for (int k = 0; k < 40; k++) {
        adv_can_t c = {.id = (uint32_t)k, .dlc = 8, .ack_ok = 1, .crc_ok = 1, .ts = (uint32_t)k * 114};
        for (int i = 0; i < 8; i++) c.data[i] = (uint8_t)(k ^ i);
        adv_can_rec(stream + nstream, &c);
        nstream += CAN_REC_LEN;
        ne += adv_tlv_can(exp + ne, &c, false);
    }
    /* feed in awkward chunks so records straddle feeds (records straddle frames) */
    for (size_t off = 0; off < nstream;) {
        size_t ch = 1 + (off * 7) % 33;
        if (off + ch > nstream) ch = nstream - off;
        ad_rec_feed(stream + off, ch);
        off += ch;
    }
    int npk = collect(P_CAN, "CAN batch of 40", NULL, NULL);
    check_group_starts("CAN batch", npk, 0x40);
    ntlvs = strip_overflow(tlvs, ntlvs);
    adv_mem_eq("CAN batch of 40, groups in order", tlvs, ntlvs, exp, ne);
    ADV_CHECK(npk == 5, "CAN batch: 8 DLC-8 groups fit 237 B, so 40 records -> 5 packets (got %d)", npk);
}

/* ---------------- DIO ---------------- */
static void t_dio(void) {
    adv_dio_t d[] = {
        {0x7D, 0x00, 0},          /* starting snapshot: all 7 high, edge mask 0, ts 0 */
        {0x7C, 0x01, 12345},      /* IDC1 fell */
        {0xFD, 0x80, 0x01020304}, /* IDC8 rose */
        {0x00, 0xFD, 0xFFFFFFFF}, /* every channel fell */
    };
    ad_rec_init(P_DIO, 0);
    uint8_t exp[256];
    size_t ne = 0;
    for (size_t i = 0; i < 4; i++) {
        adv_dio_rec(stream, &d[i]);
        ad_rec_feed(stream, DIO_REC_LEN);
        ne += adv_tlv_dio(exp + ne, &d[i]);
    }
    if (mutate == 2) exp[2] ^= 0x80;
    uint8_t fe, me;
    int npk = collect(P_DIO, "DIO", &fe, &me);
    check_group_starts("DIO", npk, 0x30);
    adv_mem_eq("DIO groups 30/31/32 (levels, edge mask, ts LE)", tlvs, ntlvs, exp, ne);
    ADV_CHECK(fe == 0, "DIO clean records: FPGA errors 0 (got %02X)", fe);

    /* bit 1 (IDC2) must never be reported high to the app */
    ad_rec_init(P_DIO, 0);
    adv_dio_t bad = {0x02, 0x02, 5};
    adv_dio_rec(stream, &bad);
    ad_rec_feed(stream, DIO_REC_LEN);
    collect(P_DIO, "DIO IDC2", NULL, NULL);
    adv_tlv_t t[8];
    int k = adv_tlv_split(tlvs, ntlvs, t, 8);
    ADV_CHECK(k >= 1 && t[0].tag == 0x30 && !(t[0].val[0] & 0x02),
              "[soft, S12] DIO levels bit 1 (IDC2) reported 0 even if the FPGA set it");

    /* many DIO groups: payload <= 239, groups of 12 B -> 19 per packet */
    ad_rec_init(P_DIO, 0);
    ne = 0;
    for (int i = 0; i < 50; i++) {
        adv_dio_t x = {(uint8_t)(i & 0xFD), (uint8_t)((i * 3) & 0xFD), (uint32_t)i * 5000};
        adv_dio_rec(stream, &x);
        ad_rec_feed(stream, DIO_REC_LEN);
    }
    npk = collect(P_DIO, "DIO x50", NULL, NULL);
    check_group_starts("DIO x50", npk, 0x30);
    ADV_CHECK(ntlvs == 50 * 12, "DIO x50: all 50 groups delivered (%zu B)", ntlvs);
    ADV_CHECK(npk == 3, "DIO x50: 19 groups (228 B) per packet -> 3 packets (got %d)", npk);
}

/* ---------------- UART ---------------- */
static void uart_feed(const adv_uart_t *u) {
    uint8_t r[8];
    adv_uart_rec(r, u);
    ad_rec_feed(r, 8);
}

static void t_uart(void) {
    const uint32_t baud = 115200;
    ad_rec_init(P_UART, baud);
    adv_uart_t a = {.data = 'A', .ts = 10000}, b = {.data = 'T', .ts = 10087};
    uart_feed(&a);
    uart_feed(&b);
    uint8_t fe, me;
    collect(P_UART, "UART RX 'AT'", &fe, &me);
    const uint8_t exp[] = {0x52, 1, 0x00, 0x50, 4, 0x00, 0xC2, 0x01, 0x00,
                           0x54, 4, 0x10, 0x27, 0x00, 0x00, 0x51, 2, 0x41, 0x54};
    uint8_t e2[sizeof exp];
    memcpy(e2, exp, sizeof exp);
    if (mutate == 3) e2[17] = 'B';
    adv_mem_eq("UART RX run (doc example: 52 ch, 50 baud, 54 ts, 51 data)", tlvs, ntlvs, e2, sizeof e2);
    ADV_CHECK(fe == 0, "UART clean: FPGA errors 0 (got %02X)", fe);

    /* RX then TX: two groups, distinct 52 values, bytes never merged */
    ad_rec_init(P_UART, baud);
    adv_uart_t r1 = {.data = 'O', .ts = 1}, t1 = {.tx = 1, .data = 'K', .ts = 2},
               r2 = {.data = 'x', .ts = 3};
    uart_feed(&r1);
    uart_feed(&t1);
    uart_feed(&r2);
    collect(P_UART, "UART RX/TX interleave", NULL, NULL);
    adv_tlv_t t[64];
    int k = adv_tlv_split(tlvs, ntlvs, t, 64);
    int groups = 0;
    uint8_t chans[8] = {0}, datas[8] = {0};
    for (int i = 0; i < k; i++) {
        if (t[i].tag == 0x52 && groups < 8) chans[groups++] = t[i].val[0];
        if (t[i].tag == 0x51 && groups > 0 && groups <= 8) datas[groups - 1] = t[i].len == 1 ? t[i].val[0] : 0xFF;
    }
    ADV_CHECK(groups == 3, "UART RX,TX,RX: three groups (got %d)", groups);
    ADV_CHECK(chans[0] == 0 && chans[1] == 1 && chans[2] == 0,
              "UART 52 channel: RX=0, TX=1 [assumption, S3] (got %d %d %d)", chans[0], chans[1], chans[2]);
    ADV_CHECK(datas[0] == 'O' && datas[1] == 'K' && datas[2] == 'x', "UART data per group");

    /* framing / break / parity: status TLV 53 and FPGA-errors bit 40 */
    struct { adv_uart_t u; uint8_t bit; const char *nm; } fl[] = {
        {{.framing = 1, .data = 0x31, .ts = 50}, 0x01, "framing"},
        {{.brk = 1, .framing = 1, .data = 0x00, .ts = 60}, 0x02, "break"},
        {{.parity_err = 1, .data = 0x32, .ts = 70}, 0x00, "parity (bit unspecified, S3)"},
    };
    for (int i = 0; i < 3; i++) {
        ad_rec_init(P_UART, baud);
        adv_uart_t ok = {.data = 'q', .ts = 40};
        uart_feed(&ok);
        uart_feed(&fl[i].u);
        collect(P_UART, fl[i].nm, &fe, &me);
        k = adv_tlv_split(tlvs, ntlvs, t, 64);
        uint8_t st = 0;
        int nst = 0, n51 = 0;
        for (int j = 0; j < k; j++) {
            if (t[j].tag == 0x53) { st |= t[j].val[0]; nst++; }
            if (t[j].tag == 0x51) n51 += t[j].len;
        }
        ADV_CHECK(n51 == 2, "UART %s: both bytes delivered (%d)", fl[i].nm, n51);
        ADV_CHECK(nst >= 1 && (fl[i].bit ? (st & fl[i].bit) : st != 0),
                  "UART %s: status TLV 53 present with its flag (st %02X)", fl[i].nm, st);
        ADV_CHECK(fe & 0x40, "UART %s: FPGA-errors bit 40 set (got %02X)", fl[i].nm, fe);
        /* the flagged byte must be identifiable: it is the last byte of the group
           that carries 53 (status describes the run's last byte, or the byte is alone) */
        int last51 = -1;
        bool ok53 = false;
        for (int j = 0; j < k; j++) {
            if (t[j].tag == 0x51) last51 = j;
            if (t[j].tag == 0x53 && last51 >= 0)
                ok53 = t[last51].val[t[last51].len - 1] == fl[i].u.data;
        }
        ADV_CHECK(ok53, "UART %s: the group with 53 ends with the flagged byte", fl[i].nm);
    }

    /* 500 clean RX bytes: all delivered, payload <= 239, run split at packet limit */
    ad_rec_init(P_UART, baud);
    for (int i = 0; i < 500; i++) {
        adv_uart_t u = {.data = (uint8_t)i, .ts = (uint32_t)(i * 87)};
        uart_feed(&u);
    }
    int npk = collect(P_UART, "UART 500 bytes", NULL, NULL);
    check_group_starts("UART 500", npk, 0x52);
    k = adv_tlv_split(tlvs, ntlvs, t, 64);
    size_t nd = 0;
    bool order = true;
    uint32_t prev_ts = 0;
    for (int j = 0; j < k; j++) {
        if (t[j].tag == 0x51) {
            for (int q = 0; q < t[j].len; q++) order &= t[j].val[q] == (uint8_t)(nd + q);
            nd += t[j].len;
        }
        if (t[j].tag == 0x54) {
            uint32_t ts = adv_le32(t[j].val);
            order &= ts == (uint32_t)(nd * 87) && (nd == 0 || ts > prev_ts);
            prev_ts = ts;
        }
    }
    ADV_CHECK(nd == 500 && order, "UART 500 bytes: all bytes in order, 54 = first byte's ts (nd %zu)", nd);
    ADV_CHECK(npk == 3, "UART 500: 222 bytes per packet -> 3 packets (got %d)", npk);
}

/* ---------------- I2C ---------------- */
static const adv_tlv_t *find(adv_tlv_t *t, int k, uint8_t tag, int nth) {
    for (int i = 0; i < k; i++)
        if (t[i].tag == tag && nth-- == 0) return &t[i];
    return NULL;
}

static void t_i2c(void) {
    adv_i2c_t w = {.addr = 0x50, .len = 3, .data = {0x00, 0x10, 0xFE}, .ack = 0x10F, .stop = 1, .ts = 0xABCDEF01};
    adv_i2c_t r = {.addr = 0x50, .rw = 1, .rstart = 1, .len = 2, .data = {0x5A, 0xA5}, .ack = 0x102, .stop = 1, .ts = 0xABCDEF99};
    adv_i2c_t nak = {.addr = 0x3C, .len = 0, .ack = 0x000, .stop = 1, .ts = 7};
    adv_i2c_t big1 = {.addr = 0x68, .len = 8, .data = {1, 2, 3, 4, 5, 6, 7, 8}, .ack = 0x1FF, .ts = 100};
    adv_i2c_t big2 = {.addr = 0x68, .len = 4, .data = {9, 10, 11, 12}, .ack = 0x10F, .cont = 1, .stop = 1, .ts = 100};
    adv_i2c_t *rs[] = {&w, &r, &nak, &big1, &big2};
    ad_rec_init(P_I2C, 0);
    for (int i = 0; i < 5; i++) {
        adv_i2c_rec(stream, rs[i]);
        ad_rec_feed(stream, I2C_REC_LEN);
    }
    uint8_t fe, me;
    int npk = collect(P_I2C, "I2C", &fe, &me);
    check_group_starts("I2C", npk, 0x20);
    adv_tlv_t t[128];
    int k = adv_tlv_split(tlvs, ntlvs, t, 128);
    int g = 0;
    for (int i = 0; i < k; i++) g += t[i].tag == 0x20;
    ADV_CHECK(g == 5, "I2C: one group (tag 20) per record (got %d)", g);
    /* walk groups */
    int gi = -1;
    uint8_t addrv[5][4] = {{0}}, alen[5] = {0}, st[5] = {0};
    bool have_st[5] = {0};
    for (int i = 0; i < k; i++) {
        if (t[i].tag == 0x20) {
            gi++;
            if (gi < 5) { alen[gi] = t[i].len; memcpy(addrv[gi], t[i].val, t[i].len > 4 ? 4 : t[i].len); }
            continue;
        }
        if (gi < 0 || gi >= 5) continue;
        adv_i2c_t *x = rs[gi];
        if (t[i].tag == 0x21) {
            bool ok = t[i].len == x->len && !memcmp(t[i].val, x->data, x->len);
            if (mutate == 4 && gi == 0) ok = !ok;
            ADV_CHECK(ok, "I2C group %d: 21 data = record's %d bytes", gi, x->len);
        } else if (t[i].tag == 0x24) {
            ADV_CHECK(t[i].len == 4 && adv_le32(t[i].val) == x->ts, "I2C group %d: 24 ts LE32 = %08X", gi, x->ts);
        } else if (t[i].tag == 0x23) {
            have_st[gi] = true;
            st[gi] = t[i].val[0];
        } else if (t[i].tag == 0x22) {
            ADV_CHECK(t[i].len >= 1 && t[i].len <= 2, "I2C group %d: 22 ACK mask 1-2 bytes (len %d)", gi, t[i].len);
        } else {
            ADV_CHECK(0, "I2C group %d: unexpected tag %02X", gi, t[i].tag);
        }
    }
    for (int i = 0; i < 5 && i <= gi; i++) {
        uint8_t a = rs[i]->addr, rw = rs[i]->rw;
        bool ok = alen[i] == 1 && (addrv[i][0] == (uint8_t)((a << 1) | rw) || addrv[i][0] == (uint8_t)(a | (rw << 7)));
        ADV_CHECK(ok, "I2C group %d: 20 carries address %02X + R/W %d in one byte (got len %d val %02X) [encoding S4]",
                  i, a, rw, alen[i], addrv[i][0]);
    }
    /* data-less NACKed transaction: no 21, or empty 21 */
    ADV_CHECK(find(t, k, 0x22, 0) != NULL, "I2C: 22 ACK/NACK mask present");
    ADV_CHECK(have_st[4] && (!have_st[3] || st[3] != st[4]),
              "I2C: CONT record's 23 status differs from the first part (split visible)");
    ADV_CHECK(have_st[1] && (!have_st[0] || st[0] != st[1]),
              "I2C: repeated START visible in 23 status");
    ADV_CHECK(!(fe & 0x06), "I2C clean records: no RATE_ERR/BUS_STUCK bits (got %02X)", fe);
}

/* ---------------- SPI ---------------- */
static void t_spi(void) {
    adv_spi_t a = {.cs_end = 1, .count = 3, .mosi = {0x9F, 0, 0}, .miso = {0xFF, 0xEF, 0x40}, .ts = 0x11223344};
    adv_spi_t b1 = {.count = 8, .mosi = {1, 2, 3, 4, 5, 6, 7, 8}, .miso = {8, 7, 6, 5, 4, 3, 2, 1}, .ts = 500};
    adv_spi_t b2 = {.cont = 1, .cs_end = 1, .count = 1, .mosi = {0xAA}, .miso = {0x55}, .ts = 500};
    adv_spi_t *rs[] = {&a, &b1, &b2};
    ad_rec_init(P_SPI, 0);
    for (int i = 0; i < 3; i++) {
        adv_spi_rec(stream, rs[i]);
        ad_rec_feed(stream, SPI_REC_LEN);
    }
    int npk = collect(P_SPI, "SPI", NULL, NULL);
    check_group_starts("SPI", npk, 0x60);
    adv_tlv_t t[64];
    int k = adv_tlv_split(tlvs, ntlvs, t, 64);
    int gi = -1;
    uint8_t st[3] = {0};
    bool hst[3] = {0}, hmiso[3] = {0}, hts[3] = {0};
    for (int i = 0; i < k; i++) {
        if (t[i].tag == 0x60) {
            gi++;
            if (gi >= 3) break;
            bool ok = t[i].len == rs[gi]->count && !memcmp(t[i].val, rs[gi]->mosi, rs[gi]->count);
            if (mutate == 5 && gi == 0) ok = !ok;
            ADV_CHECK(ok, "SPI group %d: 60 MOSI = %d bytes", gi, rs[gi]->count);
            continue;
        }
        if (gi < 0) { ADV_CHECK(0, "SPI: tag %02X before any 60", t[i].tag); continue; }
        if (t[i].tag == 0x61) {
            hmiso[gi] = true;
            ADV_CHECK(t[i].len == rs[gi]->count && !memcmp(t[i].val, rs[gi]->miso, rs[gi]->count),
                      "SPI group %d: 61 MISO = %d bytes", gi, rs[gi]->count);
        } else if (t[i].tag == 0x62) {
            hst[gi] = true;
            st[gi] = t[i].val[0];
        } else if (t[i].tag == 0x63) {
            hts[gi] = true;
            ADV_CHECK(t[i].len == 4 && adv_le32(t[i].val) == rs[gi]->ts, "SPI group %d: 63 ts LE32", gi);
        } else {
            ADV_CHECK(0, "SPI group %d: unexpected tag %02X", gi, t[i].tag);
        }
    }
    ADV_CHECK(gi == 2, "SPI: 3 groups (got %d)", gi + 1);
    for (int i = 0; i < 3; i++) ADV_CHECK(hmiso[i] && hts[i], "SPI group %d has 61 and 63", i);
    ADV_CHECK(hst[2] && (!hst[1] || st[1] != st[2]), "SPI: CONT/CS-ended visible in 62 status");
}

/* ---------------- resync ---------------- */
static void t_resync(void) {
    adv_can_t c = {.id = 0x321, .dlc = 2, .data = {0xAA, 0x55}, .ack_ok = 1, .crc_ok = 1, .ts = 42};
    uint8_t rec[20], exp[64];
    adv_can_rec(rec, &c);
    size_t ne = adv_tlv_can(exp, &c, false);

    /* garbage before a record */
    ad_rec_init(P_CAN, 0);
    uint32_t r0 = ad_rec_resyncs();
    const uint8_t junk[] = {0x13, 0x37, 0x00, 0xFF, 0x55};
    ad_rec_feed(junk, sizeof junk);
    ad_rec_feed(rec, 20);
    uint8_t fe, me;
    collect(P_CAN, "CAN after garbage", &fe, &me);
    ntlvs = strip_overflow(tlvs, ntlvs);
    adv_mem_eq("CAN record decoded after leading garbage", tlvs, ntlvs, exp, ne);
    ADV_CHECK(ad_rec_resyncs() > r0 || (me & 0x02), "garbage noticed by the parser (resync or skipped-byte count)");

    /* misaligned: half a record, then a whole one */
    ad_rec_init(P_CAN, 0);
    ad_rec_feed(rec, 10);
    ad_rec_feed(rec, 20);
    collect(P_CAN, "CAN half+whole", NULL, NULL);
    ntlvs = strip_overflow(tlvs, ntlvs);
    adv_mem_eq("CAN: truncated record dropped, following record decoded", tlvs, ntlvs, exp, ne);

    /* record with a bad end marker must not be emitted */
    ad_rec_init(P_CAN, 0);
    uint8_t bad[20];
    memcpy(bad, rec, 20);
    bad[19] = 0x56;
    ad_rec_feed(bad, 20);
    ad_rec_feed(rec, 20);
    collect(P_CAN, "CAN bad end marker", NULL, NULL);
    ntlvs = strip_overflow(tlvs, ntlvs);
    adv_mem_eq("CAN: bad end marker rejected, next record decoded", tlvs, ntlvs, exp, ne);

    /* DIO: misaligned by one byte */
    ad_rec_init(P_DIO, 0);
    adv_dio_t d = {0x05, 0x04, 77};
    uint8_t dr[9] = {0x00};
    adv_dio_rec(dr + 1, &d);
    ad_rec_feed(dr, 9);
    collect(P_DIO, "DIO misaligned", NULL, NULL);
    ne = adv_tlv_dio(exp, &d);
    adv_mem_eq("DIO record after 1 stray byte", tlvs, ntlvs, exp, ne);

    /* I2C invalid length (9) must not produce a group with 9 data bytes */
    ad_rec_init(P_I2C, 0);
    adv_i2c_t bi = {.addr = 1, .len = 9, .ts = 1};
    uint8_t ir[20];
    adv_i2c_rec(ir, &bi);
    ad_rec_feed(ir, 20);
    collect(P_I2C, "I2C len 9", NULL, NULL);
    adv_tlv_t t[16];
    int k = adv_tlv_split(tlvs, ntlvs, t, 16);
    const adv_tlv_t *d21 = find(t, k, 0x21, 0);
    ADV_CHECK(!d21 || d21->len <= 8, "I2C record with length 9 not passed through as 9 bytes");

    /* SPI count 9: same */
    ad_rec_init(P_SPI, 0);
    adv_spi_t bs = {.count = 9, .ts = 1};
    uint8_t sr[24];
    adv_spi_rec(sr, &bs);
    ad_rec_feed(sr, 24);
    collect(P_SPI, "SPI count 9", NULL, NULL);
    k = adv_tlv_split(tlvs, ntlvs, t, 16);
    const adv_tlv_t *d60 = find(t, k, 0x60, 0);
    ADV_CHECK(!d60 || d60->len <= 8, "SPI record with count 9 not passed through as 9 bytes");
}

/* ------- exact bytes per the encodings mcu-builder documented for the app
   (signalbench_link_records.h comments; spec leaves them open, S3-S5) ------- */
static void t_documented(void) {
    /* I2C: 20 = addr<<1|rw; 21 data (omitted if 0); 22 = 2 B LE ack; 23 = flags w/o R/W; 24 ts LE */
    adv_i2c_t r = {.addr = 0x50, .rw = 1, .rstart = 1, .stop = 1, .len = 2, .data = {0x5A, 0xA5}, .ack = 0x102, .ts = 0x01020304};
    ad_rec_init(P_I2C, 0);
    adv_i2c_rec(stream, &r);
    ad_rec_feed(stream, I2C_REC_LEN);
    collect(P_I2C, "I2C documented", NULL, NULL);
    const uint8_t ie[] = {0x20, 1, 0xA1, 0x21, 2, 0x5A, 0xA5, 0x22, 2, 0x02, 0x01, 0x23, 1, 0x60, 0x24, 4, 4, 3, 2, 1};
    adv_mem_eq("I2C group, documented encoding", tlvs, ntlvs, ie, sizeof ie);
    adv_i2c_t r0 = {.addr = 0x3C, .len = 0, .ack = 0x000, .stop = 1, .timeout = 0, .cont = 1, .ts = 9};
    ad_rec_init(P_I2C, 0);
    adv_i2c_rec(stream, &r0);
    ad_rec_feed(stream, I2C_REC_LEN);
    collect(P_I2C, "I2C NACK no data", NULL, NULL);
    const uint8_t ie0[] = {0x20, 1, 0x78, 0x22, 2, 0x00, 0x00, 0x23, 1, 0x24, 0x24, 4, 9, 0, 0, 0};
    adv_mem_eq("I2C address NACK, no data, CONT: no 21", tlvs, ntlvs, ie0, sizeof ie0);
    /* SPI: 60 MOSI (also when 0), 61 MISO, 62 flags, 63 ts */
    adv_spi_t s = {.cs_end = 1, .cont = 1, .count = 2, .mosi = {1, 2}, .miso = {3, 4}, .ts = 0x10};
    ad_rec_init(P_SPI, 0);
    adv_spi_rec(stream, &s);
    ad_rec_feed(stream, SPI_REC_LEN);
    collect(P_SPI, "SPI documented", NULL, NULL);
    const uint8_t se[] = {0x60, 2, 1, 2, 0x61, 2, 3, 4, 0x62, 1, 0xC0, 0x63, 4, 0x10, 0, 0, 0};
    adv_mem_eq("SPI group, documented encoding", tlvs, ntlvs, se, sizeof se);
    adv_spi_t s0 = {.count = 0, .ts = 1};
    ad_rec_init(P_SPI, 0);
    adv_spi_rec(stream, &s0);
    ad_rec_feed(stream, SPI_REC_LEN);
    collect(P_SPI, "SPI empty", NULL, NULL);
    const uint8_t se0[] = {0x60, 0, 0x61, 0, 0x62, 1, 0x00, 0x63, 4, 1, 0, 0, 0};
    adv_mem_eq("SPI count 0: 60 still starts the group", tlvs, ntlvs, se0, sizeof se0);
    /* UART 9-bit: TLV 55, bit k = data bit 8 of byte k, only when any is set */
    ad_rec_init(P_UART, 9600);
    adv_uart_t u[3] = {{.data = 0x11, .bit8 = 1, .ts = 0}, {.data = 0x22, .ts = 1042}, {.data = 0x33, .bit8 = 1, .ts = 2084}};
    for (int i = 0; i < 3; i++) uart_feed(&u[i]);
    collect(P_UART, "UART 9-bit", NULL, NULL);
    const uint8_t ue[] = {0x52, 1, 0, 0x50, 4, 0x80, 0x25, 0, 0, 0x54, 4, 0, 0, 0, 0, 0x51, 3, 0x11, 0x22, 0x33, 0x55, 1, 0x05};
    adv_mem_eq("UART 9-bit data: 55 = 05 (bytes 0 and 2 have bit 8)", tlvs, ntlvs, ue, sizeof ue);
    /* UART gap rule: start-to-start gap > 11 byte times (115200: 954.9 us) starts a run */
    ad_rec_init(P_UART, 115200);
    adv_uart_t g[3] = {{.data = 'a', .ts = 0}, {.data = 'b', .ts = 954}, {.data = 'c', .ts = 954 + 1000}};
    for (int i = 0; i < 3; i++) uart_feed(&g[i]);
    collect(P_UART, "UART gap", NULL, NULL);
    adv_tlv_t t[32];
    int k = adv_tlv_split(tlvs, ntlvs, t, 32), runs = 0;
    for (int i = 0; i < k; i++) runs += t[i].tag == 0x52;
    ADV_CHECK(runs == 2, "UART gap rule: 954 us keeps the run, 1000 us splits it (2 runs, got %d)", runs);
    /* UART: record with the dropped bit starts a new run with 53 bit 2 */
    ad_rec_init(P_UART, 115200);
    adv_uart_t d[2] = {{.data = 'x', .ts = 0}, {.data = 'y', .dropped = 1, .ts = 87}};
    for (int i = 0; i < 2; i++) uart_feed(&d[i]);
    uint8_t fe, me;
    collect(P_UART, "UART dropped", &fe, &me);
    k = adv_tlv_split(tlvs, ntlvs, t, 32);
    runs = 0;
    uint8_t st = 0;
    for (int i = 0; i < k; i++) { runs += t[i].tag == 0x52; if (t[i].tag == 0x53) st |= t[i].val[0]; }
    ADV_CHECK(runs == 2 && (st & 0x04) && (fe & 0x10), "UART dropped bit: new run, 53 bit 2, FPGA 10 (runs %d st %02X fe %02X)", runs, st, fe);
    /* CAN dropped bit -> 43 byte 1 bit 0 and FPGA 10 */
    adv_can_t c = {.id = 5, .dlc = 0, .dropped = 1};
    ad_rec_init(P_CAN, 0);
    adv_can_rec(stream, &c);
    ad_rec_feed(stream, 20);
    collect(P_CAN, "CAN dropped", &fe, &me);
    uint8_t ce[32];
    size_t nce = adv_tlv_can(ce, &c, false);
    ntlvs = strip_overflow(tlvs, ntlvs);
    adv_mem_eq("CAN dropped record: 43 byte 1 bit 0", tlvs, ntlvs, ce, nce);
}

int main(int argc, char **argv) {
    if (argc > 2 && !strcmp(argv[1], "-m")) mutate = atoi(argv[2]);
    t_can();
    t_dio();
    t_uart();
    t_i2c();
    t_spi();
    t_resync();
#ifndef ADV_REF
    t_documented(); /* builder-chosen encodings: firmware only */
#endif
    return adv_summary("test_adv_ble");
}
