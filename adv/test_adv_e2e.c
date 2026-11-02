/*
 * mcu-adversary: end-to-end firmware tests. FPGA model -> link v2 -> engine
 * -> BLE packets, decoded with the adversary's own decoder.
 * (FPGA §4-§6, MCU M2, M3, M6, M9; STATUS_TLV_PACKET_FORMAT.md)
 * Firmware-only (fw_e2e): the reference doesn't model the BLE sender; key
 * checks have -m N mutations instead.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adv_mcu.h"

static adv_fpga_t F;
static int mutate;
static uint8_t mosi[4096], miso[4096];
static ad_pkt_t P[4096];
static uint8_t dummy[1 << 16];
static size_t ndummy;

static bool xfer(size_t rl, bool bad_mosi) {
    memset(mosi, 0, rl);
    ad_link_ctrl(mosi, rl);
    if (bad_mosi) mosi[4] ^= 0x01;
    adv_fpga_transfer(&F, mosi, miso, rl);
    ndummy = 0;
    return ad_link_rx(miso, rl, dummy, &ndummy);
}
static int run_op(size_t rl, int n) {
    uint32_t v;
    int r = 0;
    for (int i = 0; i < n && (r = ad_link_reg_result(&v)) == 0; i++) xfer(rl, false);
    return ad_link_reg_result(&v);
}
static void setup_stream(uint8_t proto) {
    adv_fpga_init(&F);
    ad_link_init();
    ad_link_ble(true);
    ad_link_reg_write(R_PROTO_SEL, proto);
    run_op(512, 50);
    ad_link_stream(true);
    run_op(512, 50);
    for (int i = 0; i < 5; i++) xfer(512, false);
    ad_link_packets(P, 4096);
}

typedef struct {
    uint8_t tlv[1 << 17];
    size_t n;
    uint8_t fpga_or, mcu_or;
    uint32_t overflow_sum;
    int pkts, bad;
} coll_t;
static coll_t C;

static void collect(uint8_t proto, ad_pkt_t *p, int n) {
    for (int i = 0; i < n; i++) {
        adv_ble_t h;
        const char *why;
        if (!adv_ble_parse(p[i].b, p[i].n, &h, &why)) {
            C.bad++;
            printf("  bad packet: %s\n", why);
            continue;
        }
        C.pkts++;
        if (h.proto != proto) C.bad++;
        C.fpga_or |= h.fpga_err;
        C.mcu_or |= h.mcu_err;
        adv_tlv_t t[128];
        int k = adv_tlv_split(h.payload, h.len, t, 128);
        if (k < 0) { C.bad++; continue; }
        for (int j = 0; j < k; j++) {
            if (t[j].tag == 0x03 && t[j].len == 2) {
                C.overflow_sum += adv_le16(t[j].val);
                continue;
            }
            C.tlv[C.n++] = t[j].tag;
            C.tlv[C.n++] = t[j].len;
            memcpy(C.tlv + C.n, t[j].val, t[j].len);
            C.n += t[j].len;
        }
    }
}

/* E1: CAN through the whole pipeline with faults: groups exactly once, in order */
static void e1_can_stream(void) {
    setup_stream(P_CAN);
    memset(&C, 0, sizeof C);
    static uint8_t exp[1 << 17];
    size_t ne = 0;
    uint32_t rs = 12345;
    for (int t = 0; t < 400; t++) {
        for (int k = 0; k < 3; k++) {
            rs = rs * 1103515245 + 12345;
            adv_can_t c = {.id = (rs >> 8) & 0x7FF, .dlc = (uint8_t)((rs >> 4) % 9), .ack_ok = 1, .crc_ok = 1,
                           .ts = (uint32_t)(t * 3 + k)};
            if (k == 2 && t % 7 == 0) { c.ide = 1; c.id = rs & 0x1FFFFFFF; }
            for (int i = 0; i < 8; i++) c.data[i] = (uint8_t)(rs >> i);
            uint8_t r[20];
            adv_can_rec(r, &c);
            if (adv_fpga_push_record(&F, r, 20)) ne += adv_tlv_can(exp + ne, &c, false);
        }
        if (t % 11 == 3) F.corrupt_next_frames = 1;
        if (t % 13 == 5) F.corrupt_next_payload = 1;
        xfer(256, t % 17 == 9);
        int n = ad_link_packets(P, 4096);
        collect(P_CAN, P, n);
    }
    for (int t = 0; t < 200 && F.rd != F.wr; t++) {
        xfer(256, false);
        collect(P_CAN, P, ad_link_packets(P, 4096));
    }
    if (mutate == 1) exp[10] ^= 1;
    ADV_CHECK(C.bad == 0, "E1 all packets valid with protocol 03 (%d bad of %d)", C.bad, C.pkts);
    adv_mem_eq("E1 CAN groups through link faults, exactly once, in order", C.tlv, C.n, exp, ne);
    ADV_CHECK(C.fpga_or & 0x01, "E1 bad frames reported as FPGA-errors 01 (or %02X)", C.fpga_or);
    ADV_CHECK(C.fpga_or & 0x08, "E1 corrupted control blocks reported as 08 (or %02X)", C.fpga_or);
    ADV_CHECK(!(C.fpga_or & 0x06), "E1 no RATE_ERR/BUS_STUCK (or %02X)", C.fpga_or);
}

/* E2: FPGA drops records (ring full) -> Overflow TLV totals = FPGA drop count, bit 10 */
static void e2_overflow(void) {
    setup_stream(P_UART);
    memset(&C, 0, sizeof C);
    uint8_t r[8];
    int pushed = 0, dropped = 0;
    for (int k = 0; k < 20000; k++) { /* 80000 samples > 65536 ring */
        adv_uart_t u = {.data = (uint8_t)k, .ts = (uint32_t)k * 100};
        adv_uart_rec(r, &u);
        if (adv_fpga_push_record(&F, r, 8)) pushed++; else dropped++;
    }
    for (int t = 0; t < 400 && F.rd != F.wr; t++) {
        xfer(2048, false);
        collect(P_UART, P, ad_link_packets(P, 4096));
    }
    xfer(2048, false);
    collect(P_UART, P, ad_link_packets(P, 4096));
    size_t nd = 0;
    adv_tlv_t t[1];
    (void)t;
    for (size_t i = 0; i < C.n;) {
        if (C.tlv[i] == 0x51) nd += C.tlv[i + 1];
        i += 2 + C.tlv[i + 1];
    }
    ADV_CHECK(dropped > 0, "E2 model dropped records (%d)", dropped);
    ADV_CHECK(nd == (size_t)pushed, "E2 every stored UART byte delivered (%zu of %d)", nd, pushed);
    ADV_CHECK(C.fpga_or & 0x10, "E2 FPGA-errors bit 10 set after drops (or %02X)", C.fpga_or);
    uint32_t want = mutate == 2 ? (uint32_t)dropped + 1 : (uint32_t)dropped;
    ADV_CHECK(C.overflow_sum == want || C.overflow_sum == 0xFFFF,
              "E2 Overflow TLVs (03) add up to the FPGA's dropped count %d (got %u)", dropped, C.overflow_sum);
}

/* E3: errors byte 80 = no good frame yet / 8 bad frames in a row; 01 cumulative */
static void e3_unavailable(void) {
    adv_fpga_init(&F);
    ad_link_init();
    uint8_t f, m;
    ad_status(&f, &m);
    ADV_CHECK(f & 0x80, "E3 80 before any good frame (got %02X)", f);
    xfer(256, false);
    ad_status(&f, &m);
    ADV_CHECK(!(f & 0x80), "E3 80 cleared after a good frame (got %02X)", f);
    F.dead = true;
    for (int i = 0; i < 7; i++) xfer(256, false);
    ad_status(&f, &m);
    ADV_CHECK(!(f & 0x80) && (f & 0x01), "E3 7 bad frames: 01 set, 80 not yet (got %02X)", f);
    xfer(256, false);
    ad_status(&f, &m);
    ADV_CHECK((f & 0x80) || mutate == 3 ? (mutate == 3 ? !(f & 0x80) : 1) : 0,
              "E3 8 bad frames in a row: 80 (got %02X)", f);
    F.dead = false;
    xfer(256, false);
    ad_status(&f, &m);
    ADV_CHECK(!(f & 0x80) && (f & 0x01), "E3 good frame again: 80 clear, 01 stays (cumulative) (got %02X)", f);
}

/* E4: FPGA's protocol changed behind the MCU's back (STATUS bits 15:8) -> rewritten */
static void e4_wrong_proto(void) {
    setup_stream(P_CAN);
    F.regs[R_PROTO_SEL] = P_SPI; /* glitch: FPGA streams the wrong protocol, state still STREAMING */
    for (int i = 0; i < 300 && F.regs[R_PROTO_SEL] != P_CAN; i++) xfer(512, false);
    ADV_CHECK(F.regs[R_PROTO_SEL] == P_CAN, "E4 wrong active protocol detected and PROTO_SEL rewritten (reg %X)",
              F.regs[R_PROTO_SEL]);
    ADV_CHECK(F.state == ST_STREAMING, "E4 still streaming (st %d)", F.state);
}

/* --- command-level e2e --- */
static uint8_t req = 1, rep[64];
static size_t nrep;
static int cmd(uint8_t op, int nargs, ...) {
    uint8_t b[32];
    b[0] = op;
    b[1] = req++;
    if (!req) req = 1;
    va_list ap;
    va_start(ap, nargs);
    for (int i = 0; i < nargs; i++) b[2 + i] = (uint8_t)va_arg(ap, int);
    va_end(ap);
    nrep = ad_cmd(b, 2 + (size_t)nargs, rep, sizeof rep);
    return nrep >= 3 ? rep[2] : -1;
}

/* E5: record mode: ARM, trigger, DONE, download through faults -> recording exactly once */
static void e5_download(void) {
    adv_fpga_init(&F);
    ad_cmd_init(&F);
    cmd(0x02, 1, P_CAN);
    cmd(0x08, 5, R_CAN_BRP, 1, 0, 0, 0); /* 1 Mbit: record-only */
    ADV_CHECK(cmd(0x0A, 5, 0x01, 0x23, 0x01, 0x00, 0x00) == 0, "E5 SET_TRIGGER CAN 123");
    ADV_CHECK(cmd(0x0B, 0) == 0 && F.state == ST_ARMED, "E5 ARM_RECORD -> ARMED");
    ad_cmd_run_link(10);
    ADV_CHECK(F.state == ST_ARMED, "E5 MCU keeps the FPGA armed (st %d)", F.state);
    int np = ad_cmd_packets(P, 4096);
    ADV_CHECK(np == 0, "E5 no data packets while armed (%d)", np);
    F.state = ST_RECORDING;
    static uint8_t exp[1 << 17];
    size_t ne = 0;
    for (int k = 0; k < 500; k++) {
        adv_can_t c = {.id = 0x123u + (uint32_t)(k % 5), .dlc = 8, .ack_ok = 1, .crc_ok = 1, .ts = (uint32_t)k * 130};
        for (int i = 0; i < 8; i++) c.data[i] = (uint8_t)(k + i);
        uint8_t r[20];
        adv_can_rec(r, &c);
        adv_fpga_record(&F, r, 20);
        ne += adv_tlv_can(exp + ne, &c, false);
    }
    F.state = ST_DONE;
    ad_cmd_run_link(10);
    ADV_CHECK(F.state == ST_DONE, "E5 MCU leaves DONE alone until DOWNLOAD (st %d)", F.state);
    int s = cmd(0x0D, 0);
    ADV_CHECK(s == 0 && (rep[3] & 7) == ST_DONE, "E5 0D shows DONE (s=%d st=%02X)", s, nrep > 3 ? rep[3] : 0xEE);
    memset(&C, 0, sizeof C);
    collect(P_CAN, P, ad_cmd_packets(P, 4096));
    ADV_CHECK(cmd(0x0E, 0) == 0, "E5 DOWNLOAD accepted");
    for (int t = 0; t < 600 && F.state != ST_IDLE; t++) {
        if (t % 9 == 4) F.corrupt_next_frames = 1;
        if (t % 23 == 7) F.corrupt_next_payload = 1;
        ad_cmd_run_link(1);
        collect(P_CAN, P, ad_cmd_packets(P, 4096));
    }
    ad_cmd_run_link(20);
    collect(P_CAN, P, ad_cmd_packets(P, 4096));
    if (mutate == 4) exp[3] ^= 1;
    adv_mem_eq("E5 downloaded recording: every record once, in order, through frame faults", C.tlv, C.n, exp, ne);
    ADV_CHECK(F.state == ST_IDLE, "E5 FPGA IDLE after download (st %d)", F.state);
    ad_cmd_run_link(30);
    ADV_CHECK(F.state == ST_IDLE, "E5 MCU does not re-arm after the download (st %d)", F.state);
}

/* E6: changed setting while a recording waits -> discarded, IDLE, no re-arm (M6, round 12) */
static void e6_setting_in_done(void) {
    adv_fpga_init(&F);
    ad_cmd_init(&F);
    cmd(0x02, 1, P_UART);
    cmd(0x0B, 0);
    F.state = ST_DONE;
    uint8_t r[8];
    adv_uart_t u = {.data = 1};
    adv_uart_rec(r, &u);
    adv_fpga_record(&F, r, 8);
    int s = cmd(0x08, 5, R_UART_FORMAT, 0x17, 0, 0, 0);
    ADV_CHECK(s == 0 && F.regs[R_UART_FORMAT] == 0x17, "E6 setting written while DONE (s=%d)", s);
    ADV_CHECK(F.state == ST_IDLE, "E6 FPGA dropped the recording -> IDLE (st %d)", F.state);
    ad_cmd_run_link(30);
    ADV_CHECK(F.state == ST_IDLE, "E6 MCU does not re-arm or stream after the discard (st %d)", F.state);
    s = cmd(0x0E, 0);
    ADV_CHECK(s != 0 || F.state == ST_IDLE, "E6 DOWNLOAD with nothing waiting does not start a download (s=%d st=%d)",
              s, F.state);
}

/* E7: STOP during DOWNLOADING drops the rest (FPGA §6 step 5) */
static void e7_stop_download(void) {
    adv_fpga_init(&F);
    ad_cmd_init(&F);
    cmd(0x02, 1, P_CAN);
    cmd(0x0B, 0);
    F.state = ST_DONE;
    for (int k = 0; k < 3000; k++) {
        adv_can_t c = {.id = 1, .dlc = 8, .ts = (uint32_t)k};
        uint8_t r[20];
        adv_can_rec(r, &c);
        adv_fpga_record(&F, r, 20);
    }
    int sd = cmd(0x0D, 0); /* the app reads capture status (and REC_BYTES) first, M6.5 */
    ADV_CHECK(sd == 0 && (rep[3] & 7) == ST_DONE, "E7 0D shows DONE (s=%d)", sd);
    int s0 = cmd(0x0E, 0);
    int w0 = F.writes_applied;
    ad_cmd_run_link(3);
    ADV_CHECK(F.state == ST_DOWNLOADING, "E7 DOWNLOAD right after the FPGA reached DONE: downloading (0E status %d, CTRL reg %u, st %d)",
              s0, F.regs[R_CTRL], F.state);
    (void)w0;
    int s = cmd(0x0C, 0);
    ADV_CHECK(s == 0 && F.state == ST_IDLE, "E7 STOP during download -> IDLE (s=%d st=%d)", s, F.state);
    ad_cmd_run_link(20);
    ADV_CHECK(F.state == ST_IDLE, "E7 stays IDLE");
}

/* E8: restart while streaming: no old-protocol data labelled as new after the switch */
static void e8_switch_protocol(void) {
    adv_fpga_init(&F);
    ad_cmd_init(&F);
    cmd(0x02, 1, P_UART);
    cmd(0x03, 1, 1);
    uint8_t r[20];
    for (int k = 0; k < 50; k++) {
        adv_uart_t u = {.data = (uint8_t)k, .ts = (uint32_t)k * 100};
        adv_uart_rec(r, &u);
        adv_fpga_push_record(&F, r, 8);
    }
    ad_cmd_run_link(1); /* part of the UART data read */
    cmd(0x02, 1, P_CAN); /* restart: ring flushed, offset 0 */
    for (int k = 0; k < 20; k++) {
        adv_can_t c = {.id = (uint32_t)k, .dlc = 1, .ts = (uint32_t)k};
        adv_can_rec(r, &c);
        adv_fpga_push_record(&F, r, 20);
    }
    ad_cmd_run_link(20);
    int np = ad_cmd_packets(P, 4096);
    int can_groups = 0, mixed = 0;
    bool seen_can = false;
    for (int i = 0; i < np; i++) {
        adv_ble_t h;
        if (!adv_ble_parse(P[i].b, P[i].n, &h, NULL)) { mixed++; continue; }
        if (h.proto == P_CAN) {
            seen_can = true;
            adv_tlv_t t[64];
            int k = adv_tlv_split(h.payload, h.len, t, 64);
            for (int j = 0; j < k; j++) can_groups += t[j].tag == 0x40;
        } else if (h.proto == P_UART && seen_can) {
            mixed++; /* UART data after CAN started */
        }
    }
    ADV_CHECK(can_groups == 20, "E8 all 20 CAN records after the switch delivered (%d)", can_groups);
    ADV_CHECK(mixed == 0, "E8 no UART packet after the CAN stream began (%d)", mixed);
}

int main(int argc, char **argv) {
    if (argc > 2 && !strcmp(argv[1], "-m")) mutate = atoi(argv[2]);
    e1_can_stream();
    e2_overflow();
    e3_unavailable();
    e4_wrong_proto();
    e5_download();
    e6_setting_in_done();
    e7_stop_download();
    e8_switch_protocol();
    return adv_summary("test_adv_e2e");
}
