/*
 * mcu-adversary: BLE command channel black-box tests (MCU M2-M6, A3 baud limits,
 * BLE_CONTROL_PROTOCOL.md reply format) with the adversary's FPGA model behind
 * the MCU's link. Register effects are checked in the FPGA model, not via the
 * MCU's own view.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adv_mcu.h"

static adv_fpga_t F;
static int mutate;
static uint8_t req = 1;
static uint8_t rep[64];
static size_t nrep;

enum { S_OK = 0, S_UNKNOWN = 1, S_BAD_LEN = 2, S_BAD_ARG = 3, S_NOT_SUP = 4, S_BUSY = 5, S_FAILED = 6 };

/* send op + args; returns status (or -1 if no/invalid reply) */
static int cmd(uint8_t op, int nargs, ...) {
    uint8_t b[32];
    b[0] = op;
    b[1] = req;
    va_list ap;
    va_start(ap, nargs);
    for (int i = 0; i < nargs; i++) b[2 + i] = (uint8_t)va_arg(ap, int);
    va_end(ap);
    nrep = ad_cmd(b, 2 + (size_t)nargs, rep, sizeof rep);
    uint8_t r = req;
    req = req == 255 ? 1 : req + 1;
    if (nrep < 3) return -1;
    ADV_CHECK(rep[0] == (op | 0x80) && rep[1] == r, "reply header %02X %02X, want %02X %02X", rep[0],
              rep[1], op | 0x80, r);
    return rep[2];
}
static int set_baud(uint8_t ch, uint32_t baud) {
    return cmd(0x04, 5, ch, baud & 0xFF, (baud >> 8) & 0xFF, (baud >> 16) & 0xFF, baud >> 24);
}

static int set_reg(uint8_t a, uint32_t v) {
    return cmd(0x08, 5, a, v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, v >> 24);
}

static void fresh(void) {
    adv_fpga_init(&F);
    ad_cmd_init(&F);
}

static void t_basic_ops(void) {
    fresh();
    int s = cmd(0x01, 0);
    ADV_CHECK(s == S_OK && nrep == 3 + 8, "01 GET_INFO -> OK + 8 bytes (s=%d n=%zu)", s, nrep);
    ADV_CHECK(cmd(0x01, 1, 0) == S_BAD_LEN, "01 GET_INFO with an extra byte -> 02 BAD_LENGTH");
    ADV_CHECK(cmd(0x0F, 0) == S_UNKNOWN, "unknown op 0F -> 01");
    ADV_CHECK(cmd(0x7E, 0) == S_UNKNOWN, "unknown op 7E -> 01");
    ADV_CHECK(cmd(0x00, 0) == S_UNKNOWN, "op 00 -> 01");
}

static void t_set_mode(void) {
    for (int p = 0; p <= 4; p++) {
        fresh();
        int s = cmd(0x02, 1, p);
        ADV_CHECK(s == S_OK && F.regs[R_PROTO_SEL] == (uint32_t)p,
                  "02 SET_MODE %d -> OK and PROTO_SEL=%d (s=%d reg=%X)", p, p, s, F.regs[R_PROTO_SEL]);
    }
    fresh();
    ADV_CHECK(cmd(0x02, 1, 5) == S_BAD_ARG && F.regs[R_PROTO_SEL] == 0xFF,
              "02 SET_MODE 5 -> 03, FPGA untouched");
    ADV_CHECK(cmd(0x02, 0) == S_BAD_LEN, "02 SET_MODE no arg -> 02");
    ADV_CHECK(cmd(0x02, 2, 3, 0) == S_BAD_LEN, "02 SET_MODE two args -> 02");
    /* one-byte legacy selector keeps working (BLE_CONTROL_PROTOCOL compatibility) */
    fresh();
    uint8_t one = 0x03;
    nrep = ad_cmd(&one, 1, rep, sizeof rep);
    ADV_CHECK(nrep >= 3 && rep[0] == 0x82 && rep[1] == 0 && rep[2] == S_OK && F.regs[R_PROTO_SEL] == 3,
              "[soft] legacy 1-byte selector 03 -> 82 00 00 and PROTO_SEL=3");
    /* FPGA refuses -> 06 FAILED, not OK */
    fresh();
    F.force_bad_addr = true;
    int s = cmd(0x02, 1, 3);
    ADV_CHECK(s == S_FAILED, "02 SET_MODE with FPGA answering REG_BAD_ADDR -> 06 FAILED (s=%d)", s);
    /* FPGA dead -> 06 FAILED in bounded time */
    fresh();
    F.dead = true;
    s = cmd(0x02, 1, 3);
    ADV_CHECK(s == S_FAILED, "02 SET_MODE with no FPGA (MISO all FF) -> 06 FAILED (s=%d)", s);
    ADV_CHECK(F.transfers < 1000, "dead FPGA: MCU gave up after a bounded number of transfers (%d)", F.transfers);
}

static void t_stream_enable(void) {
    fresh();
    cmd(0x02, 1, P_CAN);
    int s = cmd(0x03, 1, 1);
    ADV_CHECK(s == S_OK && F.state == ST_STREAMING, "03 01 -> CTRL=STREAM, FPGA STREAMING (s=%d st=%d)", s, F.state);
    s = cmd(0x03, 1, 0);
    ADV_CHECK(s == S_OK && F.state == ST_IDLE && F.regs[R_CTRL] == CTRL_STOP,
              "03 00 -> CTRL=STOP, FPGA IDLE (s=%d st=%d)", s, F.state);
    ADV_CHECK(cmd(0x03, 1, 2) == S_BAD_ARG, "03 02 -> 03 BAD_ARGUMENT");
    ADV_CHECK(cmd(0x03, 0) == S_BAD_LEN, "03 no arg -> 02");
    ADV_CHECK(F.state == ST_IDLE, "bad STREAM_ENABLE left FPGA unchanged");
}

/* A3: RS-232 300-250000, RS-485/TTL 300-1500000; else 03 */
static void t_set_baud(void) {
    struct { uint32_t src, baud; int ok; } c[] = {
        {0, 300, 1}, {0, 299, 0}, {0, 250000, 1}, {0, 250001, 0}, {0, 115200, 1}, {0, 1500000, 0},
        {1, 300, 1}, {1, 299, 0}, {1, 1500000, 1}, {1, 1500001, 0}, {1, 250001, 1},
        {2, 300, 1}, {2, 1500000, 1}, {2, 1500001, 0}, {2, 0, 0}, {2, 0xFFFFFFFF, 0},
    };
    for (size_t i = 0; i < sizeof c / sizeof c[0]; i++) {
        fresh();
        cmd(0x02, 1, P_UART);
        /* select the interface first (08 SET_SETTING UART_SRC); its limit then applies */
        ADV_CHECK(set_reg(R_UART_SRC, c[i].src) == S_OK, "08 UART_SRC %u -> OK", c[i].src);
        int s = set_baud(0, c[i].baud);
        int want = c[i].ok ? S_OK : S_BAD_ARG;
        if (mutate == 1 && i == 3) want = S_OK;
        ADV_CHECK(s == want, "04 SET_BAUD if=%u baud=%u -> %02X (got %d)", c[i].src, c[i].baud, want, s);
        if (c[i].ok)
            ADV_CHECK(F.regs[R_UART_BAUD] == c[i].baud, "04 SET_BAUD wrote UART_BAUD=%u (reg %u)", c[i].baud,
                      F.regs[R_UART_BAUD]);
        else
            ADV_CHECK(F.regs[R_UART_BAUD] == 115200, "04 rejected baud left UART_BAUD at 115200 (reg %u)",
                      F.regs[R_UART_BAUD]);
    }
    fresh();
    ADV_CHECK(cmd(0x04, 4, 0, 0, 0xC2, 0x01) == S_BAD_LEN, "04 SET_BAUD 3-byte baud -> 02");
    ADV_CHECK(cmd(0x04, 6, 0, 0, 0xC2, 0x01, 0, 0) == S_BAD_LEN, "04 SET_BAUD extra byte -> 02");
    /* GET_BAUD reads the FPGA register */
    fresh();
    cmd(0x02, 1, P_UART);
    set_baud(0, 57600);
    int s = cmd(0x05, 1, 0);
    ADV_CHECK(s == S_OK && nrep == 7 && adv_le32(rep + 3) == 57600, "05 GET_BAUD -> 57600 LE32 (s=%d n=%zu v=%u)",
              s, nrep, nrep >= 7 ? adv_le32(rep + 3) : 0);
    ADV_CHECK(cmd(0x05, 0) == S_BAD_LEN, "05 GET_BAUD no arg -> 02");
}

/* 08 SET_SETTING / 09 GET_SETTING (FPGA §5 field ranges) */
static void t_settings(void) {
    struct { uint8_t a; uint32_t v; int ok; const char *nm; } c[] = {
        {R_UART_FORMAT, 0x08, 1, "8N1"}, {R_UART_FORMAT, 0x97, 1, "7E2"}, {R_UART_FORMAT, 0x45, 1, "5 space 1"},
        {R_UART_FORMAT, 0x09, 1, "9N1"}, {R_UART_FORMAT, 0x04, 0, "4 data bits"}, {R_UART_FORMAT, 0x0A, 0, "10 data bits"},
        {R_UART_FORMAT, 0x58, 0, "parity 5"}, {R_UART_FORMAT, 0x108, 0, "bit 8 set"},
        {R_UART_SRC, 2, 1, "TTL"}, {R_UART_SRC, 3, 0, "UART_SRC 3"},
        {R_CAN_BRP, 1, 1, "1 Mbit"}, {R_CAN_BRP, 15, 1, "125k"}, {R_CAN_BRP, 0, 0, "BRP 0 (< 1)"},
        {R_SPI_MODE, 0x0F, 1, "mode 3, LSB, CS high"}, {R_SPI_MODE, 0x10, 0, "SPI_MODE bit 4"},
        {R_SPI_RATE, 1000000, 1, "SPI 1 MHz"}, {R_I2C_RATE, 400000, 1, "I2C 400k"},
        {R_UART_BAUD, 250001, 0, "UART_BAUD 250001 on RS-232"}, {R_UART_BAUD, 9600, 1, "UART_BAUD 9600"},
        {0x77, 1, 0, "unknown register"}, {R_ID, 1, 0, "read-only ID"}, {R_STATUS, 0, 0, "read-only STATUS"},
        {R_CTRL, 1, 0, "CTRL via SET_SETTING (commands have their own ops)"},
    };
    for (size_t i = 0; i < sizeof c / sizeof c[0]; i++) {
        fresh();
        uint32_t before = F.regs[c[i].a];
        int s = set_reg(c[i].a, c[i].v);
        int want = c[i].ok ? S_OK : S_BAD_ARG;
        ADV_CHECK(s == want, "08 SET_SETTING %02X=%X (%s) -> %02X (got %d)", c[i].a, c[i].v, c[i].nm, want, s);
        if (c[i].ok) ADV_CHECK(F.regs[c[i].a] == c[i].v, "08 %s written to the FPGA (reg %X)", c[i].nm, F.regs[c[i].a]);
        else ADV_CHECK(F.regs[c[i].a] == before, "08 rejected %s left the FPGA untouched", c[i].nm);
    }
    fresh();
    ADV_CHECK(cmd(0x08, 4, R_CAN_BRP, 1, 0, 0) == S_BAD_LEN, "08 with 3-byte value -> 02");
    ADV_CHECK(cmd(0x08, 6, R_CAN_BRP, 1, 0, 0, 0, 0) == S_BAD_LEN, "08 with 5-byte value -> 02");
    F.regs[R_CAN_BRP] = 7; /* only the FPGA knows */
    int s = cmd(0x09, 1, R_CAN_BRP);
    ADV_CHECK(s == S_OK && nrep == 7 && adv_le32(rep + 3) == 7, "09 GET_SETTING CAN_BRP reads the FPGA (7) (s=%d)", s);
    ADV_CHECK(cmd(0x09, 0) == S_BAD_LEN, "09 no arg -> 02");
    ADV_CHECK(cmd(0x09, 1, 0x77) == S_BAD_ARG, "09 unknown register -> 03");
}

/* 0A SET_TRIGGER: [TRIG_LEN][0-4 TRIG bytes LE] (M5, FPGA §6) */
static void t_trigger(void) {
    struct { uint8_t proto; int n; uint8_t b[6]; int ok; uint32_t trig, tl; const char *nm; } c[] = {
        {P_CAN, 5, {0x01, 0x23, 0x01, 0x00, 0x00}, 1, 0x123, 1, "CAN 11-bit 123"},
        {P_CAN, 5, {0x01, 0x23, 0x01, 0x00, 0x80}, 1, 0x80000123, 1, "CAN 29-bit 123 (IDE bit 31)"},
        {P_CAN, 5, {0x01, 0xFF, 0xFF, 0xFF, 0x9F}, 1, 0x9FFFFFFF, 1, "CAN 29-bit 1FFFFFFF"},
        {P_CAN, 5, {0x01, 0x00, 0x08, 0x00, 0x00}, 0, 0, 0, "CAN 11-bit ID 800 (> 7FF)"},
        {P_CAN, 5, {0x01, 0x00, 0x00, 0x00, 0xA0}, 0, 0, 0, "CAN reserved bit 29 set"},
        {P_CAN, 5, {0x02, 0x23, 0x01, 0x00, 0x00}, 0, 0, 0, "CAN TRIG_LEN 2"},
        {P_I2C, 2, {0x01, 0x50}, 1, 0x50, 1, "I2C addr 50"},
        {P_I2C, 2, {0x01, 0x80}, 0, 0, 0, "I2C addr 80 (> 7 bits)"},
        {P_SPI, 3, {0x12, 0xAA, 0x55}, 1, 0x55AA, 0x12, "SPI 2 bytes on MISO"},
        {P_SPI, 5, {0x04, 1, 2, 3, 4}, 1, 0x04030201, 4, "SPI 4 bytes on MOSI"},
        {P_SPI, 2, {0x05, 1}, 0, 0, 0, "SPI 5-byte length"},
        {P_UART, 2, {0x11, 0x41}, 1, 0x41, 0x11, "UART 1 byte on TX"},
        {P_UART, 1, {0x00}, 1, 0, 0, "record now (length 0)"},
        {P_DIO, 2, {0x01, 0x01}, 0, 0, 0, "DIO has no FPGA trigger"},
    };
    for (size_t i = 0; i < sizeof c / sizeof c[0]; i++) {
        fresh();
        cmd(0x02, 1, c[i].proto);
        int s;
        uint8_t *b = c[i].b;
        switch (c[i].n) {
        case 1: s = cmd(0x0A, 1, b[0]); break;
        case 2: s = cmd(0x0A, 2, b[0], b[1]); break;
        case 3: s = cmd(0x0A, 3, b[0], b[1], b[2]); break;
        default: s = cmd(0x0A, 5, b[0], b[1], b[2], b[3], b[4]); break;
        }
        int want = c[i].ok ? S_OK : S_BAD_ARG;
        if (c[i].proto == P_DIO && s == S_NOT_SUP) want = S_NOT_SUP; /* 03 or 04 both fine */
        ADV_CHECK(s == want, "0A %s -> %02X (got %d)", c[i].nm, want, s);
        if (c[i].ok)
            ADV_CHECK(F.regs[R_TRIG] == c[i].trig && F.regs[R_TRIG_LEN] == c[i].tl,
                      "0A %s: TRIG=%08X TRIG_LEN=%02X (FPGA has %08X %02X)", c[i].nm, c[i].trig, c[i].tl,
                      F.regs[R_TRIG], F.regs[R_TRIG_LEN]);
    }
    fresh();
    cmd(0x02, 1, P_SPI);
    ADV_CHECK(cmd(0x0A, 0) == S_BAD_LEN, "0A no args -> 02");
    ADV_CHECK(cmd(0x0A, 6, 4, 1, 2, 3, 4, 5) == S_BAD_LEN, "0A 5 TRIG bytes -> 02");
}

/* streaming cutoff guard (M4, proposed; A3 table) */
static void t_cutoff(void) {
    struct { uint8_t proto; uint8_t a; uint32_t v; uint8_t a2; uint32_t v2; int ok; const char *nm; } c[] = {
        {P_CAN, R_CAN_BRP, 3, 0, 0, 1, "CAN 500k streams"},
        {P_CAN, R_CAN_BRP, 1, 0, 0, 0, "CAN 1M record-only"},
        {P_UART, R_UART_BAUD, 115200, 0, 0, 1, "UART 115200 RS-232 streams"},
        {P_UART, R_UART_BAUD, 230400, 0, 0, 0, "UART 230400 RS-232 record-only"},
        {P_UART, R_UART_SRC, 1, R_UART_BAUD, 400000, 1, "UART 400k RS-485 streams"},
        {P_UART, R_UART_SRC, 1, R_UART_BAUD, 460800, 0, "UART 460800 RS-485 record-only"},
        {P_I2C, R_I2C_RATE, 400000, 0, 0, 1, "I2C 400k streams"},
        {P_I2C, R_I2C_RATE, 1000000, 0, 0, 0, "I2C 1M record-only"},
        {P_SPI, R_SPI_RATE, 500000, 0, 0, 1, "SPI 500k streams"},
        {P_SPI, R_SPI_RATE, 1000000, 0, 0, 0, "SPI 1M record-only"},
        {P_DIO, 0, 0, 0, 0, 1, "DIO always streams"},
    };
    for (size_t i = 0; i < sizeof c / sizeof c[0]; i++) {
        fresh();
        cmd(0x02, 1, c[i].proto);
        if (c[i].a) set_reg(c[i].a, c[i].v);
        if (c[i].a2) set_reg(c[i].a2, c[i].v2);
        int s = cmd(0x03, 1, 1);
        ADV_CHECK(s == (c[i].ok ? S_OK : S_BAD_ARG), "[proposed guard] 03 01 for %s -> %s (got %d)", c[i].nm,
                  c[i].ok ? "00" : "03", s);
        if (!c[i].ok) ADV_CHECK(F.state != ST_STREAMING, "%s: FPGA not streaming", c[i].nm);
    }
}

static void t_record_flow(void) {
    fresh();
    cmd(0x02, 1, P_CAN);
    int s = cmd(0x0B, 0);
    ADV_CHECK(s == S_OK && F.state == ST_ARMED, "0B ARM_RECORD -> FPGA ARMED (s=%d st=%d)", s, F.state);
    ADV_CHECK(cmd(0x0B, 1, 0) == S_BAD_LEN, "0B with an arg -> 02");
    /* FPGA triggers and records 30 CAN records, then DONE */
    F.state = ST_RECORDING;
    uint8_t r[20];
    for (int k = 0; k < 30; k++) {
        adv_can_t c = {.id = (uint32_t)k, .dlc = 1, .data = {(uint8_t)k}, .ts = (uint32_t)k};
        adv_can_rec(r, &c);
        adv_fpga_record(&F, r, 20);
    }
    F.state = ST_DONE;
    ad_cmd_run_link(5);
    ADV_CHECK(F.state == ST_DONE, "MCU leaves a DONE recording alone while it waits (st=%d)", F.state);
    s = cmd(0x0D, 0);
    ADV_CHECK(s == S_OK && nrep >= 3 + 4, "0D GET_CAPTURE_STATUS -> OK with data (s=%d n=%zu)", s, nrep);
    if (s == S_OK && nrep >= 7) {
        /* expected payload [assumption]: STATUS LE32/LE16 then REC_BYTES LE32 */
        bool found_state = (rep[3] & 7) == ST_DONE;
        bool found_bytes = false;
        for (size_t i = 3; i + 4 <= nrep; i++) found_bytes |= adv_le32(rep + i) == 600;
        ADV_CHECK(found_state, "0D: first data byte is STATUS low byte with state DONE (got %02X)", rep[3]);
        ADV_CHECK(found_bytes, "0D: REC_BYTES = 600 present LE32");
    }
    s = cmd(0x0E, 0);
    ADV_CHECK(s == S_OK && (F.state == ST_DOWNLOADING || F.state == ST_IDLE), "0E DOWNLOAD -> CTRL=4 (s=%d st=%d)", s,
              F.state);
    ad_cmd_run_link(20);
    ADV_CHECK(F.state == ST_IDLE && F.rd == F.wr, "download fully acked, FPGA IDLE (st=%d)", F.state);
    ad_cmd_run_link(20);
    ADV_CHECK(F.state == ST_IDLE, "after download the MCU does not re-arm or re-stream on its own (st=%d)", F.state);

    /* STOP discards a waiting recording */
    fresh();
    cmd(0x02, 1, P_UART);
    cmd(0x0B, 0);
    F.state = ST_DONE;
    s = cmd(0x0C, 0);
    ADV_CHECK(s == S_OK && F.state == ST_IDLE && F.regs[R_CTRL] == CTRL_STOP, "0C STOP in DONE -> IDLE (st=%d)", F.state);
    ADV_CHECK(cmd(0x0C, 1, 0) == S_BAD_LEN, "0C with an arg -> 02");
    ADV_CHECK(cmd(0x0E, 1, 0) == S_BAD_LEN, "0E with an arg -> 02");
    ADV_CHECK(cmd(0x0D, 1, 0) == S_BAD_LEN, "0D with an arg -> 02");
}

/* M2 reconciliation: FPGA state differs from what the app wants -> rewrite */
static void t_reconcile(void) {
    fresh();
    cmd(0x02, 1, P_UART);
    set_baud(0, 57600);
    cmd(0x03, 1, 1);
    ADV_CHECK(F.state == ST_STREAMING && F.regs[R_UART_BAUD] == 57600, "setup: UART 57600 streaming");
    adv_fpga_init(&F); /* glitch: FPGA back to power-up defaults, IDLE */
    ad_cmd_run_link(30);
    ADV_CHECK(F.regs[R_PROTO_SEL] == P_UART, "reconcile: PROTO_SEL rewritten (reg %X)", F.regs[R_PROTO_SEL]);
    ADV_CHECK(F.regs[R_UART_BAUD] == 57600, "reconcile: UART_BAUD rewritten (reg %u)", F.regs[R_UART_BAUD]);
    ADV_CHECK(F.state == ST_STREAMING, "reconcile: STREAM re-issued (st=%d)", F.state);
    int w = F.writes_applied;
    ad_cmd_run_link(50);
    ADV_CHECK(F.writes_applied == w, "in sync: no further writes over 50 transfers (%d)", F.writes_applied - w);

    /* app wants stopped: FPGA streaming on its own gets stopped, idle stays quiet */
    fresh();
    cmd(0x02, 1, P_CAN);
    cmd(0x03, 1, 0);
    w = F.writes_applied;
    ad_cmd_run_link(50);
    ADV_CHECK(F.writes_applied == w, "wanted IDLE and FPGA IDLE: no writes (%d)", F.writes_applied - w);
    F.state = ST_STREAMING;
    ad_cmd_run_link(20);
    ADV_CHECK(F.state == ST_IDLE, "wanted IDLE but FPGA STREAMING -> MCU writes STOP (st=%d)", F.state);
}

/* mid-capture setting change restarts; MCU keeps streaming new data */
static void t_restart_via_cmd(void) {
    fresh();
    cmd(0x02, 1, P_UART);
    cmd(0x03, 1, 1);
    int rc = F.restart_count;
    set_baud(0, 9600);
    ADV_CHECK(F.restart_count == rc + 1, "SET_BAUD while streaming restarts once (%d)", F.restart_count - rc);
    set_baud(0, 9600);
    ADV_CHECK(F.restart_count == rc + 1, "same baud again: no restart");
    cmd(0x02, 1, P_UART);
    ADV_CHECK(F.restart_count == rc + 1, "SET_MODE same protocol: no restart");
    ADV_CHECK(F.state == ST_STREAMING, "still streaming after restart");
}

/* commands with the reply frame(s) lost or the control block corrupted
   (M2 read-back; builder A5: a lost CTRL reply is judged by the next state) */
static void t_cmd_faults(void) {
    for (int mode = 0; mode < 3; mode++) {
        const char *fm = mode == 0 ? "reply lost" : mode == 1 ? "2 replies lost" : "ctrl block corrupt";
#define FAULT() do { if (mode == 0) F.corrupt_next_frames = 1; else if (mode == 1) F.corrupt_next_frames = 2; else F.ctrl_bad_next = 1; } while (0)
        fresh();
        FAULT();
        int s = cmd(0x02, 1, P_CAN);
        ADV_CHECK(s == S_OK && F.regs[R_PROTO_SEL] == P_CAN, "fault %s: 02 SET_MODE OK and applied (s=%d)", fm, s);
        FAULT();
        int rc = F.restart_count;
        s = cmd(0x03, 1, 1);
        ADV_CHECK(s == S_OK && F.state == ST_STREAMING, "fault %s: 03 01 -> STREAMING (s=%d st=%d)", fm, s, F.state);
        FAULT();
        s = cmd(0x08, 5, R_CAN_BRP, 7, 0, 0, 0);
        ADV_CHECK(s == S_OK && F.regs[R_CAN_BRP] == 7 && F.restart_count == rc + 1,
                  "fault %s: 08 CAN_BRP while streaming: OK, one restart (s=%d restarts %d)", fm, s, F.restart_count - rc);
        ad_cmd_run_link(10);
        ADV_CHECK(F.state == ST_STREAMING, "fault %s: still streaming after the restart (st %d)", fm, F.state);

        /* STOP while RECORDING -> DONE keeps the recording; a resent STOP would discard it */
        fresh();
        cmd(0x02, 1, P_CAN);
        cmd(0x0B, 0);
        F.state = ST_RECORDING;
        uint8_t r[20];
        adv_can_t cr = {.id = 1, .dlc = 1};
        adv_can_rec(r, &cr);
        for (int k = 0; k < 10; k++) adv_fpga_record(&F, r, 20);
        ad_cmd_run_link(3);
        FAULT();
        s = cmd(0x0C, 0);
        ad_cmd_run_link(10);
        ADV_CHECK(F.state == ST_DONE && F.regs[R_REC_BYTES] == 200,
                  "fault %s: 0C while RECORDING -> DONE with the recording kept (s=%d st=%d rec %u)", fm, s, F.state,
                  F.regs[R_REC_BYTES]);
        /* DOWNLOAD with its reply lost: download still completes once */
        cmd(0x0D, 0);
        FAULT();
        s = cmd(0x0E, 0);
        ad_cmd_run_link(30);
        ADV_CHECK(s == S_OK && F.state == ST_IDLE, "fault %s: 0E -> download completes, IDLE (s=%d st=%d)", fm, s, F.state);
#undef FAULT
    }
}

int main(int argc, char **argv) {
    if (argc > 2 && !strcmp(argv[1], "-m")) mutate = atoi(argv[2]);
    t_basic_ops();
    t_set_mode();
    t_stream_enable();
    t_set_baud();
    t_settings();
    t_trigger();
    t_cutoff();
    t_record_flow();
    t_reconcile();
    t_restart_via_cmd();
    t_cmd_faults();
    return adv_summary("test_adv_cmd");
}
