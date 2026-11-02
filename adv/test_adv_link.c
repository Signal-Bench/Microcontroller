/*
 * mcu-adversary: link v2 black-box tests (FPGA §4, §5 restart rule,
 * LINK_FRAMING MCU rules 1-5, MCU M2/M3/M9).
 * The MCU link engine is driven in a closed loop against the adversary's own
 * FPGA model (adv_model.c); delivered record bytes must equal pushed bytes,
 * exactly once, in order.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adv_mcu.h"

static adv_fpga_t F;
static uint8_t pushed[1 << 20], got[1 << 20];
static size_t npushed, ngot;
static uint8_t mosi[4096], miso[4096];
static int mutate; /* set by -m N: deliberately break check N to prove it can fail */

static void push_uart(int k) {
    uint8_t r[8];
    adv_uart_t u = {.data = (uint8_t)(k * 7 + 3), .tx = (k & 1), .ts = (uint32_t)(k * 87)};
    adv_uart_rec(r, &u);
    if (adv_fpga_push_record(&F, r, 8)) {
        memcpy(pushed + npushed, r, 8);
        npushed += 8;
    }
}
static void push_can(int k) {
    uint8_t r[20];
    adv_can_t c = {.id = 0x100u + (uint32_t)k, .dlc = (uint8_t)(k % 9), .ts = (uint32_t)k * 130u};
    for (int i = 0; i < 8; i++) c.data[i] = (uint8_t)(k + i);
    adv_can_rec(r, &c);
    if (adv_fpga_push_record(&F, r, 20)) {
        memcpy(pushed + npushed, r, 20);
        npushed += 20;
    }
}

typedef struct {
    int corrupt_mosi_at; /* transfer index whose control block is corrupted */
} hooks_t;

/* one transfer; returns whether the MCU accepted the frame */
static bool xfer(size_t read_len, bool corrupt_mosi) {
    memset(mosi, 0, read_len);
    ad_link_ctrl(mosi, read_len);
    if (corrupt_mosi) mosi[3] ^= 0x40;
    adv_fpga_transfer(&F, mosi, miso, read_len);
    /* hand the MCU an exact-size heap copy so ASan catches reads past read_len */
    uint8_t *rx = malloc(read_len);
    memcpy(rx, miso, read_len);
    bool acc = ad_link_rx(rx, read_len, got, &ngot);
    free(rx);
    return acc;
}
static void pump(size_t read_len, int n) {
    for (int i = 0; i < n; i++) xfer(read_len, false);
}

static int reg_op_run(size_t read_len, int n, uint32_t *val);
/* fresh FPGA model + MCU; the MCU is told (as the app would) to stream UART,
   so its reconciliation keeps the FPGA streaming */
static void fresh_rl(size_t rl) {
    adv_fpga_init(&F);
    npushed = ngot = 0;
    ad_link_init();
    uint32_t v;
    ad_link_reg_write(R_PROTO_SEL, P_UART);
    int r1 = reg_op_run(rl, 50, &v);
    ad_link_stream(true);
    int r2 = reg_op_run(rl, 50, &v);
    ADV_CHECK(r1 == 1 && r2 == 1 && F.state == ST_STREAMING && F.regs[R_PROTO_SEL] == P_UART,
              "setup: MCU put the FPGA in UART streaming (r=%d,%d st=%d)", r1, r2, F.state);
    for (int i = 0; i < 5; i++) xfer(rl, false); /* let any status polls settle */
    F.restart_count = F.writes_applied = F.ack_rejected = F.ctrl_bad = 0;
    ngot = 0;
}
static void fresh(void) { fresh_rl(512); }

static void check_exact(const char *what) {
    bool ok = ngot == npushed && memcmp(got, pushed, ngot) == 0;
    if (mutate == 1 && ngot > 0) ok = ngot == npushed + 1; /* mutation: wrong length expected */
    ADV_CHECK(ok, "%s: delivered %zu bytes, pushed %zu (must be identical, exactly once)",
              what, ngot, npushed);
    if (!ok && ngot && npushed) {
        size_t i = 0;
        while (i < ngot && i < npushed && got[i] == pushed[i]) i++;
        printf("  first difference at byte %zu\n", i);
    }
}

/* L1 */
static void t_basic(void) {
    fresh();
    for (int k = 0; k < 200; k++) push_uart(k);
    for (int k = 0; k < 50; k++) push_can(k);
    pump(512, 40);
    check_exact("L1 basic stream, 512 B reads");
    ADV_CHECK(F.rd == F.wr, "L1 FPGA ring fully acked (rd=%u wr=%u)", F.rd, F.wr);
    uint8_t e = ad_link_ble_fpga_err();
    ADV_CHECK((e & 0x0F) == 0, "L1 no link error bits on a clean link (got %02X)", e);
}

/* L2-L4 bad sync / CRC / length */
static void t_bad_frames(void) {
    const char *names[3] = {"L2 bad sync", "L3 bad frame CRC", "L4 count does not fit read_len"};
    for (int m = 0; m < 3; m++) {
        fresh();
        for (int k = 0; k < 60; k++) push_uart(k);
        if (m == 0) F.corrupt_next_sync = 1;
        if (m == 1) F.corrupt_next_frames = 1;
        if (m == 2) F.truncate_next_frames = 1;
        size_t before = ngot;
        bool acc = xfer(256, false);
        ADV_CHECK(!acc && ngot == before, "%s: frame must be rejected, nothing delivered", names[m]);
        pump(256, 20);
        check_exact(names[m]);
        uint8_t e = ad_link_ble_fpga_err();
        ADV_CHECK(e & 0x01, "%s: FPGA-errors bit 01 (bad link frame) must be set, got %02X",
                  names[m], e);
        ADV_CHECK(!(e & 0x06), "%s: bits 02/04 are RATE_ERR/BUS_STUCK now, must stay 0 (got %02X)",
                  names[m], e);
    }
}

/* L5 count formula with 35 B overhead */
static void t_count_formula(void) {
    size_t lens[] = {35, 36, 37, 41, 42, 99, 2048};
    for (size_t i = 0; i < sizeof lens / sizeof lens[0]; i++) {
        fresh_rl(lens[i]);
        for (int k = 0; k < 600; k++) push_uart(k);
        bool acc = xfer(lens[i], false);
        uint16_t cnt = adv_le16(miso + 20);
        uint16_t want = (uint16_t)((lens[i] - 35) / 2);
        if (want > 2036) want = 2036;
        ADV_CHECK(cnt == want, "L5 model count %u want %u", cnt, want);
        ADV_CHECK(acc, "L5 read_len %zu: frame with count=(read_len-35)/2=%u must be accepted",
                  lens[i], want);
        /* the MCU's control block must state the read_len it actually clocks */
        adv_ctrl_t c;
        adv_ctrl_decode(mosi, lens[i], &c);
        ADV_CHECK(c.crc_ok && c.magic == 0x5D && c.read_len == lens[i],
                  "L5 ctrl block: magic %02X crc_ok %d read_len %u (want 5D,1,%zu)", c.magic,
                  c.crc_ok, c.read_len, lens[i]);
        if (lens[i] >= 35 + 2) {
            pump(lens[i], 3000);
            check_exact("L5 drain at small read_len");
        }
    }
}

/* L6 FPGA reboot -> ACK_REJECTED -> resync at start */
static void t_ack_rejected(void) {
    fresh();
    for (int k = 0; k < 100; k++) push_uart(k);
    pump(512, 10);
    check_exact("L6 before reboot");
    adv_fpga_init(&F); /* unexpected FPGA reboot: offsets back to 0 */
    F.state = ST_STREAMING;
    size_t mark = npushed;
    for (int k = 0; k < 30; k++) push_uart(1000 + k);
    pump(512, 10);
    ADV_CHECK(F.ack_rejected >= 1, "L6 model saw the stale ack rejected");
    check_exact("L6 data after FPGA reboot delivered (ACK_REJECTED -> expected=start)");
    (void)mark;
    uint8_t e = ad_link_ble_fpga_err();
    ADV_CHECK(e & 0x08, "L6 FPGA-errors bit 08 (rejected ack) set, got %02X", e);
}

/* L7 the FPGA missed our ack (CTRL_BAD) -> resend -> start < expected skip */
static void t_skip(void) {
    fresh();
    for (int k = 0; k < 120; k++) push_uart(k);
    xfer(256, false);
    xfer(256, true); /* ack lost: frame is empty (CTRL_BAD) */
    xfer(256, false);
    /* make the ack get lost while a data frame is still delivered: corrupt only ACK
       field is impossible without CTRL_BAD, so emulate "ack applied late": */
    pump(256, 40);
    check_exact("L7 after a CTRL_BAD transfer");
    uint8_t e = ad_link_ble_fpga_err();
    ADV_CHECK(e & 0x08, "L7 FPGA-errors bit 08 (bad control block) set, got %02X", e);

    /* Real skip case: the frame was accepted by the MCU but the FPGA never got the ack
       because the NEXT control block was corrupted. The frame after that resends from
       the old rd, overlapping what the MCU has. Deliver once. */
    fresh();
    for (int k = 0; k < 120; k++) push_uart(k);
    xfer(256, false); /* MCU now has samples [0,n) */
    /* next transfer: corrupt ack -> FPGA keeps rd=0, sends empty frame (CTRL_BAD) */
    xfer(256, true);
    /* hand-craft an FPGA frame that resends from 0 with more data (as after a
       missed ack where the FPGA does send data) */
    uint16_t smp[152];
    for (int i = 0; i < 152; i++) smp[i] = (uint16_t)(pushed[2 * i] | (pushed[2 * i + 1] << 8));
    memset(mosi, 0, 512);
    ad_link_ctrl(mosi, 512);
    adv_frame_build(miso, 512, 0, smp, 152, 0, 0, ST_STREAMING, 0, 0);
    size_t before = ngot;
    bool acc = ad_link_rx(miso, 512, got, &ngot);
    ADV_CHECK(acc, "L7 overlapping resend frame accepted");
    ADV_CHECK(ngot == 304 && memcmp(got, pushed, 304) == 0,
              "L7 start<expected: only the new samples appended (had %zu, now %zu, want 304)",
              before, ngot);
}

/* L8 offsets wrap mod 2^32 */
static void t_wrap(void) {
    fresh();
    F.rd = F.wr = F.sent_hi = 0xFFFFFF00u;
    for (int k = 0; k < 200; k++) push_uart(k); /* 800 samples, crosses 2^32 */
    for (int i = 0; i < 60; i++) xfer(128, i == 7 || i == 20 || i == 33);
    check_exact("L8 stream across 2^32 offset wrap with lost acks");
    /* explicit skip across the wrap with a hand-made frame */
    fresh();
    F.rd = F.wr = F.sent_hi = 0xFFFFFFFCu;
    for (int k = 0; k < 4; k++) push_uart(k); /* 16 samples at FFFFFFFC..0000000B */
    xfer(512, false);
    check_exact("L8 first frame at FFFFFFFC");
    uint16_t smp[24];
    for (int i = 0; i < 16; i++) smp[i] = (uint16_t)(pushed[2 * i] | (pushed[2 * i + 1] << 8));
    uint8_t extra[8];
    adv_uart_t u = {.data = 0xEE, .ts = 99};
    adv_uart_rec(extra, &u);
    for (int i = 0; i < 4; i++) smp[16 + i] = (uint16_t)(extra[2 * i] | (extra[2 * i + 1] << 8));
    memcpy(pushed + npushed, extra, 8);
    npushed += 8;
    /* resend starting at FFFFFFFE (2 already-held samples before the wrap) */
    memset(mosi, 0, 512);
    ad_link_ctrl(mosi, 512);
    adv_frame_build(miso, 512, 0xFFFFFFFEu, smp + 2, 18, 0, 0, ST_STREAMING, 0, 0);
    ad_link_rx(miso, 512, got, &ngot);
    check_exact("L8 start<expected across the wrap (FFFFFFFE < 0000000C mod 2^32)");
}

/* drive register op until result != pending, max n transfers */
static int reg_op_run(size_t read_len, int n, uint32_t *val) {
    int r = 0;
    for (int i = 0; i < n && (r = ad_link_reg_result(val)) == 0; i++) xfer(read_len, false);
    return ad_link_reg_result(val);
}

/* L9 restart -> offset 0 -> resync without losing new data */
static void t_restart(int lose_confirm) {
    const char *nm = lose_confirm ? "L9b restart, confirming frame lost" : "L9a restart";
    fresh();
    for (int k = 0; k < 300; k++) push_uart(k);
    pump(512, 30);
    check_exact(nm);
    ADV_CHECK(F.rd > 1000, "%s: stream offset large before restart (%u)", nm, F.rd);
    /* old data still unread in the ring at restart time is flushed by the FPGA */
    for (int k = 0; k < 5; k++) push_uart(500 + k);
    npushed -= 5 * 8; /* flushed by the restart: not expected */
    ad_link_reg_write(R_UART_BAUD, 9600);
    if (lose_confirm) F.corrupt_next_frames = 1;
    xfer(512, false); /* carries the write; FPGA restarts */
    ADV_CHECK(F.restart_count == 1, "%s: FPGA restarted once", nm);
    for (int k = 0; k < 40; k++) push_uart(2000 + k); /* new data at offset 0 */
    uint32_t v = 0;
    int r = reg_op_run(512, 20, &v);
    pump(512, 20);
    check_exact(nm);
    ADV_CHECK(r == 1 && v == 9600, "%s: write reported OK with value 9600 (r=%d v=%u)", nm, r, v);
    ADV_CHECK(F.restart_count == 1, "%s: retries did not restart again (%d)", nm, F.restart_count);
    ADV_CHECK(F.rd == F.wr, "%s: FPGA ring acked after resync (rd=%u wr=%u)", nm, F.rd, F.wr);
    if (!lose_confirm)
        ADV_CHECK(F.ack_rejected == 0,
                  "%s: after REG_OK the MCU clears ACK_VALID, so no stale ack is rejected (FPGA §5) (%d)",
                  nm, F.ack_rejected);
    uint8_t e = ad_link_ble_fpga_err();
    ADV_CHECK(!(e & 0x20), "%s: a restart the MCU caused is not a discontinuity (bit 20), got %02X",
              nm, e);
}

/* L9c restart when the old expected offset is small: new data must not be
   mistaken for already-held samples (start<expected skip) */
static void t_restart_small(void) {
    fresh();
    for (int k = 0; k < 2; k++) push_uart(k); /* 8 samples */
    pump(512, 3);
    ad_link_reg_write(R_PROTO_SEL, P_CAN);
    xfer(512, false);
    for (int k = 0; k < 40; k++) push_uart(300 + k);
    uint32_t v;
    reg_op_run(512, 10, &v);
    pump(512, 10);
    check_exact("L9c restart with small old offset (8): first 8 new samples not skipped");
}

/* L10 RESTARTED is sticky until STATUS is read: no duplicate delivery meanwhile */
static void t_sticky_restarted(void) {
    fresh();
    for (int k = 0; k < 20; k++) push_uart(k);
    pump(512, 5);
    ad_link_reg_write(R_SPI_RATE, 1000000);
    uint32_t v;
    reg_op_run(512, 10, &v);
    for (int round = 0; round < 10; round++) {
        for (int k = 0; k < 10; k++) push_uart(100 + round * 10 + k);
        pump(512, 3);
    }
    check_exact("L10 frames keep showing RESTARTED (sticky until STATUS read)");
}

/* L11 REG_OK / REG_BAD_ADDR / reads */
static void t_regs(void) {
    fresh();
    uint32_t v = 0;
    F.regs[R_CAN_BRP] = 15; /* value only the FPGA knows: a read must fetch it */
    ad_link_reg_read(R_CAN_BRP);
    ADV_CHECK(reg_op_run(256, 10, &v) == 1 && v == 15, "L11 read CAN_BRP from the FPGA -> 15 (got %u)", v);
    F.force_bad_addr = true;
    ad_link_reg_write(R_SPI_MODE, 1);
    ADV_CHECK(reg_op_run(256, 10, &v) == -1, "L11 FPGA answers REG_BAD_ADDR to a write -> failure");
    F.force_bad_addr = false;
    ad_link_reg_write(0x77, 1);
    ADV_CHECK(reg_op_run(256, 10, &v) == -1, "L11 write unknown addr 77 -> failure (REG_BAD_ADDR)");
    ad_link_reg_read(0x99);
    ADV_CHECK(reg_op_run(256, 10, &v) == -1, "L11 read unknown addr 99 -> failure");
    ad_link_reg_write(R_CAN_BRP, 7);
    ADV_CHECK(reg_op_run(256, 10, &v) == 1 && F.regs[R_CAN_BRP] == 7, "L11 write CAN_BRP 7 applied");
    /* control block bytes of a write as the MCU sends them */
    ad_link_reg_write(R_UART_FORMAT, 0x97);
    memset(mosi, 0, 64);
    ad_link_ctrl(mosi, 64);
    adv_ctrl_t c;
    adv_ctrl_decode(mosi, 64, &c);
    ADV_CHECK(c.crc_ok && (c.flags & ADV_FLAG_REG_WRITE) && !(c.flags & ADV_FLAG_REG_READ) &&
                  c.addr == 0x11 && c.value == 0x97,
              "L11 write ctrl: flags %02X addr %02X value %X crc %d", c.flags, c.addr, c.value,
              c.crc_ok);
    bool zero_tail = true;
    for (int i = 15; i < 64; i++) zero_tail &= mosi[i] == 0;
    ADV_CHECK(zero_tail, "L11 ctrl bytes 15.. are 0x00");
    adv_fpga_transfer(&F, mosi, miso, 64);
    ad_link_rx(miso, 64, got, &ngot);
    reg_op_run(64, 5, &v);
}

/* L12 a write retried after a lost reply is harmless; L13 CTRL_BAD write not applied */
static void t_write_retry(void) {
    fresh();
    for (int k = 0; k < 30; k++) push_uart(k);
    pump(512, 5);
    ad_link_reg_write(R_UART_FORMAT, 0x17); /* 7E1 */
    F.corrupt_next_frames = 2;
    uint32_t v;
    int r = reg_op_run(512, 20, &v);
    ADV_CHECK(r == 1 && v == 0x17, "L12 write confirmed after two lost replies (r=%d)", r);
    ADV_CHECK(F.writes_applied >= 2, "L12 MCU re-sent the write (%d applications)", F.writes_applied);
    ADV_CHECK(F.restart_count == 1, "L12 retried write restarted only once (%d)", F.restart_count);

    fresh();
    ad_link_reg_write(R_PROTO_SEL, P_CAN);
    xfer(256, true); /* control block corrupted: FPGA must not apply, MCU must retry */
    ADV_CHECK(F.regs[R_PROTO_SEL] == P_UART, "L13 model did not apply a CTRL_BAD write");
    r = reg_op_run(256, 10, &v);
    ADV_CHECK(r == 1 && F.regs[R_PROTO_SEL] == P_CAN, "L13 MCU retried after CTRL_BAD (r=%d)", r);
}

/* L14/L15 confirmation must match address and value */
static void t_confirm_match(void) {
    fresh();
    ad_link_reg_write(R_UART_BAUD, 250000);
    memset(mosi, 0, 128);
    ad_link_ctrl(mosi, 128);
    adv_frame_build(miso, 128, 0, NULL, 0, 0, ADV_LS_REG_OK, ST_IDLE, R_UART_FORMAT, 250000);
    ad_link_rx(miso, 128, got, &ngot);
    uint32_t v;
    ADV_CHECK(ad_link_reg_result(&v) != 1,
              "L14 REG_OK echoing a different address (11 vs 10) must not confirm the write");
    fresh();
    ad_link_reg_write(R_UART_BAUD, 250000);
    memset(mosi, 0, 128);
    ad_link_ctrl(mosi, 128);
    adv_frame_build(miso, 128, 0, NULL, 0, 0, ADV_LS_REG_OK, ST_IDLE, R_UART_BAUD, 115200);
    ad_link_rx(miso, 128, got, &ngot);
    int r15 = ad_link_reg_result(&v);
    ADV_CHECK(r15 != 1, "L15a REG_OK with a different value read back must not confirm the write");
    /* FPGA keeps storing a different value: the MCU must give up with a failure */
    fresh();
    F.mangle_addr = R_SPI_RATE;
    ad_link_reg_write(R_SPI_RATE, 1000000);
    r15 = reg_op_run(512, 300, &v);
    ADV_CHECK(mutate == 2 ? r15 == 1 : r15 == -1,
              "L15b read-back keeps differing -> failure within 300 transfers (M2: 06 FAILED) (r=%d, writes %d)",
              r15, F.writes_applied);
}

/* L16 merged FPGA-errors bits from frame status bytes */
static void t_err_bits(void) {
    struct {
        uint8_t ls, cs, want_set, want_clear;
        const char *what;
    } c[] = {
        {0, ST_STREAMING | STATUS_RATE_ERR, 0x02, 0x05, "STATUS.RATE_ERR -> 02"},
        {0, ST_STREAMING | STATUS_BUS_STUCK, 0x04, 0x03, "STATUS.BUS_STUCK -> 04"},
        {ADV_LS_DROPPED, ST_STREAMING, 0x10, 0x07, "link DROPPED -> 10"},
        {0, ST_STREAMING | STATUS_DROPPED, 0x10, 0x07, "STATUS.DROPPED -> 10"},
        {0, ST_STREAMING | STATUS_FRAME_ERR, 0x40, 0x07, "STATUS.FRAME_ERR -> 40"},
        {ADV_LS_CTRL_BAD, ST_STREAMING, 0x08, 0x07, "CTRL_BAD -> 08"},
        {0, ST_STREAMING | STATUS_RESTARTED, 0x00, 0xFF, "RESTARTED is not sent to the app"},
    };
    for (size_t i = 0; i < sizeof c / sizeof c[0]; i++) {
        fresh();
        memset(mosi, 0, 128);
        ad_link_ctrl(mosi, 128);
        uint32_t drops = (c[i].ls & ADV_LS_DROPPED) ? 1 : 0; /* a real FPGA counts the drop too */
        adv_frame_build(miso, 128, F.rd, NULL, 0, drops, c[i].ls, c[i].cs, 0, 0);
        ad_link_rx(miso, 128, got, &ngot);
        uint8_t e = ad_link_ble_fpga_err();
        if (mutate == 3) e ^= 0x02;
        ADV_CHECK((e & c[i].want_set) == c[i].want_set && !(e & c[i].want_clear),
                  "L16 %s: errors byte %02X", c[i].what, e);
    }
}

int main(int argc, char **argv) {
    if (argc > 2 && !strcmp(argv[1], "-m")) mutate = atoi(argv[2]);
    t_basic();
    t_bad_frames();
    t_count_formula();
    t_ack_rejected();
    t_skip();
    t_wrap();
    t_restart(0);
    t_restart(1);
    t_restart_small();
    t_sticky_restarted();
    t_regs();
    t_write_retry();
    t_confirm_match();
    t_err_bits();
    return adv_summary("test_adv_link");
}
