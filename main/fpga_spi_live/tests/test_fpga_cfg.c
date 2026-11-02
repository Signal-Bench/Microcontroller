// Host tests for signalbench_fpga_cfg.c: the protocol v3 config block (contract section 3)
// and its send / resend / echo state machine, plus the link parser's echo bytes.
//
// Expected block bytes and CRCs were computed independently (Python bitwise
// CRC-16/CCITT-FALSE, "123456789" -> 0x29B1), not by the code under test.

#include "signalbench_fpga_cfg.h"
#include "signalbench_fpga_link.h"

#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static void check_bytes(const char *what, const uint8_t *got, size_t got_len, const uint8_t *exp, size_t exp_len)
{
    if (got_len != exp_len || memcmp(got, exp, exp_len) != 0) {
        printf("FAIL %s: got %zu bytes, expected %zu\n  got:", what, got_len, exp_len);
        for (size_t i = 0; i < got_len; i++) printf(" %02X", got[i]);
        printf("\n  exp:");
        for (size_t i = 0; i < exp_len; i++) printf(" %02X", exp[i]);
        printf("\n");
        fails++;
    }
}

static void test_block_bytes(void)
{
    uint8_t out[SB_CFG_BLOCK_LEN];
    const uint8_t crc_check[] = "123456789";
    CHECK(sb_fpga_link_crc16(crc_check, 9) == 0x29B1u);

    // gen 1, I2C, spi_cfg CPHA|LSB-first, 9600/9600/9600/115200.
    const sb_fpga_cfg_t a = {.gen = 1, .probe_mode = 3, .spi_cfg = 0x05, .div = {1250, 1250, 1250, 104}};
    static const uint8_t exp_a[] = {0xC3, 0x01, 0x03, 0x05, 0xE2, 0x04, 0xE2, 0x04, 0xE2, 0x04, 0x68, 0x00, 0x68, 0x2B};
    check_bytes("config block a", out, sb_fpga_cfg_encode(out, &a), exp_a, sizeof(exp_a));

    // Divisor extremes 16 and 65535 (LE), SPI mode 3, gen 0x2A.
    const sb_fpga_cfg_t b = {.gen = 0x2A, .probe_mode = 2, .spi_cfg = 0x03, .div = {16, 65535, 1250, 104}};
    static const uint8_t exp_b[] = {0xC3, 0x2A, 0x02, 0x03, 0x10, 0x00, 0xFF, 0xFF, 0xE2, 0x04, 0x68, 0x00, 0xA9, 0x6B};
    check_bytes("config block b", out, sb_fpga_cfg_encode(out, &b), exp_b, sizeof(exp_b));

    // Out-of-range fields are never encoded.
    sb_fpga_cfg_t bad = a;
    bad.probe_mode = 4;
    CHECK(sb_fpga_cfg_encode(out, &bad) == 0u);
    bad = a; bad.spi_cfg = 0x08;
    CHECK(sb_fpga_cfg_encode(out, &bad) == 0u);
    bad = a; bad.div[2] = 15;
    CHECK(sb_fpga_cfg_encode(out, &bad) == 0u);
    CHECK(sb_fpga_cfg_encode(NULL, &a) == 0u && sb_fpga_cfg_encode(out, NULL) == 0u);
}

static void test_divisor(void)
{
    uint16_t d = 0;
    CHECK(sb_fpga_cfg_divisor(9600u, &d) && d == 1250u);
    CHECK(sb_fpga_cfg_divisor(115200u, &d) && d == 104u);       // 104.17 -> 104
    CHECK(sb_fpga_cfg_divisor(750000u, &d) && d == 16u);
    CHECK(sb_fpga_cfg_divisor(774193u, &d) && d == 16u);        // 15.5 rounds up
    CHECK(sb_fpga_cfg_divisor(184u, &d) && d == 65217u);
    d = 7;
    CHECK(!sb_fpga_cfg_divisor(774194u, &d) && d == 7u);        // 15
    CHECK(!sb_fpga_cfg_divisor(183u, &d) && d == 7u);           // 65574
    CHECK(!sb_fpga_cfg_divisor(0u, &d) && !sb_fpga_cfg_divisor(1000000u, &d));
    CHECK(!sb_fpga_cfg_divisor(0xFFFFFFFFu, &d));
    CHECK(!sb_fpga_cfg_divisor(9600u, NULL));
}

static void test_probe_mode_map(void)
{
    uint8_t m = 0xEE;
    CHECK(sb_fpga_cfg_probe_mode_for_transport(1, &m) && m == SB_CFG_PROBE_SPI);
    CHECK(sb_fpga_cfg_probe_mode_for_transport(0, &m) && m == SB_CFG_PROBE_I2C);
    CHECK(sb_fpga_cfg_probe_mode_for_transport(2, &m) && m == SB_CFG_PROBE_DIO);
    CHECK(sb_fpga_cfg_probe_mode_for_transport(4, &m) && m == SB_CFG_PROBE_UART);
    m = 0xEE;
    CHECK(!sb_fpga_cfg_probe_mode_for_transport(3, &m) && m == 0xEE);      // CAN: unchanged
    CHECK(!sb_fpga_cfg_probe_mode_for_transport(0xFF, &m) && m == 0xEE);   // all: unchanged
    CHECK(!sb_fpga_cfg_probe_mode_for_transport(5, &m));
}

static void test_state_machine(void)
{
    static const uint32_t boot[4] = {9600, 9600, 9600, 115200};
    sb_fpga_cfg_sm_t sm;
    uint8_t blk[SB_CFG_BLOCK_LEN];

    sb_fpga_cfg_sm_init(&sm, boot);
    // Before anything: FPGA reset defaults are the live config, nothing confirmed, send due.
    CHECK(sb_fpga_cfg_sm_due(&sm, 0) && !sm.confirmed && !sb_fpga_cfg_sm_error(&sm));
    CHECK(sb_fpga_cfg_sm_gen(&sm) == 1 && sb_fpga_cfg_sm_mode_confirmed(&sm) == SB_CFG_PROBE_UNCONFIRMED);
    CHECK(sm.applied_baud[3] == 115200u && sm.applied.div[0] == SB_CFG_RESET_DIV_RS232);
    static const uint8_t exp_first[] = {0xC3, 0x01, 0x00, 0x00, 0xE2, 0x04, 0xE2, 0x04, 0xE2, 0x04, 0x68, 0x00, 0xAE, 0x28};
    check_bytes("first block", blk, sb_fpga_cfg_sm_block(&sm, blk, NULL), exp_first, sizeof(exp_first));

    // Pre-v3 gateware / FPGA reset echo 00 00 never confirms gen 1.
    sb_fpga_cfg_sm_sent(&sm, 1000, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, 0, 0);
    CHECK(!sm.confirmed && !sb_fpga_cfg_sm_due(&sm, 1099) && sb_fpga_cfg_sm_due(&sm, 1100));   // 100 ms resend

    // Matching echo confirms; nothing further is due.
    sb_fpga_cfg_sm_echo(&sm, 1, 0);
    CHECK(sm.confirmed && sb_fpga_cfg_sm_mode_confirmed(&sm) == 0 && !sb_fpga_cfg_sm_due(&sm, 5000));
    CHECK(sb_fpga_cfg_sm_done(&sm, 1) && !sb_fpga_cfg_sm_done(&sm, 2) && !sb_fpga_cfg_sm_done(&sm, 0));

    // A change: new gen, due at once, done only after the echo of the new gen + mode.
    const uint32_t r_mode = sb_fpga_cfg_sm_set_probe_mode(&sm, SB_CFG_PROBE_I2C);
    CHECK(r_mode == 2 && sb_fpga_cfg_sm_gen(&sm) == 2 && sb_fpga_cfg_sm_due(&sm, 5000) && !sm.confirmed);
    CHECK(sb_fpga_cfg_sm_mode_confirmed(&sm) == SB_CFG_PROBE_UNCONFIRMED);
    CHECK(sb_fpga_cfg_sm_set_probe_mode(&sm, SB_CFG_PROBE_I2C) == r_mode);   // no-op: same request
    CHECK(sb_fpga_cfg_sm_set_probe_mode(&sm, 4) == 0u);                     // invalid
    sb_fpga_cfg_sm_sent(&sm, 5000, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, 2, SB_CFG_PROBE_UART);                          // right gen, wrong mode
    CHECK(!sm.confirmed && !sb_fpga_cfg_sm_done(&sm, r_mode));
    sb_fpga_cfg_sm_echo(&sm, 2, SB_CFG_PROBE_I2C);
    CHECK(sm.confirmed && sb_fpga_cfg_sm_done(&sm, r_mode) && sb_fpga_cfg_sm_mode_confirmed(&sm) == 3);

    // SET_BAUD path: live baud changes only on confirmation.
    const uint32_t r_baud = sb_fpga_cfg_sm_set_baud(&sm, 0, 115200);
    CHECK(r_baud == 3 && sm.want.div[0] == 104 && sm.applied_baud[0] == 9600u);
    CHECK(sb_fpga_cfg_sm_set_baud(&sm, 0, 183) == 0u && sb_fpga_cfg_sm_set_baud(&sm, 4, 9600) == 0u);
    CHECK(sb_fpga_cfg_sm_gen(&sm) == 3);   // rejected requests create no generation

    // 10 failed tries -> FPGA error 0x08; it stays until confirmed; resends keep going.
    uint32_t t = 10000;
    for (unsigned i = 0; i < SB_CFG_MAX_TRIES; i++) {
        CHECK(sb_fpga_cfg_sm_due(&sm, t));
        CHECK(!sb_fpga_cfg_sm_error(&sm));
        sb_fpga_cfg_sm_sent(&sm, t, sm.want_req);
        sb_fpga_cfg_sm_echo(&sm, 2, SB_CFG_PROBE_I2C);   // FPGA still on the old gen
        t += SB_CFG_RESEND_MS;
    }
    CHECK(sb_fpga_cfg_sm_error(&sm) && sb_fpga_cfg_sm_due(&sm, t));
    sb_fpga_cfg_sm_sent(&sm, t, sm.want_req);
    CHECK(sb_fpga_cfg_sm_error(&sm));
    sb_fpga_cfg_sm_echo(&sm, 3, SB_CFG_PROBE_I2C);
    CHECK(!sb_fpga_cfg_sm_error(&sm) && sm.confirmed && sb_fpga_cfg_sm_done(&sm, r_baud));
    CHECK(sm.applied_baud[0] == 115200u && sm.applied.div[0] == 104u);

    // SPI cfg request; reserved bits rejected.
    CHECK(sb_fpga_cfg_sm_set_spi_cfg(&sm, 0x08) == 0u);
    const uint32_t r_spi = sb_fpga_cfg_sm_set_spi_cfg(&sm, 0x07);
    CHECK(r_spi == 4 && sm.want.spi_cfg == 7 && sm.applied.spi_cfg == 0);
    sb_fpga_cfg_sm_sent(&sm, t, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, 4, SB_CFG_PROBE_I2C);
    CHECK(sm.applied.spi_cfg == 7 && sb_fpga_cfg_sm_done(&sm, r_spi));

    // Confirmed, then the echo changes (FPGA reset unseen by the link): resend at once.
    sb_fpga_cfg_sm_echo(&sm, 0, 0);
    CHECK(!sm.confirmed && sb_fpga_cfg_sm_due(&sm, t) && sb_fpga_cfg_sm_mode_confirmed(&sm) == 0xFF);
    sb_fpga_cfg_sm_sent(&sm, t, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, 4, SB_CFG_PROBE_I2C);
    CHECK(sm.confirmed);

    // Link resync: send again even though confirmed; a matching echo re-confirms.
    sb_fpga_cfg_sm_resync(&sm);
    CHECK(sb_fpga_cfg_sm_due(&sm, t) && !sm.confirmed);
    sb_fpga_cfg_sm_echo(&sm, 4, SB_CFG_PROBE_I2C);
    CHECK(sm.confirmed && sb_fpga_cfg_sm_due(&sm, t));   // still sends once after the resync
    sb_fpga_cfg_sm_sent(&sm, t, sm.want_req);
    CHECK(!sb_fpga_cfg_sm_due(&sm, t + 1000));

    // gen wraps 255 -> 1, never 0.
    sm.want.gen = 254;
    (void)sb_fpga_cfg_sm_set_probe_mode(&sm, SB_CFG_PROBE_DIO);
    CHECK(sb_fpga_cfg_sm_gen(&sm) == 255);
    (void)sb_fpga_cfg_sm_set_probe_mode(&sm, SB_CFG_PROBE_SPI);
    CHECK(sb_fpga_cfg_sm_gen(&sm) == 1);
    sb_fpga_cfg_sm_echo(&sm, 0, SB_CFG_PROBE_SPI);
    CHECK(!sm.confirmed);

    // Out-of-range boot baud falls back to the FPGA reset default divisor.
    static const uint32_t odd_boot[4] = {0, 1000000, 19200, 115200};
    sb_fpga_cfg_sm_init(&sm, odd_boot);
    CHECK(sm.want.div[0] == 1250 && sm.want.div[1] == 1250 && sm.want.div[2] == 625 && sm.want_baud[0] == 9600u);
    sb_fpga_cfg_sm_init(&sm, NULL);
    CHECK(sm.want.div[3] == 104 && sm.want_baud[3] == 115200u);
}

// Fix: the block is encoded under the lock but sent outside it. A request landing during
// the transfer must stay due (send_now) and its tries must not be charged.
static void test_send_race(void)
{
    static const uint32_t boot[4] = {9600, 9600, 9600, 115200};
    sb_fpga_cfg_sm_t sm;
    uint8_t blk[SB_CFG_BLOCK_LEN];
    uint32_t req_on_wire = 0u;

    sb_fpga_cfg_sm_init(&sm, boot);
    CHECK(sb_fpga_cfg_sm_block(&sm, blk, &req_on_wire) == SB_CFG_BLOCK_LEN && req_on_wire == 1u && blk[1] == 1u);
    // ... SPI transfer of gen 1 in progress, control worker asks for a new baud ...
    const uint32_t r = sb_fpga_cfg_sm_set_baud(&sm, 1, 19200);
    CHECK(r == 2u);
    sb_fpga_cfg_sm_sent(&sm, 500, req_on_wire);
    CHECK(sm.send_now && sm.tries == 0u && sb_fpga_cfg_sm_due(&sm, 501));   // gen 2 still goes out at once
    CHECK(sb_fpga_cfg_sm_block(&sm, blk, &req_on_wire) == SB_CFG_BLOCK_LEN && req_on_wire == 2u && blk[1] == 2u);
    sb_fpga_cfg_sm_sent(&sm, 510, req_on_wire);
    CHECK(!sm.send_now && sm.tries == 1u && !sb_fpga_cfg_sm_due(&sm, 609) && sb_fpga_cfg_sm_due(&sm, 610));
    sb_fpga_cfg_sm_sent(NULL, 0, 0);   // NULL-safe
}

// Fix: a timed-out SET_BAUD / SET_SPI_CFG is rolled back (new gen), so FAILED = no change.
static void test_revert_on_timeout(void)
{
    static const uint32_t boot[4] = {9600, 9600, 9600, 115200};
    sb_fpga_cfg_sm_t sm;

    sb_fpga_cfg_sm_init(&sm, boot);
    sb_fpga_cfg_sm_sent(&sm, 0, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, 1, 0);
    CHECK(sm.confirmed);

    // Never confirmed: rolled back to 9600 with a new generation; live baud unchanged.
    const uint32_t r = sb_fpga_cfg_sm_set_baud(&sm, 0, 19200);
    CHECK(sm.want_baud[0] == 19200u && sm.want.div[0] == 625u && sb_fpga_cfg_sm_gen(&sm) == 2u);
    CHECK(!sb_fpga_cfg_sm_revert_baud(&sm, r, 0, 19200, 9600));
    CHECK(sm.want_baud[0] == 9600u && sm.want.div[0] == 1250u && sb_fpga_cfg_sm_gen(&sm) == 3u);
    CHECK(sm.send_now && sm.applied_baud[0] == 9600u && sm.applied.div[0] == 1250u);
    sb_fpga_cfg_sm_sent(&sm, 10, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, 3, 0);
    CHECK(sm.confirmed && sm.applied_baud[0] == 9600u);

    // Confirmed just after the wait gave up: kept, reported OK.
    const uint32_t r2 = sb_fpga_cfg_sm_set_baud(&sm, 0, 38400);
    sb_fpga_cfg_sm_sent(&sm, 20, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, sb_fpga_cfg_sm_gen(&sm), 0);
    CHECK(sb_fpga_cfg_sm_revert_baud(&sm, r2, 0, 38400, 9600) && sm.want_baud[0] == 38400u &&
          sm.applied_baud[0] == 38400u);

    // A later request replaced the value: the old request's rollback leaves it alone.
    const uint32_t ra = sb_fpga_cfg_sm_set_baud(&sm, 2, 19200);
    (void)sb_fpga_cfg_sm_set_baud(&sm, 2, 57600);
    const uint8_t gen_before = sb_fpga_cfg_sm_gen(&sm);
    CHECK(!sb_fpga_cfg_sm_revert_baud(&sm, ra, 2, 19200, 9600));
    CHECK(sm.want_baud[2] == 57600u && sb_fpga_cfg_sm_gen(&sm) == gen_before);

    // SPI cfg rollback; other fields are not touched.
    const uint32_t rs = sb_fpga_cfg_sm_set_spi_cfg(&sm, 0x03);
    CHECK(!sb_fpga_cfg_sm_revert_spi_cfg(&sm, rs, 0x03, 0x00));
    CHECK(sm.want.spi_cfg == 0x00u && sm.want_baud[2] == 57600u && sm.want_baud[0] == 38400u);
    CHECK(!sb_fpga_cfg_sm_revert_baud(NULL, 1, 0, 1, 1) && !sb_fpga_cfg_sm_revert_spi_cfg(NULL, 1, 0, 0));
}

// Fix: an echo of gen 0 (FPGA back at its reset config) drops the live bauds / spi_cfg /
// probe_mode to the FPGA reset defaults until our block is confirmed again.
static void test_gen0_resets_applied(void)
{
    static const uint32_t boot[4] = {9600, 9600, 9600, 115200};
    sb_fpga_cfg_sm_t sm;

    sb_fpga_cfg_sm_init(&sm, boot);
    (void)sb_fpga_cfg_sm_set_baud(&sm, 0, 115200);
    (void)sb_fpga_cfg_sm_set_spi_cfg(&sm, 0x03);
    (void)sb_fpga_cfg_sm_set_probe_mode(&sm, SB_CFG_PROBE_SPI);
    sb_fpga_cfg_sm_sent(&sm, 0, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, sb_fpga_cfg_sm_gen(&sm), SB_CFG_PROBE_SPI);
    CHECK(sm.confirmed && sm.applied_baud[0] == 115200u && sm.applied.spi_cfg == 0x03u);

    sb_fpga_cfg_sm_echo(&sm, 0, 0);   // FPGA reconfigured
    CHECK(!sm.confirmed && sm.send_now);
    CHECK(sm.applied_baud[0] == 9600u && sm.applied.div[0] == SB_CFG_RESET_DIV_RS232 &&
          sm.applied_baud[3] == 115200u && sm.applied.div[3] == SB_CFG_RESET_DIV_PROBE);
    CHECK(sm.applied.spi_cfg == 0u && sm.applied.probe_mode == SB_CFG_PROBE_UART && sm.applied.gen == 0u);
    CHECK(sm.want_baud[0] == 115200u && sm.want.spi_cfg == 0x03u);   // what we want is kept and resent
    sb_fpga_cfg_sm_sent(&sm, 10, sm.want_req);
    sb_fpga_cfg_sm_echo(&sm, sb_fpga_cfg_sm_gen(&sm), SB_CFG_PROBE_SPI);
    CHECK(sm.confirmed && sm.applied_baud[0] == 115200u && sm.applied.spi_cfg == 0x03u);
}

// Fix: the config-echo read while the stream is disabled must neither deliver nor drop
// records: sb_fpga_link_peek() reports the echo and leaves the ack where it was.
static void test_link_peek(void)
{
    uint8_t rx[32] = {0};
    uint8_t tx_before[32], tx_after[32];
    sb_fpga_link_t link, before;
    sb_fpga_link_frame_t f;

    sb_fpga_link_init(&link, false);
    // Sync the link at offset 100 with a 2-sample frame first (a normal read).
    rx[0] = 0xA5; rx[1] = 0x5A; rx[2] = 0x01;
    rx[11] = 100;                              // start = 100
    rx[15] = 2;                                // count 2
    rx[22] = 0xD1; rx[23] = 0x00; rx[24] = 0x11; rx[25] = 0x22;
    uint16_t crc = sb_fpga_link_crc16(rx, 26);
    rx[26] = (uint8_t)(crc >> 8); rx[27] = (uint8_t)crc;
    CHECK(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK && link.expected == 102u);

    // Disabled: a 32-byte peek returns 4 new samples at 102 plus echo gen 5 / mode 3.
    memset(rx, 0, sizeof(rx));
    rx[0] = 0xA5; rx[1] = 0x5A; rx[2] = 0x01; rx[3] = 5; rx[4] = 3;
    rx[11] = 102; rx[15] = 4;
    for (unsigned i = 0; i < 8u; i++) rx[22u + i] = (uint8_t)(0x40u + i);
    crc = sb_fpga_link_crc16(rx, 30);
    rx[30] = (uint8_t)(crc >> 8); rx[31] = (uint8_t)crc;
    before = link;
    sb_fpga_link_build_ctrl(&link, tx_before, sizeof(tx_before));
    CHECK(sb_fpga_link_peek(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    CHECK(f.cfg_gen == 5u && f.cfg_probe_mode == 3u && f.payload_len == 8u);
    CHECK(memcmp(&link, &before, sizeof(link)) == 0);           // position, ack, stats untouched
    sb_fpga_link_build_ctrl(&link, tx_after, sizeof(tx_after));
    CHECK(memcmp(tx_before, tx_after, sizeof(tx_after)) == 0);  // next read re-acks 102: FPGA resends
    rx[5] ^= 1u;
    CHECK(sb_fpga_link_peek(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_BAD_CRC && memcmp(&link, &before, sizeof(link)) == 0);
    CHECK(sb_fpga_link_peek(NULL, rx, sizeof(rx), &f) != SB_FPGA_LINK_OK);
}

// The link parser exposes MISO bytes 3-4 and accepts any value there (CRC-covered).
static void test_link_echo(void)
{
    uint8_t rx[64] = {0};
    sb_fpga_link_t link;
    sb_fpga_link_frame_t f;

    sb_fpga_link_init(&link, false);
    rx[0] = 0xA5; rx[1] = 0x5A; rx[2] = 0x01;
    rx[3] = 0x37; rx[4] = 0x02;                 // echo gen 0x37, probe_mode 2
    rx[15] = 2;                                 // count 2 samples
    rx[22] = 0xD1; rx[23] = 0x00; rx[24] = 0x11; rx[25] = 0x22;
    const uint16_t crc = sb_fpga_link_crc16(rx, 26);
    rx[26] = (uint8_t)(crc >> 8); rx[27] = (uint8_t)crc;
    CHECK(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    CHECK(f.cfg_gen == 0x37 && f.cfg_probe_mode == 2 && f.payload_len == 4 && f.payload[0] == 0xD1);
    rx[3] = 0x38;                               // byte 3 is covered by the CRC
    CHECK(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_BAD_CRC);
}

int main(void)
{
    test_block_bytes();
    test_divisor();
    test_probe_mode_map();
    test_state_machine();
    test_link_echo();
    test_send_race();
    test_revert_on_timeout();
    test_gen0_resets_applied();
    test_link_peek();
    if (fails != 0) {
        printf("%d FAILURE(S)\n", fails);
        return 1;
    }
    puts("PASS: config block bytes + CRC, divisor range, probe_mode map, send/resend/echo/10-try error, gen wrap, link echo bytes, send race (stale block keeps the new request due), timeout rollback, gen-0 echo resets live config, link peek leaves the ack");
    return 0;
}
