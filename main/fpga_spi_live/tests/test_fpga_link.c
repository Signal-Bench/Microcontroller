// Host test for the link v2 MCU side (signalbench_fpga_link.c), driven in a
// closed loop against the FPGA model (fpga_model.c, written from FPGA spec 4-5).
#include <stdlib.h>

#include "signalbench_fpga_link.h"
#include "fpga_model.h"
#include "test_util.h"

#define RL 512u

static fm_t F;
static uint8_t mosi[4096], miso[4096];
static uint8_t pushed[1 << 20], got[1 << 20];
static size_t npushed, ngot;

static void test_crc_and_ctrl(void)
{
    sb_fpga_link_t l;
    static uint8_t tx[4096];
    const uint8_t s[] = "123456789";

    CHECK_EQ(sb_fpga_link_crc16(s, 9), 0x29B1);

    sb_fpga_link_init(&l);
    const sb_fpga_regop_t w = {.kind = SB_FPGA_REGOP_WRITE, .addr = 0x10, .value = 0x0001C200};
    sb_fpga_link_build_ctrl(&l, &w, tx, 32);
    const uint8_t exp_head[13] = {0x5D, 0, 0, 0, 0, 32, 0, 0x02, 0x10, 0x00, 0xC2, 0x01, 0x00};
    CHECK_BYTES("ctrl write, unsynced", tx, 13, exp_head, 13);
    const uint16_t crc = sb_fpga_link_crc16(tx, 13);
    CHECK_EQ(tx[13], crc >> 8);
    CHECK_EQ(tx[14], crc & 0xFF);
    for (unsigned i = 15; i < 32; i++) CHECK_EQ(tx[i], 0);

    l.synced = true;
    l.expected = 0x11223344u;
    const sb_fpga_regop_t r = {.kind = SB_FPGA_REGOP_READ, .addr = 0x03, .value = 0xFFFFFFFF};
    sb_fpga_link_build_ctrl(&l, &r, tx, 4096 - 4);
    const uint8_t exp_r[13] = {0x5D, 0x44, 0x33, 0x22, 0x11, 0xFC, 0x0F, 0x05, 0x03, 0, 0, 0, 0};
    CHECK_BYTES("ctrl read, synced, value ignored", tx, 13, exp_r, 13);
    sb_fpga_link_build_ctrl(&l, NULL, tx, 32);
    CHECK_EQ(tx[7], 0x01);
    CHECK_EQ(tx[8], 0);
}

static void push(uint32_t k)
{
    uint8_t r[20];
    if (k % 3u == 0u) {
        r[0] = 0xAA;
        for (int i = 1; i < 19; i++) r[i] = (uint8_t)(k * 7u + (uint32_t)i);
        r[19] = 0x55;
        if (fm_push_record(&F, r, 20)) { memcpy(pushed + npushed, r, 20); npushed += 20; }
    } else {
        r[0] = 0xC5; r[1] = (uint8_t)(k & 0x80); r[2] = (uint8_t)k;
        r[3] = (uint8_t)(k >> 24); r[4] = (uint8_t)(k >> 16); r[5] = (uint8_t)(k >> 8); r[6] = (uint8_t)k;
        r[7] = 0x5A;
        if (fm_push_record(&F, r, 8)) { memcpy(pushed + npushed, r, 8); npushed += 8; }
    }
}

// One transfer through the model. corrupt_mosi flips a control-block bit.
static sb_fpga_link_result_t xfer(sb_fpga_link_t *l, const sb_fpga_regop_t *op, bool corrupt_mosi,
                                  sb_fpga_link_frame_t *fr)
{
    sb_fpga_link_build_ctrl(l, op, mosi, RL);
    if (corrupt_mosi) mosi[2] ^= 0x10;
    fm_transfer(&F, mosi, miso, RL);
    const sb_fpga_link_result_t res = sb_fpga_link_process(l, miso, RL, fr);
    if (res == SB_FPGA_LINK_OK) {
        memcpy(got + ngot, fr->payload, fr->payload_len);
        ngot += fr->payload_len;
    }
    return res;
}

static void test_closed_loop_with_faults(void)
{
    sb_fpga_link_t l;
    sb_fpga_link_frame_t fr;

    fm_init(&F);
    F.state = 1;   // streaming
    sb_fpga_link_init(&l);
    npushed = ngot = 0;
    srand(7);
    uint32_t k = 0;
    for (int t = 0; t < 4000; t++) {
        const int burst = rand() % 40;
        for (int i = 0; i < burst; i++) push(k++);
        const int fault = rand() % 20;
        if (fault == 0) F.corrupt_frames = 1;
        if (fault == 1) F.bad_sync_frames = 1;
        (void)xfer(&l, NULL, fault == 2, &fr);
    }
    for (int t = 0; t < 200; t++) (void)xfer(&l, NULL, false, &fr);
    CHECK(npushed > 100000);
    CHECK_BYTES("delivered exactly once, in order", got, ngot, pushed, npushed);
    CHECK(l.stats.bad_crc > 0 && l.stats.bad_sync > 0 && l.stats.ctrl_bad > 0);
    CHECK_EQ(l.stats.resyncs, 0);
    CHECK_EQ(F.ack_rejected, 0);
}

static void test_bad_len(void)
{
    sb_fpga_link_t l;
    sb_fpga_link_frame_t fr;
    uint8_t rx[64];

    sb_fpga_link_init(&l);
    memset(rx, 0xFF, sizeof(rx));
    rx[0] = 0xA5; rx[1] = 0x5A; rx[2] = 0x02;
    rx[20] = 20;   // 20 samples cannot fit 64 bytes
    rx[21] = 0;
    CHECK_EQ(sb_fpga_link_process(&l, rx, sizeof(rx), &fr), SB_FPGA_LINK_BAD_LEN);
    rx[2] = 0x01;  // v1 frame is not accepted
    CHECK_EQ(sb_fpga_link_process(&l, rx, sizeof(rx), &fr), SB_FPGA_LINK_BAD_SYNC);
    CHECK_EQ(l.stats.bad_len, 1);
    CHECK_EQ(l.stats.bad_sync, 1);
}

// A restarting write: the confirming frame (REG_OK) is dropped with
// rewind_unsync; the next frame starts at 0 and is taken as a jump, not loss.
static void test_restart_rewind(void)
{
    sb_fpga_link_t l;
    sb_fpga_link_frame_t fr;

    fm_init(&F);
    F.state = 1;
    F.regs[0x04] = 4;
    sb_fpga_link_init(&l);
    npushed = ngot = 0;
    for (uint32_t k = 0; k < 300; k++) push(k);
    for (int t = 0; t < 10; t++) (void)xfer(&l, NULL, false, &fr);
    CHECK_BYTES("before restart", got, ngot, pushed, npushed);
    CHECK(l.expected > 0);

    const sb_fpga_regop_t w = {.kind = SB_FPGA_REGOP_WRITE, .addr = 0x10, .value = 9600};
    for (uint32_t k = 0; k < 10; k++) push(1000 + k);   // these are flushed by the restart
    const size_t keep = ngot;
    CHECK_EQ(xfer(&l, &w, false, &fr), SB_FPGA_LINK_OK);
    CHECK(fr.status & SB_FPGA_LINK_ST_REG_OK);
    CHECK(fr.cap_status & 0x08);
    CHECK_EQ(fr.count, 0);
    CHECK_EQ(F.restarts, 1);
    sb_fpga_link_rewind_unsync(&l);
    ngot = keep;
    npushed = 0;
    ngot = 0;
    for (uint32_t k = 0; k < 50; k++) push(2000 + k);
    CHECK_EQ(xfer(&l, NULL, false, &fr), SB_FPGA_LINK_OK);
    CHECK(fr.resynced && fr.jumped && !fr.lost);
    CHECK_EQ(fr.start, 0);
    for (int t = 0; t < 5; t++) (void)xfer(&l, NULL, false, &fr);
    CHECK_BYTES("after restart", got, ngot, pushed, npushed);
    CHECK_EQ(l.stats.resyncs, 0);
    CHECK_EQ(l.stats.ack_rejected, 0);
}

// rewind_unsync after a write that did NOT restart: the next frame continues
// where we were (no jump, no duplicates).
static void test_rewind_no_restart(void)
{
    sb_fpga_link_t l;
    sb_fpga_link_frame_t fr;

    fm_init(&F);
    F.state = 1;
    sb_fpga_link_init(&l);
    npushed = ngot = 0;
    for (uint32_t k = 0; k < 400; k++) push(k);
    (void)xfer(&l, NULL, false, &fr);
    (void)xfer(&l, NULL, false, &fr);
    const sb_fpga_regop_t w = {.kind = SB_FPGA_REGOP_WRITE, .addr = 0x10, .value = 115200};   // same value
    const size_t before = ngot;
    CHECK_EQ(xfer(&l, &w, false, &fr), SB_FPGA_LINK_OK);
    CHECK(fr.count > 0);
    CHECK_EQ(F.restarts, 0);
    sb_fpga_link_rewind_unsync(&l);
    ngot = before;   // the engine drops this frame's payload
    CHECK_EQ(xfer(&l, NULL, false, &fr), SB_FPGA_LINK_OK);
    CHECK(fr.resynced && !fr.jumped && !fr.lost);
    for (int t = 0; t < 40; t++) (void)xfer(&l, NULL, false, &fr);
    CHECK_BYTES("no restart: no loss, no duplicates", got, ngot, pushed, npushed);
}

// A restarting write whose confirming frame is lost: the next ack is beyond
// what the FPGA sent, it answers ACK_REJECTED; with expect_reject that is a
// planned resync (not counted).
static void test_lost_confirm_expect_reject(void)
{
    sb_fpga_link_t l;
    sb_fpga_link_frame_t fr;

    fm_init(&F);
    F.state = 1;
    sb_fpga_link_init(&l);
    npushed = ngot = 0;
    for (uint32_t k = 0; k < 200; k++) push(k);
    for (int t = 0; t < 8; t++) (void)xfer(&l, NULL, false, &fr);
    CHECK(l.expected > 0);
    const sb_fpga_regop_t w = {.kind = SB_FPGA_REGOP_WRITE, .addr = 0x11, .value = 0x18};
    F.corrupt_frames = 1;
    CHECK_EQ(xfer(&l, &w, false, &fr), SB_FPGA_LINK_BAD_CRC);
    CHECK_EQ(F.restarts, 1);
    sb_fpga_link_expect_reject(&l);
    npushed = ngot = 0;
    for (uint32_t k = 0; k < 30; k++) push(500 + k);
    CHECK_EQ(xfer(&l, &w, false, &fr), SB_FPGA_LINK_OK);   // same write again: no-op
    CHECK(fr.status & SB_FPGA_LINK_ST_ACK_REJECTED);
    CHECK(fr.resynced && fr.jumped && !fr.lost);
    CHECK_EQ(l.stats.resyncs, 0);
    CHECK_EQ(l.stats.ack_rejected, 0);
    CHECK_EQ(F.restarts, 1);
    for (int t = 0; t < 5; t++) (void)xfer(&l, NULL, false, &fr);
    CHECK_BYTES("after lost confirm", got, ngot, pushed, npushed);

    // Without expect_reject, an ACK_REJECTED is counted (unexpected FPGA reset).
    fm_reset(&F);
    F.state = 1;
    for (uint32_t k = 0; k < 5; k++) push(k);
    CHECK_EQ(xfer(&l, NULL, false, &fr), SB_FPGA_LINK_OK);
    CHECK(fr.lost);
    CHECK_EQ(l.stats.resyncs, 1);
    CHECK_EQ(l.stats.ack_rejected, 1);
}

int main(void)
{
    test_crc_and_ctrl();
    test_closed_loop_with_faults();
    test_bad_len();
    test_restart_rewind();
    test_rewind_no_restart();
    test_lost_confirm_expect_reject();
    return test_summary("test_fpga_link");
}
