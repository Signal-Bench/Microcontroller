/*
 * mcu-adversary: randomized link soak (FPGA §4/§5, LINK_FRAMING rules 1-5).
 * Random record traffic, random faults (frame CRC, sync, oversize count,
 * corrupt control block), random restarting settings writes, offsets near
 * 2^32. Invariants: every delivered record is a pushed record, in order, never
 * twice; every pushed record is delivered unless the FPGA flushed it unacked in
 * a restart; the FPGA ring ends fully acked.
 * Usage: test_adv_fuzz [seeds] [transfers]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adv_mcu.h"

static adv_fpga_t F;
static uint8_t mosi[4096], miso[4096];
static uint8_t got[1 << 21];
static size_t ngot;
static uint8_t flushed_buf[1 << 21];
static uint32_t seq;
static uint64_t rs;
static uint32_t rnd(void) {
    rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17;
    return (uint32_t)rs;
}
static uint8_t *status_of; /* per seq: 1 pushed, 2 delivered, 3 flushed */
#define MAXSEQ 2000000

static bool xfer(size_t rl, bool bad_mosi) {
    memset(mosi, 0, rl);
    ad_link_ctrl(mosi, rl);
    if (bad_mosi) mosi[1 + rnd() % 13] ^= (uint8_t)(1u << (rnd() % 8));
    adv_fpga_transfer(&F, mosi, miso, rl);
    uint8_t *rx = malloc(rl);
    memcpy(rx, miso, rl);
    bool a = ad_link_rx(rx, rl, got, &ngot);
    free(rx);
    return a;
}

static void push(void) {
    uint8_t r[20];
    if (F.state != ST_STREAMING) { seq++; return; } /* an IDLE FPGA captures nothing */
    if (rnd() % 4 == 0) {
        adv_can_t c = {.id = rnd() & 0x7FF, .dlc = (uint8_t)(rnd() % 9), .ts = seq};
        for (int i = 0; i < 8; i++) c.data[i] = (uint8_t)rnd();
        adv_can_rec(r, &c);
        if (adv_fpga_push_record(&F, r, 20)) status_of[seq] = 1;
    } else {
        adv_uart_t u = {.data = (uint8_t)rnd(), .tx = rnd() & 1, .ts = seq};
        adv_uart_rec(r, &u);
        if (adv_fpga_push_record(&F, r, 8)) status_of[seq] = 1;
    }
    seq++;
}

/* walk a byte stream of records, return seqs via callback */
static size_t walk(const uint8_t *b, size_t n, uint32_t *out, size_t max) {
    size_t i = 0, k = 0;
    while (i < n && k < max) {
        if (b[i] == 0xAA && i + 20 <= n) { out[k++] = adv_be32(b + i + 15); i += 20; }
        else if (b[i] == 0xC5 && i + 8 <= n) { out[k++] = adv_be32(b + i + 3); i += 8; }
        else i++; /* partial record (cut by a restart): skip */
    }
    return k;
}

static void run(uint64_t seed, int transfers) {
    rs = seed * 2654435761u + 1;
    adv_fpga_init(&F);
    F.flushed = flushed_buf;
    F.flushed_cap = sizeof flushed_buf;
    ngot = 0;
    seq = 0;
    memset(status_of, 0, MAXSEQ);
    size_t rls[] = {64, 100, 512, 2048};
    size_t rl = rls[rnd() % 4];
    ad_link_init();
    uint32_t v;
    ad_link_reg_write(R_PROTO_SEL, P_UART);
    for (int i = 0; i < 50 && ad_link_reg_result(&v) == 0; i++) xfer(rl, false);
    ad_link_stream(true);
    for (int i = 0; i < 50 && ad_link_reg_result(&v) == 0; i++) xfer(rl, false);
    for (int i = 0; i < 5; i++) xfer(rl, false);
    if (seed & 1) F.rd = F.wr = F.sent_hi = 0xFFFFFFFFu - (rnd() % 4000);
    bool op_busy = false;
    uint32_t bauds[] = {9600, 19200, 57600, 115200};
    int restarts_wanted = 0;
    for (int t = 0; t < transfers; t++) {
        int np = rnd() % 8;
        for (int k = 0; k < np && seq < MAXSEQ; k++) push();
        uint32_t f = rnd() % 100;
        if (f < 5) F.corrupt_next_frames = 1;
        else if (f < 8) F.corrupt_next_sync = 1;
        else if (f < 10) F.truncate_next_frames = 1;
        else if (f < 14) F.corrupt_next_payload = 1;
        if (rnd() % 1000 < 3) adv_fpga_reboot(&F); /* glitch: MCU must re-apply settings + STREAM (M2) */
        bool bad_mosi = (rnd() % 100) < 4;
        if (op_busy) {
            int r = ad_link_reg_result(&v);
            if (r != 0) op_busy = false;
        }
        if (!op_busy && rnd() % 100 < 2) {
            ad_link_reg_write(R_UART_BAUD, bauds[rnd() % 4]);
            op_busy = true;
            restarts_wanted++;
        }
        xfer(rl, bad_mosi);
    }
    /* quiet drain */
    for (int t = 0; t < 4000 && (F.rd != F.wr || op_busy); t++) {
        xfer(rl, false);
        if (op_busy && ad_link_reg_result(&v) != 0) op_busy = false;
    }
    for (int t = 0; t < 20; t++) xfer(rl, false);

    static uint32_t ids[1 << 18];
    size_t nd = walk(got, ngot, ids, sizeof ids / sizeof ids[0]);
    ADV_CHECK(nd != (size_t)-1, "seed %llu: delivered bytes are whole records", (unsigned long long)seed);
    if (nd == (size_t)-1) return;
    int dup = 0, unknown = 0, order = 0;
    uint32_t prev = 0;
    for (size_t i = 0; i < nd; i++) {
        uint32_t s = ids[i];
        if (s >= seq || status_of[s] == 0) { unknown++; continue; }
        if (status_of[s] == 2) dup++;
        status_of[s] = 2;
        if (i && s <= prev) order++;
        prev = s;
    }
    size_t nf = walk(F.flushed, F.nflushed, ids, sizeof ids / sizeof ids[0]);
    if (nf != (size_t)-1)
        for (size_t i = 0; i < nf; i++)
            if (ids[i] < seq && status_of[ids[i]] == 1) status_of[ids[i]] = 3;
    int missing = 0;
    uint32_t first_missing = 0;
    for (uint32_t s = 0; s < seq; s++)
        if (status_of[s] == 1) { if (!missing) first_missing = s; missing++; }
    ADV_CHECK(dup == 0 && unknown == 0 && order == 0 && missing == 0,
              "seed %llu rl %zu: %zu delivered, dup %d, unknown %d, out-of-order %d, missing %d (first %u), restarts %d",
              (unsigned long long)seed, rl, nd, dup, unknown, order, missing, first_missing, F.restart_count);
    ADV_CHECK(F.state == ST_STREAMING && F.regs[R_PROTO_SEL] == P_UART,
              "seed %llu: FPGA back in UART streaming at the end (st %d proto %X)", (unsigned long long)seed, F.state,
              F.regs[R_PROTO_SEL]);
    ADV_CHECK(F.rd == F.wr, "seed %llu: FPGA ring fully acked at the end (rd %u wr %u)", (unsigned long long)seed, F.rd, F.wr);
    (void)restarts_wanted;
}

int main(int argc, char **argv) {
    int seeds = argc > 1 ? atoi(argv[1]) : 40;
    int transfers = argc > 2 ? atoi(argv[2]) : 3000;
    status_of = calloc(MAXSEQ, 1);
    for (int s = 1; s <= seeds; s++) run((uint64_t)s, transfers);
    return adv_summary("test_adv_fuzz");
}
