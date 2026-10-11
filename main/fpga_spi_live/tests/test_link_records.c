// Host tests for signalbench_link_records.c (CAN/UART record demux and the CAN
// and UART SB frame encoders) and signalbench_battery_frame.c.
//
// Expected bytes are written out by hand from CONTRACT.md sections 1, 2, 4, 5
// (validation/battery_can_chain/CONTRACT.md), not produced by the code under
// test. Optional argument: a vectors file from the FPGA testbench (see
// replay_vectors()).

#define _POSIX_C_SOURCE 200809L   // getline

#include "signalbench_link_records.h"
#include "signalbench_battery_frame.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>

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

// ---------------------------------------------------------------------------
// Raw records exactly as they appear on the link (CONTRACT.md section 1 / 5)
// ---------------------------------------------------------------------------

// Standard ID 0x123, DLC 8, flags ack_ok|crc_ok (0x18), ts 0x00012345.
static const uint8_t REC_CAN_STD[20] = {
    0xAA, 0x18, 0x00, 0x00, 0x01, 0x23, 0x08,
    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
    0x00, 0x01, 0x23, 0x45, 0x55,
};
// Extended ID 0x1ABCDEF0, DLC 0, flags ide|ack_ok|crc_ok (0x98), dropped, ts 0xDEADBEEF.
static const uint8_t REC_CAN_EXT_DLC0[20] = {
    0xAA, 0x98, 0x1A, 0xBC, 0xDE, 0xF0, 0x80,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0xDE, 0xAD, 0xBE, 0xEF, 0x55,
};
// UART chan 1, data 'K', no flags, ts 0x00000BB8 (3000 us).
static const uint8_t REC_UART_1K[8] = { 0xC5, 0x40, 0x4B, 0x00, 0x00, 0x0B, 0xB8, 0x5A };
// UART chan 2 (RS-485), framing error, data 0x7F, ts 1,000,000 us (0x000F4240).
static const uint8_t REC_UART_2FERR[8] = { 0xC5, 0xA0, 0x7F, 0x00, 0x0F, 0x42, 0x40, 0x5A };

static sb_can_record_t can_rec(const uint8_t *raw)
{
    sb_can_record_t r;
    assert(sb_can_rec_decode(raw, &r));
    return r;
}

// ---------------------------------------------------------------------------
// Decode
// ---------------------------------------------------------------------------

static void test_decode(void)
{
    sb_can_record_t c;
    sb_uart_record_t u;

    CHECK(sb_can_rec_decode(REC_CAN_STD, &c));
    CHECK(c.id == 0x123u && c.dlc == 8u && c.flags == 0x18u && !c.dropped && c.timestamp == 0x00012345u);
    CHECK(c.data[0] == 0x11u && c.data[7] == 0x88u);

    CHECK(sb_can_rec_decode(REC_CAN_EXT_DLC0, &c));
    CHECK(c.id == 0x1ABCDEF0u && c.dlc == 0u && c.dropped && c.timestamp == 0xDEADBEEFu);

    CHECK(sb_uart_rec_decode(REC_UART_1K, &u));
    CHECK(u.chan == 1u && u.data == 'K' && !u.framing_err && !u.brk && !u.dropped && u.timestamp == 3000u);
    CHECK(sb_uart_rec_decode(REC_UART_2FERR, &u));
    CHECK(u.chan == 2u && u.data == 0x7Fu && u.framing_err && !u.brk && u.timestamp == 1000000u);

    uint8_t bad[20];
    memcpy(bad, REC_CAN_STD, 20);
    bad[19] = 0x54;
    CHECK(!sb_can_rec_decode(bad, &c));
}

// ---------------------------------------------------------------------------
// CAN SB frame encoder
// ---------------------------------------------------------------------------

static void test_can_encode_std(void)
{
    const sb_can_record_t r = can_rec(REC_CAN_STD);
    uint8_t out[244];
    size_t packed = 99;
    static const uint8_t exp[] = {
        0x53, 0x42, 0x01, 0x00, 0x07, 0x00, 0x20, 0x00,   // hdr, seq 7, tlv_len 32
        0x01, 0x01, 0x03,                                 // Transport = CAN
        0x40, 0x04, 0x23, 0x01, 0x00, 0x00,               // ID 0x123 LE
        0x41, 0x01, 0x08,                                 // DLC 8
        0x42, 0x08, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
        0x43, 0x02, 0x18, 0x00,                           // status: flags 0x18, no drops
        0x44, 0x04, 0x45, 0x23, 0x01, 0x00,               // ts 0x00012345 LE
    };
    const size_t len = sb_can_encode_frame(out, sizeof(out), 7, &r, 1, 0, false, &packed);
    check_bytes("CAN std DLC8", out, len, exp, sizeof(exp));
    CHECK(packed == 1);
}

static void test_can_encode_ext_dlc0_dropped(void)
{
    const sb_can_record_t r = can_rec(REC_CAN_EXT_DLC0);
    uint8_t out[244];
    size_t packed = 0;
    static const uint8_t exp[] = {
        0x53, 0x42, 0x01, 0x03, 0x34, 0x12, 0x1A, 0x00,   // flags overflow|dropped, seq 0x1234, tlv_len 26
        0x01, 0x01, 0x03,
        0x03, 0x02, 0x03, 0x00,                           // Overflow: 3 records
        0x40, 0x04, 0xF0, 0xDE, 0xBC, 0x1A,               // ID 0x1ABCDEF0 LE
        0x41, 0x01, 0x00,                                 // DLC 0, no 0x42
        0x43, 0x02, 0x98, 0x03,                           // flags 0x98; rec dropped | link dropped
        0x44, 0x04, 0xEF, 0xBE, 0xAD, 0xDE,
    };
    const size_t len = sb_can_encode_frame(out, sizeof(out), 0x1234, &r, 1, 3, true, &packed);
    check_bytes("CAN ext DLC0 dropped+overflow", out, len, exp, sizeof(exp));
    CHECK(packed == 1);
}

static void test_can_encode_rtr_and_dlc15(void)
{
    uint8_t raw[20];
    uint8_t out[244];
    size_t packed = 0;

    // RTR, DLC 4: DLC TLV says 4, data TLV omitted.
    memcpy(raw, REC_CAN_STD, 20);
    raw[1] = 0x58;            // rtr | ack_ok | crc_ok
    raw[6] = 0x04;
    sb_can_record_t r = can_rec(raw);
    static const uint8_t exp_rtr[] = {
        0x53, 0x42, 0x01, 0x00, 0x00, 0x00, 0x16, 0x00,   // tlv_len 22
        0x01, 0x01, 0x03,
        0x40, 0x04, 0x23, 0x01, 0x00, 0x00,
        0x41, 0x01, 0x04,
        0x43, 0x02, 0x58, 0x00,
        0x44, 0x04, 0x45, 0x23, 0x01, 0x00,
    };
    size_t len = sb_can_encode_frame(out, sizeof(out), 0, &r, 1, 0, false, &packed);
    check_bytes("CAN RTR", out, len, exp_rtr, sizeof(exp_rtr));

    // DLC 15 (classic CAN: 8 bytes) -> DLC TLV 8, 8 data bytes.
    memcpy(raw, REC_CAN_STD, 20);
    raw[6] = 0x0F;
    r = can_rec(raw);
    len = sb_can_encode_frame(out, sizeof(out), 0, &r, 1, 0, false, &packed);
    CHECK(len == 40u && out[19] == 0x08u && out[20] == 0x42u && out[21] == 0x08u);
}

static void test_can_packing(void)
{
    sb_can_record_t recs[20];
    uint8_t out[300];
    size_t packed = 0;

    for (int i = 0; i < 20; i++) {
        recs[i] = can_rec(REC_CAN_STD);
        recs[i].id = (uint32_t)i;
    }
    // MTU 247 -> 244-byte packets: 11 + 8 x 29 = 243.
    size_t len = sb_can_encode_frame(out, 244, 1, recs, 20, 0, false, &packed);
    CHECK(packed == 8 && len == 243);
    CHECK(out[6] == (uint8_t)(243 - 8) && out[7] == 0);
    CHECK(out[11 + 7 * 29 + 2] == 7);            // 8th group carries ID 7
    // With an Overflow TLV (4 bytes) only 7 fit after... 15 + 8*29 = 247 > 244.
    len = sb_can_encode_frame(out, 244, 1, recs, 20, 1, false, &packed);
    CHECK(packed == 7 && len == 15 + 7 * 29);
    // Default MTU 23 (20-byte payload): cannot carry one record.
    CHECK(sb_can_encode_frame(out, 20, 1, recs, 20, 0, false, &packed) == 0 && packed == 0);
    // Smallest legal output.
    CHECK(sb_can_encode_frame(out, SB_CAN_FRAME_MIN_LEN, 1, recs, 20, 0xFFFF, true, &packed) ==
          SB_CAN_FRAME_MIN_LEN && packed == 1);
    // Nothing to send.
    CHECK(sb_can_encode_frame(out, 244, 1, recs, 0, 0, false, &packed) == 0);
}

// ---------------------------------------------------------------------------
// UART SB frame encoder
// ---------------------------------------------------------------------------

static const uint32_t BAUD[SB_UART_CHANNELS] = { 115200u, 9600u, 115200u };

static sb_uart_record_t ur(uint8_t chan, uint8_t data, uint32_t ts)
{
    sb_uart_record_t r = { .timestamp = ts, .chan = chan, .data = data };
    return r;
}

static void test_uart_interleaved(void)
{
    // ch0 "Hi", ch1 "OK", ch0 "!" interleaved in arrival order.
    const sb_uart_record_t recs[] = {
        ur(0, 'H', 1000), ur(0, 'i', 1087), ur(1, 'O', 1200), ur(1, 'K', 2240), ur(0, '!', 2300),
    };
    uint8_t out[244];
    size_t packed = 0;
    static const uint8_t exp[] = {
        0x53, 0x42, 0x01, 0x00, 0x05, 0x00, 0x3B, 0x00,   // seq 5, tlv_len 59
        0x01, 0x01, 0x04,                                 // Transport = UART
        0x52, 0x01, 0x00,                                 // run 1: ch0
        0x50, 0x04, 0x00, 0xC2, 0x01, 0x00,               //   baud 115200
        0x54, 0x04, 0xE8, 0x03, 0x00, 0x00,               //   ts 1000
        0x51, 0x02, 'H', 'i',
        0x52, 0x01, 0x01,                                 // run 2: ch1
        0x50, 0x04, 0x80, 0x25, 0x00, 0x00,               //   baud 9600
        0x54, 0x04, 0xB0, 0x04, 0x00, 0x00,               //   ts 1200
        0x51, 0x02, 'O', 'K',
        0x52, 0x01, 0x00,                                 // run 3: ch0
        0x50, 0x04, 0x00, 0xC2, 0x01, 0x00,
        0x54, 0x04, 0xFC, 0x08, 0x00, 0x00,               //   ts 2300
        0x51, 0x01, '!',
    };
    const size_t len = sb_uart_encode_frame(out, sizeof(out), 5, BAUD, recs, 5, 0, &packed);
    check_bytes("UART interleaved channels", out, len, exp, sizeof(exp));
    CHECK(packed == 5);
}

static void test_uart_framing_break_dropped(void)
{
    uint8_t out[244];
    size_t packed = 0;

    // RS-485 (ch2): 'a', 'b' with framing error, 'c' -> runs "ab" (status 01) and "c".
    sb_uart_record_t recs[3] = { ur(2, 'a', 0), ur(2, 'b', 87), ur(2, 'c', 174) };
    recs[1].framing_err = true;
    static const uint8_t exp_ferr[] = {
        0x53, 0x42, 0x01, 0x00, 0x00, 0x00, 0x2B, 0x00,   // tlv_len 43
        0x01, 0x01, 0x04,
        0x52, 0x01, 0x02, 0x50, 0x04, 0x00, 0xC2, 0x01, 0x00, 0x54, 0x04, 0x00, 0x00, 0x00, 0x00,
        0x51, 0x02, 'a', 'b',
        0x53, 0x01, 0x01,                                 // framing error on last byte
        0x52, 0x01, 0x02, 0x50, 0x04, 0x00, 0xC2, 0x01, 0x00, 0x54, 0x04, 0xAE, 0x00, 0x00, 0x00,
        0x51, 0x01, 'c',
    };
    size_t len = sb_uart_encode_frame(out, sizeof(out), 0, BAUD, recs, 3, 0, &packed);
    check_bytes("UART framing error", out, len, exp_ferr, sizeof(exp_ferr));
    CHECK(packed == 3);

    // Break on ch0: 'z' then break (0x00) then 'y' -> "z\0" status 02, "y".
    sb_uart_record_t brk[3] = { ur(0, 'z', 10), ur(0, 0x00, 97), ur(0, 'y', 2000) };
    brk[1].brk = true;
    static const uint8_t exp_brk[] = {
        0x53, 0x42, 0x01, 0x00, 0x01, 0x00, 0x2B, 0x00,
        0x01, 0x01, 0x04,
        0x52, 0x01, 0x00, 0x50, 0x04, 0x00, 0xC2, 0x01, 0x00, 0x54, 0x04, 0x0A, 0x00, 0x00, 0x00,
        0x51, 0x02, 'z', 0x00,
        0x53, 0x01, 0x02,                                 // break
        0x52, 0x01, 0x00, 0x50, 0x04, 0x00, 0xC2, 0x01, 0x00, 0x54, 0x04, 0xD0, 0x07, 0x00, 0x00,
        0x51, 0x01, 'y',
    };
    len = sb_uart_encode_frame(out, sizeof(out), 1, BAUD, brk, 3, 0, &packed);
    check_bytes("UART break", out, len, exp_brk, sizeof(exp_brk));

    // Dropped before 'b' -> "a", then "b" with status 04; header flag DROPPED; overflow 2.
    sb_uart_record_t dr[2] = { ur(0, 'a', 0), ur(0, 'b', 87) };
    dr[1].dropped = true;
    static const uint8_t exp_drop[] = {
        0x53, 0x42, 0x01, 0x03, 0x02, 0x00, 0x2E, 0x00,   // flags overflow|dropped, tlv_len 46
        0x01, 0x01, 0x04,
        0x03, 0x02, 0x02, 0x00,
        0x52, 0x01, 0x00, 0x50, 0x04, 0x00, 0xC2, 0x01, 0x00, 0x54, 0x04, 0x00, 0x00, 0x00, 0x00,
        0x51, 0x01, 'a',
        0x52, 0x01, 0x00, 0x50, 0x04, 0x00, 0xC2, 0x01, 0x00, 0x54, 0x04, 0x57, 0x00, 0x00, 0x00,
        0x51, 0x01, 'b',
        0x53, 0x01, 0x04,                                 // dropped before this run
    };
    len = sb_uart_encode_frame(out, sizeof(out), 2, BAUD, dr, 2, 2, &packed);
    check_bytes("UART dropped", out, len, exp_drop, sizeof(exp_drop));

    // Dropped alone (no overflow TLV) still sets header bit1.
    len = sb_uart_encode_frame(out, sizeof(out), 2, BAUD, dr, 2, 0, &packed);
    CHECK(len > 0 && out[3] == 0x02);
}

static void test_uart_gap_and_full(void)
{
    uint8_t out[400];
    size_t packed = 0;

    // 115200 baud: 11 byte times = 954.86 us start-to-start. 956 us breaks, 954 us does not.
    const sb_uart_record_t gap[3] = { ur(0, 'a', 0), ur(0, 'b', 956), ur(0, 'c', 956 + 954) };
    size_t len = sb_uart_encode_frame(out, 244, 0, BAUD, gap, 3, 0, &packed);
    CHECK(packed == 3);
    CHECK(len == 11 + (17 + 1) + (17 + 2));
    CHECK(out[11 + 18 + 15] == 0x51 && out[11 + 18 + 16] == 2 && out[11 + 18 + 17] == 'b' && out[11 + 18 + 18] == 'c');

    // 9600 baud (ch1): 11 byte times = 11458 us. 11000 us continues the run.
    const sb_uart_record_t slow[2] = { ur(1, 'p', 0), ur(1, 'q', 11000) };
    len = sb_uart_encode_frame(out, 244, 0, BAUD, slow, 2, 0, &packed);
    CHECK(len == 11 + 17 + 2);
    // 9600 baud (the production setting, CONTRACT.md section 6): idle > 10 byte times
    // (10.4 ms) splits the run - 11500 us start-to-start breaks.
    const sb_uart_record_t slow_gap[2] = { ur(1, 'p', 0), ur(1, 'q', 11500) };
    len = sb_uart_encode_frame(out, 244, 0, BAUD, slow_gap, 2, 0, &packed);
    CHECK(len == 11 + (17 + 1) + (17 + 1) && packed == 2);

    // Timestamp wrap (2^32 us): delta computed mod 2^32.
    const sb_uart_record_t wrap[2] = { ur(0, 'w', 0xFFFFFFF0u), ur(0, 'x', 0x00000040u) };
    len = sb_uart_encode_frame(out, 244, 0, BAUD, wrap, 2, 0, &packed);
    CHECK(len == 11 + 17 + 2);

    // Packet full: 300 contiguous bytes, 244-byte packet -> one run of 244 - 11 - 17 = 216.
    static sb_uart_record_t many[300];
    for (int i = 0; i < 300; i++) {
        many[i] = ur(0, (uint8_t)i, (uint32_t)i * 87u);
    }
    len = sb_uart_encode_frame(out, 244, 0, BAUD, many, 300, 0, &packed);
    CHECK(packed == 216 && len == 244 && out[27] == 216);
    // Bigger buffer: a run caps at 255 bytes (one-byte TLV length), then a new run starts.
    len = sb_uart_encode_frame(out, 400, 0, BAUD, many, 300, 0, &packed);
    CHECK(out[27] == 255);
    CHECK(packed == 300);                          // 255 + the remaining 45
    CHECK(len == 11 + (17 + 255) + (17 + 45));
    CHECK(out[11 + 17 + 255 + 15] == 0x51 && out[11 + 17 + 255 + 16] == 45);
    // Too small for one run with status.
    CHECK(sb_uart_encode_frame(out, SB_UART_FRAME_MIN_LEN - 1, 0, BAUD, many, 300, 0, &packed) == 0);
}

// ---------------------------------------------------------------------------
// Demux parser
// ---------------------------------------------------------------------------

typedef struct {
    sb_can_record_t can[64];
    sb_uart_record_t uart[64];
    size_t nc, nu;
} collected_t;

static void feed_chunks(sb_link_rec_parser_t *p, const uint8_t *s, size_t len, size_t chunk, collected_t *c)
{
    sb_can_record_t cq[SB_CAN_REC_LEN];
    sb_uart_record_t uq[SB_CAN_REC_LEN];
    size_t off = 0;

    while (off < len) {
        const size_t n = (len - off < chunk) ? (len - off) : chunk;
        sb_link_rec_out_t out = { .can = cq, .can_cap = 4, .uart = uq, .uart_cap = 8 };
        const size_t used = sb_link_rec_feed(p, &s[off], n, &out);
        assert(used == n);
        for (size_t i = 0; i < out.can_n; i++) c->can[c->nc++] = cq[i];
        for (size_t i = 0; i < out.uart_n; i++) c->uart[c->nu++] = uq[i];
        off += n;
    }
}

static size_t append(uint8_t *s, size_t at, const uint8_t *rec, size_t len)
{
    memcpy(&s[at], rec, len);
    return at + len;
}

static void test_demux_mixed(void)
{
    uint8_t s[256];
    size_t n = 0;

    n = append(s, n, REC_CAN_STD, 20);
    n = append(s, n, REC_UART_1K, 8);
    n = append(s, n, REC_UART_2FERR, 8);
    n = append(s, n, REC_CAN_EXT_DLC0, 20);
    n = append(s, n, REC_UART_1K, 8);

    for (size_t chunk = 1; chunk <= n; chunk++) {
        sb_link_rec_parser_t p;
        collected_t c = {0};
        sb_link_rec_parser_init(&p);
        feed_chunks(&p, s, n, chunk, &c);
        CHECK(c.nc == 2 && c.nu == 3);
        CHECK(c.can[0].id == 0x123u && c.can[1].id == 0x1ABCDEF0u);
        CHECK(c.uart[0].chan == 1 && c.uart[1].chan == 2 && c.uart[1].framing_err && c.uart[2].data == 'K');
        CHECK(p.stats.resyncs == 0 && p.stats.skipped_bytes == 0 && p.fill == 0);
    }
}

static void test_demux_misaligned_resync(void)
{
    uint8_t s[256];
    size_t n = 0;
    // Start mid-stream: tail of a record plus false markers (0xAA, 0xC5) that do not
    // have their end marker at the right offset.
    static const uint8_t junk[] = { 0x3C, 0xAA, 0x01, 0xC5, 0x02, 0x03 };
    uint8_t bad_uart[8];

    memcpy(bad_uart, REC_UART_1K, 8);
    bad_uart[7] = 0x5B;                                   // corrupt end marker

    n = append(s, n, junk, sizeof(junk));
    n = append(s, n, REC_CAN_STD, 20);                    // recovered
    n = append(s, n, REC_UART_2FERR, 8);                  // recovered (locked)
    n = append(s, n, bad_uart, 8);                        // lost -> resync
    n = append(s, n, REC_UART_1K, 8);                     // recovered
    n = append(s, n, REC_CAN_EXT_DLC0, 20);               // recovered

    for (size_t chunk = 1; chunk <= n; chunk++) {
        sb_link_rec_parser_t p;
        collected_t c = {0};
        sb_link_rec_parser_init(&p);
        feed_chunks(&p, s, n, chunk, &c);
        CHECK(c.nc == 2 && c.nu == 2);
        CHECK(c.nc >= 1 && c.can[0].id == 0x123u);
        CHECK(c.nc >= 2 && c.can[1].id == 0x1ABCDEF0u && c.can[1].dropped);
        CHECK(c.nu >= 2 && c.uart[0].chan == 2 && c.uart[1].chan == 1 && c.uart[1].data == 'K');
        CHECK(p.stats.resyncs == 1);                      // only the corrupt record broke lock
        CHECK(p.stats.skipped_bytes == sizeof(junk) + 8u);
        CHECK(p.fill == 0);
    }

    // Reset drops a partial record (link resync): the tail is not glued onto new data.
    sb_link_rec_parser_t p;
    collected_t c = {0};
    sb_link_rec_parser_init(&p);
    feed_chunks(&p, REC_CAN_STD, 12, 12, &c);
    CHECK(p.fill == 12);
    sb_link_rec_parser_reset(&p);
    feed_chunks(&p, REC_UART_1K, 8, 8, &c);
    CHECK(c.nc == 0 && c.nu == 1 && p.fill == 0);
}

// ---------------------------------------------------------------------------
// Battery SB frame
// ---------------------------------------------------------------------------

static void test_battery_frame(void)
{
    const sbb_battery_report_t r = {
        .uptime_ms = 0x00012345u, .vbat_mv = 3712u, .current_ma = -250, .soc_pct = 57u,
        .rm_mah = 640u, .fcc_mah = 1150u, .gauge_flags = 0x0189u, .state = SBB_BATT_STATE_NORMAL,
    };
    static const uint8_t exp[] = {
        0x53, 0x42, 0x01, 0x00, 0x02, 0x00, 0x15, 0x00,   // seq 2, tlv_len 21
        0x01, 0x01, 0x10,                                 // Transport = System
        0xB0, 0x10,                                       // Battery Status, 16 bytes
        0x45, 0x23, 0x01, 0x00,                           // uptime_ms
        0x80, 0x0E,                                       // 3712 mV
        0x06, 0xFF,                                       // -250 mA
        0x39,                                             // 57 %
        0x80, 0x02,                                       // 640 mAh
        0x7E, 0x04,                                       // 1150 mAh
        0x89, 0x01,                                       // flags
        0x00,                                             // state normal
    };
    uint8_t out[64];
    size_t len = sb_battery_encode_frame(out, sizeof(out), 2, &r);
    check_bytes("battery frame", out, len, exp, sizeof(exp));
    CHECK(SB_BATTERY_FRAME_LEN == 29);

    // Final SOCF frame with an unreadable gauge field set.
    sbb_battery_report_t f = r;
    f.state = SBB_BATT_STATE_SOCF_SHUTDOWN;
    f.current_ma = SBB_REPORT_NA_I16;
    len = sb_battery_encode_frame(out, sizeof(out), 0xFFFF, &f);
    CHECK(len == 29 && out[4] == 0xFF && out[5] == 0xFF && out[19] == 0xFF && out[20] == 0x7F && out[28] == 0x02);
    CHECK(sb_battery_encode_frame(out, 28, 0, &r) == 0);
}

// ---------------------------------------------------------------------------
// Optional: FPGA testbench vectors (fpga_bringup/can_frame_link_board/frames_vectors.txt).
// Lines "P <hex bytes>" are link payload; lines "C <hex 20 bytes>" / "U <hex 8 bytes>" are
// the records the testbench pushed, in order. Every expected record must come out of the
// demux in order. Unknown line types are ignored.
// ---------------------------------------------------------------------------

static size_t parse_hex(const char *line, uint8_t *out, size_t cap)
{
    size_t n = 0;
    unsigned v;
    int used;
    while (n < cap && sscanf(line, "%2x%n", &v, &used) == 1) {
        out[n++] = (uint8_t)v;
        line += used;
        while (*line == ' ') line++;
    }
    return n;
}

static int replay_vectors(const char *path)
{
    FILE *f = fopen(path, "r");
    char *line = NULL;
    size_t cap = 0;
    static uint8_t buf[8192];
    static sb_can_record_t exp_c[4096];
    static sb_uart_record_t exp_u[4096];
    size_t nec = 0, neu = 0, gotc = 0, gotu = 0, mism = 0;
    sb_link_rec_parser_t p;

    if (f == NULL) {
        printf("vectors: %s not found, skipped\n", path);
        return 0;
    }
    sb_link_rec_parser_init(&p);
    while (getline(&line, &cap, f) > 0) {
        if (line[0] == 'C' && nec < 4096) {
            uint8_t r[20];
            if (parse_hex(line + 2, r, 20) == 20 && sb_can_rec_decode(r, &exp_c[nec])) nec++;
        } else if (line[0] == 'U' && neu < 4096) {
            uint8_t r[8];
            if (parse_hex(line + 2, r, 8) == 8 && sb_uart_rec_decode(r, &exp_u[neu])) neu++;
        } else if (line[0] == 'P') {
            const size_t n = parse_hex(line + 2, buf, sizeof(buf));
            sb_can_record_t cq[512];
            sb_uart_record_t uq[1100];
            sb_link_rec_out_t out = { .can = cq, .can_cap = 512, .uart = uq, .uart_cap = 1100 };
            (void)sb_link_rec_feed(&p, buf, n, &out);
            for (size_t i = 0; i < out.can_n; i++, gotc++) {
                if (gotc >= nec || cq[i].id != exp_c[gotc].id || cq[i].timestamp != exp_c[gotc].timestamp) mism++;
            }
            for (size_t i = 0; i < out.uart_n; i++, gotu++) {
                if (gotu >= neu || uq[i].data != exp_u[gotu].data || uq[i].timestamp != exp_u[gotu].timestamp) mism++;
            }
        }
    }
    free(line);
    fclose(f);
    printf("vectors: %zu CAN + %zu UART expected, %zu + %zu decoded, %zu mismatches, %u resyncs\n",
           nec, neu, gotc, gotu, mism, (unsigned)p.stats.resyncs);
    if (nec + neu == 0) {
        printf("vectors: %s has no C/U record lines - wrong format?\n", path);
        return 1;
    }
    return (mism == 0 && gotc == nec && gotu == neu) ? 0 : 1;
}

int main(int argc, char **argv)
{
    test_decode();
    test_can_encode_std();
    test_can_encode_ext_dlc0_dropped();
    test_can_encode_rtr_and_dlc15();
    test_can_packing();
    test_uart_interleaved();
    test_uart_framing_break_dropped();
    test_uart_gap_and_full();
    test_demux_mixed();
    test_demux_misaligned_resync();
    test_battery_frame();
    if (argc > 1) {
        fails += replay_vectors(argv[1]);
    }
    if (fails != 0) {
        printf("%d FAILURE(S)\n", fails);
        return 1;
    }
    printf("PASS: CAN/UART record demux + resync, CAN TLV frames (std/ext/DLC0/RTR/DLC15/dropped/overflow/packing), "
           "UART runs (interleaved/framing/break/dropped/gap/full/255 cap), battery frame\n");
    return 0;
}
