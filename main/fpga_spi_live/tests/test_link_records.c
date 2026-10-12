// Host tests for signalbench_link_records.c (CAN/UART/counter record demux and the
// CAN, UART and DIO SB frame encoders) and signalbench_battery_frame.c (0xB0 + 0xB2).
//
// Expected bytes are written out by hand from CONTRACT.md sections 1, 2, 4, 5, 7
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
#include <unistd.h>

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
// UART chan 3 (probe P1.9, section 7.1), data 'P', ts 10000 us (0x00002710).
static const uint8_t REC_UART_3P[8] = { 0xC5, 0xC0, 0x50, 0x00, 0x00, 0x27, 0x10, 0x5A };
// Counter record (section 7.1): level 1, dropped, rise 1000 (0x3E8), ts 100,000,000 us
// (0x05F5E100), glitch 3.
static const uint8_t REC_CTR[12] = { 0xE7, 0x88, 0x00, 0x00, 0x03, 0xE8, 0x05, 0xF5, 0xE1, 0x00, 0x03, 0x7E };
// Counter record: level 0, not dropped, rise 0xFFFFFFFF (wrap edge), ts 0x12345678, glitch 255.
static const uint8_t REC_CTR_SAT[12] = { 0xE7, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x12, 0x34, 0x56, 0x78, 0xFF, 0x7E };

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
    CHECK(sb_uart_rec_decode(REC_UART_3P, &u));
    CHECK(u.chan == 3u && u.data == 'P' && !u.framing_err && !u.brk && !u.dropped && u.timestamp == 10000u);

    sb_ctr_record_t k;
    CHECK(sb_ctr_rec_decode(REC_CTR, &k));
    CHECK(k.level && k.dropped && k.rise == 1000u && k.timestamp == 100000000u && k.glitch == 3u);
    CHECK(sb_ctr_rec_decode(REC_CTR_SAT, &k));
    CHECK(!k.level && !k.dropped && k.rise == 0xFFFFFFFFu && k.timestamp == 0x12345678u && k.glitch == 255u);
    uint8_t bad_ctr[12];
    memcpy(bad_ctr, REC_CTR, 12);
    bad_ctr[11] = 0x7F;
    CHECK(!sb_ctr_rec_decode(bad_ctr, &k));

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

static const uint32_t BAUD[SB_UART_CHANNELS] = { 115200u, 9600u, 115200u, 115200u };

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

static void test_uart_channel3(void)
{
    // Probe UART P1.9 (section 7.2): 0x52 = 3, 0x50 = 115200. "PB" at 115200 (87 us apart),
    // then a ch0 byte: two runs.
    const sb_uart_record_t recs[] = { ur(3, 'P', 10000), ur(3, 'B', 10087), ur(0, 'x', 10100) };
    uint8_t out[244];
    size_t packed = 0;
    static const uint8_t exp[] = {
        0x53, 0x42, 0x01, 0x00, 0x03, 0x00, 0x28, 0x00,   // seq 3, tlv_len 40
        0x01, 0x01, 0x04,
        0x52, 0x01, 0x03,                                 // channel 3 = probe P1.9
        0x50, 0x04, 0x00, 0xC2, 0x01, 0x00,               // 115200
        0x54, 0x04, 0x10, 0x27, 0x00, 0x00,               // ts 10000
        0x51, 0x02, 'P', 'B',
        0x52, 0x01, 0x00, 0x50, 0x04, 0x00, 0xC2, 0x01, 0x00, 0x54, 0x04, 0x74, 0x27, 0x00, 0x00,
        0x51, 0x01, 'x',
    };
    const size_t len = sb_uart_encode_frame(out, sizeof(out), 3, BAUD, recs, 3, 0, &packed);
    check_bytes("UART channel 3", out, len, exp, sizeof(exp));
    CHECK(packed == 3);
}

// ---------------------------------------------------------------------------
// DIO (edge counter) SB frame encoder, section 7.2
// ---------------------------------------------------------------------------

static void test_ctr_encode(void)
{
    sb_ctr_record_t k[2];
    uint8_t out[244];
    size_t packed = 0;

    assert(sb_ctr_rec_decode(REC_CTR, &k[0]));
    assert(sb_ctr_rec_decode(REC_CTR_SAT, &k[1]));

    static const uint8_t exp_one[] = {
        0x53, 0x42, 0x01, 0x02, 0x09, 0x00, 0x12, 0x00,   // flags dropped (record), seq 9, tlv_len 18
        0x01, 0x01, 0x02,                                 // Transport = DIO
        0x30, 0x01, 0x02,                                 // Channel Mask = PROBE2
        0x33, 0x0A,
        0xE8, 0x03, 0x00, 0x00,                           // rise 1000 LE
        0x00, 0xE1, 0xF5, 0x05,                           // ts 100,000,000 us LE
        0x03,                                             // glitch 3
        0x03,                                             // flags: level | record dropped
    };
    size_t len = sb_ctr_encode_frame(out, sizeof(out), 9, k, 1, false, &packed);
    check_bytes("DIO counter, one record", out, len, exp_one, sizeof(exp_one));
    CHECK(packed == 1);

    // Two records in one frame (receivers must handle repeats), link dropped -> bit2 on both.
    static const uint8_t exp_two[] = {
        0x53, 0x42, 0x01, 0x02, 0x0A, 0x00, 0x1E, 0x00,   // tlv_len 30
        0x01, 0x01, 0x02,
        0x30, 0x01, 0x02,
        0x33, 0x0A, 0xE8, 0x03, 0x00, 0x00, 0x00, 0xE1, 0xF5, 0x05, 0x03, 0x07,
        0x33, 0x0A, 0xFF, 0xFF, 0xFF, 0xFF, 0x78, 0x56, 0x34, 0x12, 0xFF, 0x04,
    };
    len = sb_ctr_encode_frame(out, sizeof(out), 10, k, 2, true, &packed);
    check_bytes("DIO counter, two records + link dropped", out, len, exp_two, sizeof(exp_two));
    CHECK(packed == 2);

    // Clean record, no drops: header flags 0.
    len = sb_ctr_encode_frame(out, sizeof(out), 0, &k[1], 1, false, &packed);
    CHECK(len == SB_CTR_FRAME_MIN_LEN && out[3] == 0x00 && out[25] == 0x00);
    // Packing limit: room for exactly one group.
    len = sb_ctr_encode_frame(out, SB_CTR_FRAME_MIN_LEN + SB_CTR_GROUP_LEN - 1u, 0, k, 2, false, &packed);
    CHECK(len == SB_CTR_FRAME_MIN_LEN && packed == 1);
    CHECK(sb_ctr_encode_frame(out, SB_CTR_FRAME_MIN_LEN - 1u, 0, k, 2, false, &packed) == 0 && packed == 0);
    CHECK(sb_ctr_encode_frame(out, sizeof(out), 0, k, 0, false, &packed) == 0 && packed == 0);
    CHECK(SB_CTR_FRAME_MIN_LEN == 26u);
}

// ---------------------------------------------------------------------------
// Demux parser
// ---------------------------------------------------------------------------

typedef struct {
    sb_can_record_t can[64];
    sb_uart_record_t uart[64];
    sb_ctr_record_t ctr[64];
    size_t nc, nu, nk;
} collected_t;

static void feed_chunks(sb_link_rec_parser_t *p, const uint8_t *s, size_t len, size_t chunk, collected_t *c)
{
    sb_can_record_t cq[SB_CAN_REC_LEN];
    sb_uart_record_t uq[SB_CAN_REC_LEN];
    sb_ctr_record_t kq[SB_CAN_REC_LEN];
    size_t off = 0;

    while (off < len) {
        const size_t n = (len - off < chunk) ? (len - off) : chunk;
        sb_link_rec_out_t out = { .can = cq, .can_cap = 4, .uart = uq, .uart_cap = 8, .ctr = kq, .ctr_cap = 8 };
        const size_t used = sb_link_rec_feed(p, &s[off], n, &out);
        assert(used == n);
        for (size_t i = 0; i < out.can_n; i++) c->can[c->nc++] = cq[i];
        for (size_t i = 0; i < out.uart_n; i++) c->uart[c->nu++] = uq[i];
        for (size_t i = 0; i < out.ctr_n; i++) c->ctr[c->nk++] = kq[i];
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

// All three record types interleaved, including UART channel 3 and back-to-back
// counter records, at every chunk size; and the parser's own counts.
static void test_demux_with_counter(void)
{
    uint8_t s[256];
    size_t n = 0;

    n = append(s, n, REC_CTR, 12);
    n = append(s, n, REC_UART_3P, 8);
    n = append(s, n, REC_CAN_STD, 20);
    n = append(s, n, REC_CTR_SAT, 12);
    n = append(s, n, REC_CTR, 12);
    n = append(s, n, REC_UART_3P, 8);
    n = append(s, n, REC_UART_1K, 8);
    n = append(s, n, REC_CTR_SAT, 12);

    for (size_t chunk = 1; chunk <= n; chunk++) {
        sb_link_rec_parser_t p;
        collected_t c = {0};
        sb_link_rec_parser_init(&p);
        feed_chunks(&p, s, n, chunk, &c);
        CHECK(c.nc == 1 && c.nu == 3 && c.nk == 4);
        CHECK(c.nk == 4 && c.ctr[0].rise == 1000u && c.ctr[1].rise == 0xFFFFFFFFu &&
              c.ctr[2].dropped && c.ctr[3].glitch == 255u);
        CHECK(c.nu == 3 && c.uart[0].chan == 3 && c.uart[1].chan == 3 && c.uart[2].chan == 1);
        CHECK(p.stats.ctr_records == 4 && p.stats.uart_records == 3 && p.stats.can_records == 1);
        CHECK(p.stats.resyncs == 0 && p.stats.skipped_bytes == 0 && p.fill == 0);
    }

    // Resync: a false 0xE7 (no 0x7E at +11) in junk, and a counter record with a
    // corrupt end marker, are skipped; everything after them is recovered.
    uint8_t bad_ctr[12];
    memcpy(bad_ctr, REC_CTR, 12);
    bad_ctr[11] = 0x00;
    static const uint8_t junk[] = { 0x11, 0xE7, 0x22, 0x33 };
    n = 0;
    n = append(s, n, junk, sizeof(junk));
    n = append(s, n, REC_CTR_SAT, 12);                    // recovered
    n = append(s, n, bad_ctr, 12);                        // lost -> resync
    n = append(s, n, REC_UART_3P, 8);                     // recovered
    n = append(s, n, REC_CTR, 12);                        // recovered (locked)

    for (size_t chunk = 1; chunk <= n; chunk++) {
        sb_link_rec_parser_t p;
        collected_t c = {0};
        sb_link_rec_parser_init(&p);
        feed_chunks(&p, s, n, chunk, &c);
        CHECK(c.nk == 2 && c.nu == 1 && c.nc == 0);
        CHECK(c.nk == 2 && c.ctr[0].rise == 0xFFFFFFFFu && c.ctr[1].rise == 1000u);
        CHECK(c.nu == 1 && c.uart[0].chan == 3 && c.uart[0].data == 'P');
        CHECK(p.stats.resyncs == 1);
        CHECK(p.stats.skipped_bytes == sizeof(junk) + 12u);
        CHECK(p.fill == 0);
    }

    // A queue too small for the worst case stops the feed early instead of overrunning.
    {
        sb_link_rec_parser_t p;
        sb_can_record_t cq[4];
        sb_uart_record_t uq[8];
        sb_ctr_record_t kq[1];
        sb_link_rec_out_t out = { .can = cq, .can_cap = 4, .uart = uq, .uart_cap = 8, .ctr = kq, .ctr_cap = 1 };
        sb_link_rec_parser_init(&p);
        CHECK(sb_link_rec_feed(&p, REC_CTR, 12, &out) == 0 && out.ctr_n == 0);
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

    // 0xB0 + 0xB2 Link Stats (section 7.2): six u32 LE, 0xFFFFFFFF = no such counter.
    const sb_link_stats_t ls = {
        .spi_transactions = 0x01020304u, .link_frames_ok = 0x00010000u, .link_errors = 7u,
        .fpga_records_dropped = 0u, .ble_frames_sent = 0x0000ABCDu, .ble_failures_or_drops = SB_LINK_STATS_NA,
    };
    static const uint8_t exp_ls[] = {
        0x53, 0x42, 0x01, 0x00, 0x03, 0x00, 0x2F, 0x00,   // seq 3, tlv_len 47
        0x01, 0x01, 0x10,
        0xB0, 0x10,
        0x45, 0x23, 0x01, 0x00, 0x80, 0x0E, 0x06, 0xFF, 0x39, 0x80, 0x02, 0x7E, 0x04, 0x89, 0x01, 0x02,
        0xB2, 0x18,                                       // Link Stats, 24 bytes
        0x04, 0x03, 0x02, 0x01,                           // spi_transactions
        0x00, 0x00, 0x01, 0x00,                           // link_frames_ok
        0x07, 0x00, 0x00, 0x00,                           // link_errors
        0x00, 0x00, 0x00, 0x00,                           // fpga_records_dropped
        0xCD, 0xAB, 0x00, 0x00,                           // ble_frames_sent
        0xFF, 0xFF, 0xFF, 0xFF,                           // ble_failures_or_drops: n/a
    };
    sbb_battery_report_t s2 = r;
    s2.state = SBB_BATT_STATE_SOCF_SHUTDOWN;              // the final frame carries 0xB2 too
    len = sb_battery_encode_frame_ex(out, sizeof(out), 3, &s2, &ls);
    check_bytes("battery + link stats", out, len, exp_ls, sizeof(exp_ls));
    CHECK(SB_BATTERY_LINK_FRAME_LEN == 55);
    CHECK(sb_battery_encode_frame_ex(out, 54, 3, &s2, &ls) == 0);
    CHECK(sb_battery_encode_frame_ex(out, 29, 3, &s2, NULL) == 29);
}

// ---------------------------------------------------------------------------
// Optional: FPGA testbench vectors (fpga_bringup/can_frame_link_board/frames_vectors_esp.txt).
// Lines "P <hex bytes>" are link payload; lines "C <hex 20 bytes>" / "U <hex 8 bytes>" /
// "E <hex 12 bytes>" (edge-counter record) are the records the testbench pushed, in order.
// Every expected record must come out of the demux in order, per type. Unknown line types
// are ignored. The replay FAILS on a file with no record lines, no payload lines, or zero
// records decoded (a format mismatch must never pass by comparing nothing).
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
    static sb_uart_record_t exp_u[16384];
    static sb_ctr_record_t exp_k[4096];
    size_t nec = 0, neu = 0, nek = 0, gotc = 0, gotu = 0, gotk = 0, mism = 0, np = 0, bad_lines = 0;
    size_t uart_ch[SB_UART_CHANNELS] = {0};
    sb_link_rec_parser_t p;

    if (f == NULL) {
        printf("vectors: FAIL - %s not found\n", path);
        return 1;
    }
    sb_link_rec_parser_init(&p);
    while (getline(&line, &cap, f) > 0) {
        if (line[0] == 'C') {
            uint8_t r[20];
            if (nec < 4096 && parse_hex(line + 2, r, 20) == 20 && sb_can_rec_decode(r, &exp_c[nec])) nec++;
            else bad_lines++;
        } else if (line[0] == 'U') {
            uint8_t r[8];
            if (neu < 16384 && parse_hex(line + 2, r, 8) == 8 && sb_uart_rec_decode(r, &exp_u[neu])) neu++;
            else bad_lines++;
        } else if (line[0] == 'E') {
            uint8_t r[12];
            if (nek < 4096 && parse_hex(line + 2, r, 12) == 12 && sb_ctr_rec_decode(r, &exp_k[nek])) nek++;
            else bad_lines++;
        } else if (line[0] == 'P') {
            const size_t n = parse_hex(line + 2, buf, sizeof(buf));
            static sb_can_record_t cq[512];
            static sb_uart_record_t uq[1100];
            static sb_ctr_record_t kq[700];
            sb_link_rec_out_t out = { .can = cq, .can_cap = 512, .uart = uq, .uart_cap = 1100,
                                      .ctr = kq, .ctr_cap = 700 };
            np++;
            if (sb_link_rec_feed(&p, buf, n, &out) != n) mism++;
            for (size_t i = 0; i < out.can_n; i++, gotc++) {
                if (gotc >= nec || cq[i].id != exp_c[gotc].id || cq[i].timestamp != exp_c[gotc].timestamp) mism++;
            }
            for (size_t i = 0; i < out.uart_n; i++, gotu++) {
                if (gotu >= neu || uq[i].chan != exp_u[gotu].chan || uq[i].data != exp_u[gotu].data ||
                    uq[i].timestamp != exp_u[gotu].timestamp) mism++;
                if (uq[i].chan < SB_UART_CHANNELS) uart_ch[uq[i].chan]++;
            }
            for (size_t i = 0; i < out.ctr_n; i++, gotk++) {
                if (gotk >= nek || kq[i].rise != exp_k[gotk].rise || kq[i].timestamp != exp_k[gotk].timestamp ||
                    kq[i].glitch != exp_k[gotk].glitch || kq[i].level != exp_k[gotk].level) mism++;
            }
        }
    }
    free(line);
    fclose(f);
    printf("vectors: %s\n", path);
    printf("vectors: %zu P lines; expected CAN %zu, UART %zu, counter %zu; decoded %zu + %zu + %zu "
           "(UART ch0/1/2/3 = %zu/%zu/%zu/%zu); %zu mismatches, %zu bad record lines, %u resyncs\n",
           np, nec, neu, nek, gotc, gotu, gotk, uart_ch[0], uart_ch[1], uart_ch[2], uart_ch[3],
           mism, bad_lines, (unsigned)p.stats.resyncs);
    if (nec + neu + nek == 0 || np == 0 || gotc + gotu + gotk == 0) {
        printf("vectors: FAIL - zero records/payload (no C/U/E or P lines, or nothing decoded): wrong format?\n");
        return 1;
    }
    return (mism == 0 && bad_lines == 0 && gotc == nec && gotu == neu && gotk == nek) ? 0 : 1;
}

// The replay gate must not pass on nothing: an empty / comment-only file, a file with
// records but no payload, and a missing file all fail.
static void test_replay_gate_fails_closed(void)
{
    char path[] = "/tmp/sb_vec_gate_XXXXXX";
    const int fd = mkstemp(path);
    FILE *f;

    assert(fd >= 0);
    f = fdopen(fd, "w");
    assert(f != NULL);
    fputs("# comment only\n", f);
    fclose(f);
    CHECK(replay_vectors(path) == 1);

    f = fopen(path, "w");
    assert(f != NULL);
    fputs("E e7 00 00 00 00 01 00 00 00 64 00 7e\n", f);   // record, but no P line
    fclose(f);
    CHECK(replay_vectors(path) == 1);

    f = fopen(path, "w");
    assert(f != NULL);
    fputs("E e7 80 00 00 00 01 00 00 00 64 00 7e\nP e7 80 00 00 00 01 00 00 00 64 00 7e\n", f);
    fclose(f);
    CHECK(replay_vectors(path) == 0);                       // and a good one passes

    (void)remove(path);
    CHECK(replay_vectors(path) == 1);                       // missing file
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
    test_uart_channel3();
    test_ctr_encode();
    test_demux_mixed();
    test_demux_with_counter();
    test_demux_misaligned_resync();
    test_battery_frame();
    test_replay_gate_fails_closed();
    if (argc > 1) {
        fails += replay_vectors(argv[1]);
    }
    if (fails != 0) {
        printf("%d FAILURE(S)\n", fails);
        return 1;
    }
    printf("PASS: CAN/UART/counter record demux + resync, CAN TLV frames (std/ext/DLC0/RTR/DLC15/dropped/overflow/packing), "
           "UART runs (interleaved/framing/break/dropped/gap/full/255 cap/channel 3), DIO edge-counter frames (0x30/0x33), "
           "battery frame (0xB0, 0xB0+0xB2)\n");
    return 0;
}
