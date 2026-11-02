// Host tests for the protocol v3 record path (docs/PROTOCOL_V3_CONTRACT.md sections 2, 4):
//   signalbench_link_records.c  record table, parser (dispatch by start byte), CAN / UART /
//                               DIO-8 / counter encoders
//   signalbench_seg_encoder.c   I2C and SPI segment assembly
//   signalbench_rec_pipeline.c  queues, send order, Overflow, filter, refusal, idle flush
//   signalbench_wire_format.h   seven-byte header, seq stamping rule
//   signalbench_battery_frame.c retired test-only helper (seven-byte header)
//
// Expected bytes are written out by hand from the contract, not produced by the code
// under test. Optional arguments: record vector files (see replay_vectors()).

#define _POSIX_C_SOURCE 200809L   // getline

#include "signalbench_link_records.h"
#include "signalbench_seg_encoder.h"
#include "signalbench_rec_pipeline.h"
#include "signalbench_battery_frame.h"
#include "v3_decode.h"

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

// Every notification an encoder produces must also satisfy the independent decoder.
static void check_decodes(const uint8_t *p, size_t len)
{
    char why[160] = "";
    if (!v3_decode(p, len, NULL, NULL, why, sizeof(why))) {
        printf("FAIL decoder rejects encoder output: %s\n", why);
        fails++;
    }
}

// ---------------------------------------------------------------------------
// Raw records exactly as they appear on the link (contract section 2)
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
// UART chan 1, data 'K', ts 3000 us.
static const uint8_t REC_UART_1K[8] = { 0xC5, 0x40, 0x4B, 0x00, 0x00, 0x0B, 0xB8, 0x5A };
// UART chan 2, framing error, data 0x7F, ts 1,000,000 us.
static const uint8_t REC_UART_2FERR[8] = { 0xC5, 0xA0, 0x7F, 0x00, 0x0F, 0x42, 0x40, 0x5A };
// UART chan 3 (probe, mode 0), data 'P', ts 10000 us.
static const uint8_t REC_UART_3P[8] = { 0xC5, 0xC0, 0x50, 0x00, 0x00, 0x27, 0x10, 0x5A };
// Counter: level 1, dropped, rise 1000, ts 100,000,000 us, glitch 3.
static const uint8_t REC_CTR[12] = { 0xE7, 0x88, 0x00, 0x00, 0x03, 0xE8, 0x05, 0xF5, 0xE1, 0x00, 0x03, 0x7E };
// Counter: level 0, rise 0xFFFFFFFF, ts 0x12345678, glitch 255.
static const uint8_t REC_CTR_SAT[12] = { 0xE7, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x12, 0x34, 0x56, 0x78, 0xFF, 0x7E };
// I2C: START, address 0xA0 (0x50 W), ACK, ts 2,000,000 us (0x001E8480).
static const uint8_t REC_I2C_ADDR[8] = { 0x1C, 0x94, 0xA0, 0x00, 0x1E, 0x84, 0x80, 0xC1 };
// I2C: data 0x30, NACK, STOP, ts 2,000,270 us.
static const uint8_t REC_I2C_STOP[8] = { 0x1C, 0x30, 0x30, 0x00, 0x1E, 0x85, 0x8E, 0xC1 };
// SPI: cs_start, MOSI 0x9F, MISO 0xFF, ts 3,000,000 us (0x002DC6C0), 8 bits.
static const uint8_t REC_SPI_FIRST[10] = { 0x5B, 0x90, 0x9F, 0xFF, 0x00, 0x2D, 0xC6, 0xC0, 0x08, 0xB5 };
// SPI: partial | data_valid | cs_end, MOSI 0xA0, MISO 0x40, 3 bits.
static const uint8_t REC_SPI_PART[10] = { 0x5B, 0x70, 0xA0, 0x40, 0x00, 0x2D, 0xC6, 0xC8, 0x03, 0xB5 };
// DIO-8: heartbeat, levels 0x00, ts 4,000,000 us (0x003D0900).
static const uint8_t REC_DIO_HB[10] = { 0xD1, 0x01, 0x00, 0x00, 0x00, 0x3D, 0x09, 0x00, 0x00, 0x1D };
// DIO-8: dropped, levels 0xFF, changed 0x7E, ts 4,009,000 us (0x003D2C28).
static const uint8_t REC_DIO_DROP[10] = { 0xD1, 0x08, 0xFF, 0x7E, 0x00, 0x3D, 0x2C, 0x28, 0x00, 0x1D };

static sb_can_record_t can_rec(const uint8_t *raw)
{
    sb_can_record_t r;
    assert(sb_can_rec_decode(raw, &r));
    return r;
}

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static sb_i2c_record_t i2c(uint8_t flags, uint8_t data, uint32_t ts)
{
    return (sb_i2c_record_t){.flags = flags, .data = data, .timestamp = ts};
}

static sb_spi_record_t spi(uint8_t flags, uint8_t mosi, uint8_t miso, uint32_t ts, uint8_t nbits)
{
    return (sb_spi_record_t){.flags = flags, .mosi = mosi, .miso = miso, .timestamp = ts, .nbits = nbits};
}

// ---------------------------------------------------------------------------
// Record table and decoders
// ---------------------------------------------------------------------------

static void test_decode(void)
{
    sb_can_record_t c;
    sb_uart_record_t u;
    sb_ctr_record_t k;
    sb_i2c_record_t i;
    sb_spi_record_t s;
    sb_dio_record_t d;

    // Table: explicit start -> length and end for every type, nothing else is a start byte.
    static const uint8_t starts[6] = {0xAA, 0xC5, 0xE7, 0x1C, 0x5B, 0xD1};
    static const uint8_t lens[6] = {20, 8, 12, 8, 10, 10};
    static const uint8_t ends[6] = {0x55, 0x5A, 0x7E, 0xC1, 0xB5, 0x1D};
    unsigned n_starts = 0;
    for (unsigned b = 0; b < 256u; b++) {
        if (sb_link_rec_len_for((uint8_t)b) != 0u) n_starts++;
    }
    CHECK(n_starts == 6u);
    for (unsigned j = 0; j < 6u; j++) {
        CHECK(sb_link_rec_len_for(starts[j]) == lens[j] && sb_link_rec_end_for(starts[j]) == ends[j]);
    }
    CHECK(sb_link_rec_end_for(0x00) == 0u && sb_link_rec_end_for(0x55) == 0u);   // no default-branch trap

    CHECK(sb_can_rec_decode(REC_CAN_STD, &c));
    CHECK(c.id == 0x123u && c.dlc == 8u && c.flags == 0x18u && !c.dropped && c.timestamp == 0x00012345u);
    CHECK(sb_can_rec_decode(REC_CAN_EXT_DLC0, &c));
    CHECK(c.id == 0x1ABCDEF0u && c.dlc == 0u && c.dropped && c.timestamp == 0xDEADBEEFu);

    CHECK(sb_uart_rec_decode(REC_UART_1K, &u));
    CHECK(u.chan == 1u && u.data == 'K' && !u.framing_err && !u.brk && !u.dropped && u.timestamp == 3000u);
    CHECK(sb_uart_rec_decode(REC_UART_2FERR, &u));
    CHECK(u.chan == 2u && u.framing_err && u.timestamp == 1000000u);

    CHECK(sb_ctr_rec_decode(REC_CTR, &k));
    CHECK(k.level && k.dropped && k.rise == 1000u && k.timestamp == 100000000u && k.glitch == 3u);

    CHECK(sb_i2c_rec_decode(REC_I2C_ADDR, &i));
    CHECK(i.flags == 0x94u && i.data == 0xA0u && i.timestamp == 2000000u);
    CHECK(sb_spi_rec_decode(REC_SPI_PART, &s));
    CHECK(s.flags == 0x70u && s.mosi == 0xA0u && s.miso == 0x40u && s.nbits == 3u && s.timestamp == 3000008u);
    CHECK(sb_dio_rec_decode(REC_DIO_DROP, &d));
    CHECK(d.flags == 0x08u && d.levels == 0xFFu && d.changed == 0x7Eu && d.timestamp == 4009000u);

    // Each decoder checks its own markers: same length, other type's markers -> false.
    CHECK(!sb_dio_rec_decode(REC_SPI_FIRST, &d) && !sb_spi_rec_decode(REC_DIO_HB, &s));
    CHECK(!sb_i2c_rec_decode(REC_UART_1K, &i) && !sb_uart_rec_decode(REC_I2C_ADDR, &u));
    uint8_t bad[20];
    memcpy(bad, REC_CAN_STD, 20); bad[19] = 0x54;
    CHECK(!sb_can_rec_decode(bad, &c));
    memcpy(bad, REC_I2C_ADDR, 8); bad[7] = 0xC2;
    CHECK(!sb_i2c_rec_decode(bad, &i));
}

// ---------------------------------------------------------------------------
// CAN / UART / DIO-8 / counter encoders
// ---------------------------------------------------------------------------

static void test_can_uart_encoders(void)
{
    uint8_t out[400];
    size_t packed = 0;
    sb_can_record_t recs[40];
    for (size_t i = 0; i < 40; i++) recs[i] = can_rec(REC_CAN_STD);

    // header: seq 0 0, battery unknown FF, FPGA 00, MCU 00, protocol 03, len 29
    // group (29): 40 04 id LE, 41 01 dlc, 42 08 data, 43 02 flags st, 44 04 ts LE
    const uint8_t can_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x03,29,
        0x40,4,0x23,1,0,0, 0x41,1,8,
        0x42,8,0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
        0x43,2,0x18,0, 0x44,4,0x45,0x23,1,0,
    };
    size_t len = sb_can_encode_frame(out, sizeof(out), recs, 1, 0, false, &packed);
    check_bytes("CAN group", out, len, can_expected, sizeof(can_expected));
    CHECK(packed == 1);
    // 244 cap: 7 + 8 x 29 = 239; a ninth group (268) does not fit.
    len = sb_can_encode_frame(out, sizeof(out), recs, 40, 0, false, &packed);
    CHECK(len == 239 && packed == 8 && out[6] == 232);
    for (size_t i = 0; i < packed; i++) CHECK(memcmp(out + 7 + 29*i, can_expected + 7, 29) == 0);
    check_decodes(out, len);
    // Minimum frame: header 7 + Overflow 4 + one worst-case group 29 = 40.
    CHECK(SB_CAN_FRAME_MIN_LEN == 40u);
    len = sb_can_encode_frame(out, SB_CAN_FRAME_MIN_LEN, recs, 40, 1, true, &packed);
    CHECK(len == 40 && packed == 1 && out[3] == 0x10 && out[4] == 0x40 && out[6] == 33);
    CHECK(out[7] == 0x03 && out[8] == 2 && out[9] == 1 && out[10] == 0);
    CHECK(out[7 + 4 + 22] == 0x02);   // status byte 1: link dropped
    CHECK(sb_can_encode_frame(out, 39, recs, 1, 0, false, &packed) == 0 && packed == 0);
    recs[0] = can_rec(REC_CAN_EXT_DLC0);
    len = sb_can_encode_frame(out, sizeof(out), recs, 1, 0, false, &packed);
    const uint8_t empty_dropped[] = {
        0x00,0x00,0xFF,0x10,0x40,0x03,19, 0x40,4,0xF0,0xDE,0xBC,0x1A, 0x41,1,0,
        0x43,2,0x98,1, 0x44,4,0xEF,0xBE,0xAD,0xDE,
    };
    check_bytes("CAN DLC zero, dropped", out, len, empty_dropped, sizeof(empty_dropped));
    recs[0] = can_rec(REC_CAN_STD);
    recs[0].flags = 0x1B; recs[0].dlc = 15;   // CRC/err flags + DLC 15 -> 8 bytes, capture error
    len = sb_can_encode_frame(out, sizeof(out), recs, 1, 0, false, &packed);
    CHECK(len == 36 && out[3] == 0x40 && out[6] == 29 && out[15] == 8);
    len = sb_can_encode_frame(out, sizeof(out), NULL, 0, 99, false, &packed);   // overflow only
    CHECK(len == 11 && packed == 0 && out[3] == 0x10 && out[4] == 0x40 && out[9] == 99);
    CHECK(sb_can_encode_frame(out, 244, NULL, 0, 0, false, &packed) == 0);
    CHECK(sb_can_encode_frame(out, 244, recs, 1, 0, false, NULL) == 0);

    static sb_uart_record_t uart[300];
    const uint32_t baud[SB_UART_CHANNELS] = {115200, 9600, 19200, 115200};
    for (size_t i = 0; i < 300; i++) {
        uart[i] = (sb_uart_record_t){.chan = 0, .data = (uint8_t)i, .timestamp = (uint32_t)(i * 87)};
    }
    // One run: 7 + 17 + n <= 244 -> n = 220. 51 at offset 7+3+6+6 = 22.
    len = sb_uart_encode_frame(out, sizeof(out), baud, uart, 300, 0, false, &packed);
    CHECK(len == 244 && packed == 220 && out[6] == 237);
    CHECK(out[7] == 0x52 && out[9] == 0 && out[10] == 0x50 && out[12] == 0x00 && out[13] == 0xC2 && out[14] == 0x01);
    CHECK(out[22] == 0x51 && out[23] == 220);
    for (size_t i = 0; i < packed; i++) CHECK(out[24 + i] == uart[i].data);
    len = sb_uart_encode_frame(out, sizeof(out), baud, uart + 220, 80, 0, false, &packed);
    CHECK(len == 104 && packed == 80 && out[24] == 220 && out[3] == 0 && out[4] == 0);
    len = sb_uart_encode_frame(out, sizeof(out), baud, uart + 220, 80, 0, true, &packed);   // link loss: header only
    CHECK(len == 104 && out[3] == 0x10 && out[4] == 0x40 && out[24] == 220);
    uart[0].chan = 3; uart[0].data = 'A'; uart[0].timestamp = 0; uart[0].framing_err = true; uart[0].dropped = true;
    len = sb_uart_encode_frame(out, sizeof(out), baud, uart, 1, 0, false, &packed);
    const uint8_t uart_expected[] = {
        0x00,0x00,0xFF,0x50,0x40,0x04,21, 0x52,1,3, 0x50,4,0x00,0xC2,0x01,0x00,
        0x54,4,0,0,0,0, 0x51,1,'A', 0x53,1,5,
    };
    check_bytes("UART channel, live baud, timestamp, data and errors", out, len, uart_expected, sizeof(uart_expected));
    check_decodes(out, len);
    // Live baud: the 0x50 value is whatever the caller passes (SET_BAUD confirmed).
    const uint32_t baud2[SB_UART_CHANNELS] = {115200, 9600, 19200, 57600};
    len = sb_uart_encode_frame(out, sizeof(out), baud2, uart, 1, 0, false, &packed);
    CHECK(len == 28 && out[12] == 0x00 && out[13] == 0xE1 && out[14] == 0x00 && out[15] == 0x00);
    CHECK(sb_uart_encode_frame(out, SB_UART_FRAME_MIN_LEN - 1u, baud, uart, 1, 0, false, &packed) == 0);
}

static void test_dio_encoders(void)
{
    uint8_t out[300];
    size_t packed = 0;
    sb_dio_record_t d[2];
    CHECK(sb_dio_rec_decode(REC_DIO_HB, &d[0]) && sb_dio_rec_decode(REC_DIO_DROP, &d[1]));

    // 03 02 <2 LE> first, then 30 07 flags levels changed ts LE32 per record.
    size_t len = sb_dio_encode_frame(out, sizeof(out), d, 2, 2, false, &packed);
    const uint8_t dio_expected[] = {
        0x00,0x00,0xFF,0x10,0x40,0x02,22,
        0x03,2,2,0,
        0x30,7,0x01,0x00,0x00,0x00,0x09,0x3D,0x00,
        0x30,7,0x02,0xFF,0x7E,0x28,0x2C,0x3D,0x00,
    };
    check_bytes("DIO-8 samples + overflow", out, len, dio_expected, sizeof(dio_expected));
    CHECK(packed == 2);
    check_decodes(out, len);
    len = sb_dio_encode_frame(out, sizeof(out), d, 1, 0, false, &packed);   // no loss: clean header
    CHECK(len == 16 && out[3] == 0 && out[4] == 0 && packed == 1);
    // 26 samples x 9 = 234 + 7 = 241 <= 244.
    static sb_dio_record_t many[40];
    for (size_t i = 0; i < 40; i++) many[i] = d[0];
    len = sb_dio_encode_frame(out, sizeof(out), many, 40, 0, false, &packed);
    CHECK(len == 241 && packed == 26);
    CHECK(sb_dio_encode_frame(out, SB_DIO_FRAME_MIN_LEN - 1u, d, 1, 0, false, &packed) == 0);

    sb_ctr_record_t k[2];
    CHECK(sb_ctr_rec_decode(REC_CTR, &k[0]) && sb_ctr_rec_decode(REC_CTR_SAT, &k[1]));
    // 31 0A flags glitch rise LE32 ts LE32, flags b0 level, b1 dropped.
    len = sb_ctr_encode_frame(out, sizeof(out), k, 2, 0, true, &packed);
    const uint8_t ctr_expected[] = {
        0x00,0x00,0xFF,0x10,0x40,0x02,24,
        0x31,10,0x03,0x03,0xE8,0x03,0x00,0x00,0x00,0xE1,0xF5,0x05,
        0x31,10,0x00,0xFF,0xFF,0xFF,0xFF,0xFF,0x78,0x56,0x34,0x12,
    };
    check_bytes("counter TLV 31", out, len, ctr_expected, sizeof(ctr_expected));
    CHECK(packed == 2);
    check_decodes(out, len);
    CHECK(sb_ctr_encode_frame(out, SB_CTR_FRAME_MIN_LEN - 1u, k, 1, 0, false, &packed) == 0);
}

// ---------------------------------------------------------------------------
// I2C segments
// ---------------------------------------------------------------------------

static void test_i2c_segments(void)
{
    uint8_t out[300];
    size_t packed = 0, len;
    static sb_seg_asm_t a;

    // Write 0x50: A0 10 20 30(NACK) STOP -> one group, status start|stop.
    sb_seg_init(&a, SB_SEG_I2C);
    const sb_i2c_record_t wr[] = {
        i2c(0x94, 0xA0, 2000000), i2c(0x14, 0x10, 2000090), i2c(0x14, 0x20, 2000180), i2c(0x30, 0x30, 2000270),
    };
    len = sb_i2c_encode_frame(out, sizeof(out), &a, wr, 4, 0, false, false, &packed);
    const uint8_t wr_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x00,20,
        0x14,4,0x80,0x84,0x1E,0x00, 0x10,1,0xA0, 0x11,3,0x10,0x20,0x30, 0x12,1,0x07, 0x13,1,0x05,
    };
    check_bytes("I2C write transaction", out, len, wr_expected, sizeof(wr_expected));
    CHECK(packed == 4 && sb_seg_pending(&a) == 0 && !a.active);
    check_decodes(out, len);

    // Register read: W A0 00, rSTART R A1 55 AA(NACK) STOP -> two groups (split at rSTART).
    const sb_i2c_record_t rd[] = {
        i2c(0x94, 0xA0, 2001000), i2c(0x14, 0x00, 2001090), i2c(0x54, 0xA1, 2001200),
        i2c(0x14, 0x55, 2001290), i2c(0x30, 0xAA, 2001380),
    };
    len = sb_i2c_encode_frame(out, sizeof(out), &a, rd, 5, 0, false, false, &packed);
    const uint8_t rd_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x00,37,
        0x14,4,0x68,0x88,0x1E,0x00, 0x10,1,0xA0, 0x11,1,0x00, 0x12,1,0x03, 0x13,1,0x01,
        0x14,4,0x30,0x89,0x1E,0x00, 0x10,1,0xA1, 0x11,2,0x55,0xAA, 0x12,1,0x03, 0x13,1,0x06,
    };
    check_bytes("I2C repeated START", out, len, rd_expected, sizeof(rd_expected));
    CHECK(packed == 5);

    // Address NACK then a STOP-only record (data_valid 0): one byte, no data TLV.
    const sb_i2c_record_t nk[] = { i2c(0x90, 0x90, 2002000), i2c(0x20, 0x00, 2002100) };
    len = sb_i2c_encode_frame(out, sizeof(out), &a, nk, 2, 0, false, false, &packed);
    const uint8_t nk_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x00,15,
        0x14,4,0x50,0x8C,0x1E,0x00, 0x10,1,0x90, 0x12,1,0x00, 0x13,1,0x05,
    };
    check_bytes("I2C NACK + STOP-only record", out, len, nk_expected, sizeof(nk_expected));

    // A lone STOP-only record: zero bytes -> 12 00, status stop.
    const sb_i2c_record_t so[] = { i2c(0x20, 0x00, 2002500) };
    len = sb_i2c_encode_frame(out, sizeof(out), &a, so, 1, 0, false, false, &packed);
    const uint8_t so_expected[] = { 0x00,0x00,0xFF,0x00,0x00,0x00,11, 0x14,4,0x44,0x8E,0x1E,0x00, 0x12,0, 0x13,1,0x04 };
    check_bytes("I2C STOP-only segment", out, len, so_expected, sizeof(so_expected));
    check_decodes(out, len);

    // Timeout with a partial byte (3 bits, MSB-aligned): status start|timeout|partial.
    const sb_i2c_record_t to[] = { i2c(0x94, 0xA0, 2003000), i2c(0x03, 0xA0, 2003500) };
    len = sb_i2c_encode_frame(out, sizeof(out), &a, to, 2, 0, false, false, &packed);
    const uint8_t to_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x00,18,
        0x14,4,0x38,0x90,0x1E,0x00, 0x10,1,0xA0, 0x11,1,0xA0, 0x12,1,0x01, 0x13,1,0x49,
    };
    check_bytes("I2C timeout + partial", out, len, to_expected, sizeof(to_expected));
    CHECK(!a.active);

    // Open at the end of the records: absorbed, nothing to send; the idle flush writes it
    // with cont_next, and the continuation carries cont_prev and no address TLV.
    const sb_i2c_record_t op[] = { i2c(0x94, 0xA0, 2004000), i2c(0x14, 0x01, 2004090) };
    len = sb_i2c_encode_frame(out, sizeof(out), &a, op, 2, 0, false, false, &packed);
    CHECK(len == 0 && packed == 2 && sb_seg_pending(&a) == 2 && a.active);
    len = sb_i2c_encode_frame(out, sizeof(out), &a, NULL, 0, 0, false, true, &packed);
    const uint8_t fl_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x00,18,
        0x14,4,0x20,0x94,0x1E,0x00, 0x10,1,0xA0, 0x11,1,0x01, 0x12,1,0x03, 0x13,1,0x11,
    };
    check_bytes("I2C idle flush (cont_next)", out, len, fl_expected, sizeof(fl_expected));
    CHECK(packed == 0 && sb_seg_pending(&a) == 0 && a.active && a.cont_prev);
    const sb_i2c_record_t ct[] = { i2c(0x14, 0x02, 2044000), i2c(0x30, 0x03, 2044090) };
    len = sb_i2c_encode_frame(out, sizeof(out), &a, ct, 2, 0, false, false, &packed);
    const uint8_t ct_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x00,16,
        0x14,4,0x60,0x30,0x1F,0x00, 0x11,2,0x02,0x03, 0x12,1,0x01, 0x13,1,0x84,
    };
    check_bytes("I2C continuation (cont_prev)", out, len, ct_expected, sizeof(ct_expected));
    CHECK(!a.active && !a.cont_prev);

    // A dropped record splits the segment before it (status dropped on the second group).
    const sb_i2c_record_t dr[] = {
        i2c(0x94, 0xA0, 2045000), i2c(0x14, 0x01, 2045090), i2c(0x1C, 0x03, 2045300), i2c(0x30, 0x04, 2045390),
    };
    len = sb_i2c_encode_frame(out, sizeof(out), &a, dr, 4, 0, false, false, &packed);
    const uint8_t dr_expected[] = {
        0x00,0x00,0xFF,0x10,0x40,0x00,34,
        0x14,4,0x48,0x34,0x1F,0x00, 0x10,1,0xA0, 0x11,1,0x01, 0x12,1,0x03, 0x13,1,0x01,
        0x14,4,0x74,0x35,0x1F,0x00, 0x11,2,0x03,0x04, 0x12,1,0x01, 0x13,1,0x24,
    };
    check_bytes("I2C dropped record splits", out, len, dr_expected, sizeof(dr_expected));

    // 230-byte write: group = 16 + nd + ceil((nd + 1) / 8) <= 237 -> nd = 196 in the
    // first notification (exactly 244 bytes, start|cont_next), 34 in the second
    // (cont_prev|stop, no address).
    static sb_i2c_record_t big[232];
    big[0] = i2c(0x94, 0xA0, 2100000);
    for (unsigned k = 0; k < 230; k++) {
        big[k + 1] = i2c(k == 229 ? 0x30 : 0x14, (uint8_t)k, 2100000u + 90u * (k + 1u));
    }
    len = sb_i2c_encode_frame(out, 244, &a, big, 231, 0, false, false, &packed);
    CHECK(len == 244 && packed == 197 && out[6] == 237);
    CHECK(out[7] == 0x14 && out[13] == 0x10 && out[15] == 0xA0 && out[16] == 0x11 && out[17] == 196);
    CHECK(out[18] == 0 && out[18 + 195] == 195);
    CHECK(out[214] == 0x12 && out[215] == 25 && out[216] == 0xFF && out[240] == 0x1F);   // 197 ACK bits
    CHECK(out[241] == 0x13 && out[242] == 1 && out[243] == 0x11);
    check_decodes(out, len);
    len = sb_i2c_encode_frame(out, 244, &a, big + 197, 34, 0, false, false, &packed);
    CHECK(len == 7 + 52 && packed == 34);
    const uint8_t ts_be[4] = {out[12], out[11], out[10], out[9]};   // TLV 14 value, LE -> BE
    CHECK(out[7] == 0x14 && be32(ts_be) == big[197].timestamp);
    CHECK(out[13] == 0x11 && out[14] == 34 && out[15] == 196 && out[48] == 229);
    CHECK(out[49] == 0x12 && out[50] == 5 && out[51] == 0xFF && out[55] == 0x01);        // 33 ACK + final NACK
    CHECK(out[56] == 0x13 && out[58] == 0x84);
    check_decodes(out, len);

    // A carried open segment that no longer fits (Overflow TLV now present) is split
    // at the largest prefix that fits, the rest continues with cont_prev.
    sb_seg_init(&a, SB_SEG_I2C);
    len = sb_i2c_encode_frame(out, 244, &a, big, 197, 0, false, false, &packed);
    CHECK(len == 0 && packed == 197 && sb_seg_pending(&a) == 197);   // fits without Overflow
    len = sb_i2c_encode_frame(out, 244, &a, NULL, 0, 7, false, true, &packed);
    CHECK(len == 244 && out[7] == 0x03 && out[9] == 7 && out[21] == 192 && out[243] == 0x11);   // addr + 192 data
    CHECK(sb_seg_pending(&a) == 4 && a.cont_prev);
    len = sb_i2c_encode_frame(out, 244, &a, NULL, 0, 0, false, true, &packed);
    CHECK(len > 0 && out[13] == 0x11 && out[14] == 4 && out[out[6] + 6] == 0x90);   // cont_prev|cont_next
    CHECK(sb_seg_pending(&a) == 0);

    // Bounds.
    CHECK(sb_i2c_encode_frame(out, SB_SEG_FRAME_MIN_LEN - 1u, &a, wr, 4, 0, false, false, &packed) == 0 && packed == 0);
    CHECK(sb_i2c_encode_frame(out, 244, &a, wr, 4, 0, false, false, NULL) == 0);
    sb_seg_init(&a, SB_SEG_SPI);
    CHECK(sb_i2c_encode_frame(out, 244, &a, wr, 4, 0, false, false, &packed) == 0 && packed == 0);   // wrong assembler
    CHECK(sb_seg_discard(&a) == 0);
}

// ---------------------------------------------------------------------------
// SPI segments
// ---------------------------------------------------------------------------

static void test_spi_segments(void)
{
    uint8_t out[300];
    size_t packed = 0, len;
    static sb_seg_asm_t a;
    sb_seg_init(&a, SB_SEG_SPI);

    // JEDEC ID read: 9F / EF 40 18 in one CS assertion, mode 0.
    const sb_spi_record_t jd[] = {
        spi(0x90, 0x9F, 0xFF, 3000000, 8), spi(0x10, 0x00, 0xEF, 3000008, 8),
        spi(0x10, 0x00, 0x40, 3000016, 8), spi(0x50, 0x00, 0x18, 3000024, 8),
    };
    len = sb_spi_encode_frame(out, sizeof(out), &a, jd, 4, 0, false, false, 0, &packed);
    const uint8_t jd_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x01,21,
        0x23,4,0xC0,0xC6,0x2D,0x00, 0x20,4,0x9F,0x00,0x00,0x00, 0x21,4,0xFF,0xEF,0x40,0x18, 0x22,1,0x0C,
    };
    check_bytes("SPI CS segment", out, len, jd_expected, sizeof(jd_expected));
    CHECK(packed == 4);
    check_decodes(out, len);

    // Partial last byte (3 bits): status partial + TLV 24 nbits; mode 3 bits in status.
    const sb_spi_record_t pt[] = { spi(0x90, 0x01, 0x02, 3000100, 8), spi(0x70, 0xA0, 0x40, 3000108, 3) };
    len = sb_spi_encode_frame(out, sizeof(out), &a, pt, 2, 0, false, false, 3, &packed);
    const uint8_t pt_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x01,20,
        0x23,4,0x24,0xC7,0x2D,0x00, 0x20,2,0x01,0xA0, 0x21,2,0x02,0x40, 0x22,1,0x4F, 0x24,1,0x03,
    };
    check_bytes("SPI partial nbits", out, len, pt_expected, sizeof(pt_expected));
    check_decodes(out, len);

    // End-only record (data_valid 0, nbits 0) closes the segment without a byte.
    const sb_spi_record_t eo[] = { spi(0x90, 0xAA, 0x55, 3000200, 8), spi(0x40, 0x00, 0x00, 3000210, 0) };
    len = sb_spi_encode_frame(out, sizeof(out), &a, eo, 2, 0, false, false, 0, &packed);
    const uint8_t eo_expected[] = {
        0x00,0x00,0xFF,0x00,0x00,0x01,15,
        0x23,4,0x88,0xC7,0x2D,0x00, 0x20,1,0xAA, 0x21,1,0x55, 0x22,1,0x0C,
    };
    check_bytes("SPI end-only record", out, len, eo_expected, sizeof(eo_expected));

    // 150-byte CS assertion: 13 + 2n <= 237 -> 112 bytes first (cs_start|cont_next|mode 3),
    // 38 after (cont_prev|cs_end|mode 3).
    static sb_spi_record_t big[150];
    for (unsigned k = 0; k < 150; k++) {
        big[k] = spi((uint8_t)(0x10 | (k == 0 ? 0x80 : 0) | (k == 149 ? 0x40 : 0)), (uint8_t)k,
                     (uint8_t)(255 - k), 3100000u + 8u * k, 8);
    }
    len = sb_spi_encode_frame(out, 244, &a, big, 150, 0, false, false, 3, &packed);
    CHECK(len == 244 && packed == 112 && out[13] == 0x20 && out[14] == 112 && out[127] == 0x21 && out[128] == 112);
    CHECK(out[241] == 0x22 && out[243] == 0x17);
    len = sb_spi_encode_frame(out, 244, &a, big + 112, 38, 0, false, false, 3, &packed);
    CHECK(len == 7 + 13 + 76 && packed == 38 && out[15] == 112 && out[53] == 0x21 && out[55] == 255 - 112 && out[95] == 0x8B);
    check_decodes(out, len);

    // CS fall (cs_start) while a segment is open closes it first, no cont flags.
    const sb_spi_record_t cs[] = { spi(0x90, 1, 2, 10, 8), spi(0x90, 3, 4, 20, 8), spi(0x50, 5, 6, 30, 8) };
    len = sb_spi_encode_frame(out, sizeof(out), &a, cs, 3, 0, false, false, 0, &packed);
    CHECK(len == 7 + 15 + 17 && out[7 + 14] == 0x04 && out[7 + 15 + 16] == 0x0C);
}

// ---------------------------------------------------------------------------
// Demux parser
// ---------------------------------------------------------------------------

typedef struct {
    sb_can_record_t can[64];
    sb_uart_record_t uart[64];
    sb_ctr_record_t ctr[64];
    sb_i2c_record_t i2c[64];
    sb_spi_record_t spi[64];
    sb_dio_record_t dio[64];
    size_t nc, nu, nk, ni, ns, nd;
} collected_t;

static void feed_chunks(sb_link_rec_parser_t *p, const uint8_t *s, size_t len, size_t chunk, collected_t *c)
{
    sb_can_record_t cq[8];
    sb_uart_record_t uq[8];
    sb_ctr_record_t kq[8];
    sb_i2c_record_t iq[8];
    sb_spi_record_t sq[8];
    sb_dio_record_t dq[8];
    size_t off = 0;

    while (off < len) {
        const size_t n = (len - off < chunk) ? (len - off) : chunk;
        sb_link_rec_out_t out = {
            .can = cq, .can_cap = 4, .uart = uq, .uart_cap = 8, .ctr = kq, .ctr_cap = 8,
            .i2c = iq, .i2c_cap = 8, .spi = sq, .spi_cap = 8, .dio = dq, .dio_cap = 8,
        };
        const size_t used = sb_link_rec_feed(p, &s[off], n, &out);
        assert(used == n);
        for (size_t i = 0; i < out.can_n; i++) c->can[c->nc++] = cq[i];
        for (size_t i = 0; i < out.uart_n; i++) c->uart[c->nu++] = uq[i];
        for (size_t i = 0; i < out.ctr_n; i++) c->ctr[c->nk++] = kq[i];
        for (size_t i = 0; i < out.i2c_n; i++) c->i2c[c->ni++] = iq[i];
        for (size_t i = 0; i < out.spi_n; i++) c->spi[c->ns++] = sq[i];
        for (size_t i = 0; i < out.dio_n; i++) c->dio[c->nd++] = dq[i];
        off += n;
    }
}

static size_t append(uint8_t *s, size_t at, const uint8_t *rec, size_t len)
{
    memcpy(&s[at], rec, len);
    return at + len;
}

// All six record types interleaved, at every chunk size. SPI and DIO are both 10 bytes:
// only the start byte tells them apart.
static void test_demux_all_types(void)
{
    uint8_t s[512];
    size_t n = 0;

    n = append(s, n, REC_SPI_FIRST, 10);
    n = append(s, n, REC_DIO_HB, 10);
    n = append(s, n, REC_CAN_STD, 20);
    n = append(s, n, REC_I2C_ADDR, 8);
    n = append(s, n, REC_UART_3P, 8);
    n = append(s, n, REC_DIO_DROP, 10);
    n = append(s, n, REC_CTR, 12);
    n = append(s, n, REC_SPI_PART, 10);
    n = append(s, n, REC_I2C_STOP, 8);
    n = append(s, n, REC_CAN_EXT_DLC0, 20);
    n = append(s, n, REC_UART_2FERR, 8);

    for (size_t chunk = 1; chunk <= n; chunk++) {
        sb_link_rec_parser_t p;
        collected_t c = {0};
        sb_link_rec_parser_init(&p);
        feed_chunks(&p, s, n, chunk, &c);
        CHECK(c.nc == 2 && c.nu == 2 && c.nk == 1 && c.ni == 2 && c.ns == 2 && c.nd == 2);
        CHECK(c.ns == 2 && c.spi[0].mosi == 0x9F && c.spi[1].nbits == 3);
        CHECK(c.nd == 2 && c.dio[0].flags == 0x01 && c.dio[1].levels == 0xFF);
        CHECK(c.ni == 2 && c.i2c[0].data == 0xA0 && c.i2c[1].flags == 0x30);
        CHECK(p.stats.spi_records == 2 && p.stats.dio_records == 2 && p.stats.i2c_records == 2);
        CHECK(p.stats.resyncs == 0 && p.stats.skipped_bytes == 0 && p.fill == 0);
    }
}

static void test_demux_resync(void)
{
    uint8_t s[256];
    size_t n = 0;
    // Junk with false start bytes of the new types (1C, 5B, D1) whose end bytes are not
    // at the right offset, a SPI record with a DIO end byte, then good records.
    static const uint8_t junk[] = { 0x3C, 0x1C, 0x01, 0x5B, 0x02, 0xD1, 0x03 };
    uint8_t spi_bad_end[10];
    memcpy(spi_bad_end, REC_SPI_FIRST, 10);
    spi_bad_end[9] = 0x1D;

    n = append(s, n, junk, sizeof(junk));
    n = append(s, n, REC_DIO_HB, 10);                     // recovered
    n = append(s, n, REC_I2C_ADDR, 8);                    // recovered (locked)
    n = append(s, n, spi_bad_end, 10);                    // lost -> resync
    n = append(s, n, REC_SPI_PART, 10);                   // recovered
    n = append(s, n, REC_CAN_STD, 20);                    // recovered

    for (size_t chunk = 1; chunk <= n; chunk++) {
        sb_link_rec_parser_t p;
        collected_t c = {0};
        sb_link_rec_parser_init(&p);
        feed_chunks(&p, s, n, chunk, &c);
        CHECK(c.nd == 1 && c.ni == 1 && c.ns == 1 && c.nc == 1);
        CHECK(c.ns == 1 && c.spi[0].nbits == 3);
        CHECK(p.stats.resyncs == 1);
        CHECK(p.stats.skipped_bytes == sizeof(junk) + 10u);
        CHECK(p.fill == 0);
    }

    // Reset drops a partial record (link resync): the tail is not glued onto new data.
    sb_link_rec_parser_t p;
    collected_t c = {0};
    sb_link_rec_parser_init(&p);
    feed_chunks(&p, REC_CAN_STD, 12, 12, &c);
    CHECK(p.fill == 12);
    sb_link_rec_parser_reset(&p);
    feed_chunks(&p, REC_DIO_HB, 10, 10, &c);
    CHECK(c.nc == 0 && c.nd == 1 && p.fill == 0);

    // A queue below its headroom stops the feed instead of overrunning.
    {
        sb_can_record_t cq[4]; sb_uart_record_t uq[8]; sb_ctr_record_t kq[8];
        sb_i2c_record_t iq[8]; sb_spi_record_t sq[8]; sb_dio_record_t dq[2];
        sb_link_rec_out_t out = {
            .can = cq, .can_cap = 4, .uart = uq, .uart_cap = 8, .ctr = kq, .ctr_cap = 8,
            .i2c = iq, .i2c_cap = 8, .spi = sq, .spi_cap = 8, .dio = dq, .dio_cap = 2,
        };
        sb_link_rec_parser_init(&p);
        CHECK(sb_link_rec_feed(&p, REC_DIO_HB, 10, &out) == 0 && out.dio_n == 0);
    }
}

// ---------------------------------------------------------------------------
// Pipeline (the firmware's per-read path)
// ---------------------------------------------------------------------------

typedef struct {
    uint8_t pkt[64][SB_WIRE_MAX_FRAME_LEN];
    size_t len[64];
    unsigned n;
    unsigned calls;
    int refuse_at;        // refuse the call with this index (0-based), -1 = never
    bool ready;
    uint8_t only;         // forward only this protocol, 0xFF = all
} fake_io_t;

static bool f_tx(void *ctx, const uint8_t *pkt, size_t len)
{
    fake_io_t *f = ctx;
    const unsigned call = f->calls++;
    if ((int)call == f->refuse_at) return false;
    assert(f->n < 64 && len <= SB_WIRE_MAX_FRAME_LEN);
    memcpy(f->pkt[f->n], pkt, len);
    f->len[f->n++] = len;
    return true;
}
static bool f_ready(void *ctx) { return ((fake_io_t *)ctx)->ready; }
static size_t f_max(void *ctx) { (void)ctx; return 244u; }
static bool f_fwd(void *ctx, uint8_t p) { const fake_io_t *f = ctx; return f->only == 0xFF || f->only == p; }
static uint8_t f_sel(void *ctx) { return ((const fake_io_t *)ctx)->only; }

static const uint32_t k_baud[4] = {9600, 9600, 9600, 115200};

static sb_rec_pipe_io_t make_io(fake_io_t *f)
{
    return (sb_rec_pipe_io_t){.ctx = f, .tx = f_tx, .ready = f_ready, .max_len = f_max, .forwarded = f_fwd,
                              .selected = f_sel, .baud = k_baud, .spi_mode = 0};
}

static void test_pipeline(void)
{
    static sb_rec_pipe_t p;
    static fake_io_t f;
    uint8_t s[256];
    size_t n = 0;
    // One of each, read order deliberately mixed.
    static const uint8_t i2c_b[8] = { 0x1C, 0x14, 0x10, 0x00, 0x1E, 0x84, 0xDA, 0xC1 };   // data 10 ACK
    n = append(s, n, REC_SPI_FIRST, 10);
    n = append(s, n, REC_I2C_ADDR, 8);
    n = append(s, n, i2c_b, 8);
    n = append(s, n, REC_I2C_STOP, 8);
    n = append(s, n, REC_DIO_HB, 10);
    n = append(s, n, REC_UART_1K, 8);
    n = append(s, n, REC_CTR_SAT, 12);
    n = append(s, n, REC_CAN_STD, 20);
    n = append(s, n, REC_SPI_PART, 10);

    sb_rec_pipe_init(&p);
    memset(&f, 0, sizeof(f));
    f.refuse_at = -1; f.ready = true; f.only = 0xFF;
    sb_rec_pipe_io_t io = make_io(&f);

    CHECK(sb_rec_pipe_ingest(&p, s, n, 2, false, 1000));
    CHECK(sb_rec_pipe_queued(&p) == 9);
    CHECK(!sb_rec_pipe_ingest(&p, s, n, 0, false, 1000));   // must not read while records are queued
    p.stats.overrun = 0;

    // Refusal on the third notification: nothing of it is committed; a retry resends it.
    f.refuse_at = 2;
    CHECK(!sb_rec_pipe_send(&p, 1000, &io));
    CHECK(f.n == 2 && sb_rec_pipe_queued(&p) == 7);
    f.refuse_at = -1;
    CHECK(sb_rec_pipe_send(&p, 1000, &io));
    CHECK(sb_rec_pipe_queued(&p) == 0 && sb_rec_pipe_pending(&p) == 0);
    // Order CAN, UART, DIO-8, counter, I2C, SPI; one protocol per notification.
    CHECK(f.n == 6);
    static const uint8_t order[6] = {0x03, 0x04, 0x02, 0x02, 0x00, 0x01};
    for (unsigned k = 0; k < 6 && k < f.n; k++) {
        CHECK(f.pkt[k][SB_WIRE_PROTOCOL_OFFSET] == order[k]);
        CHECK(f.pkt[k][0] == 0 && f.pkt[k][1] == 0);   // seq is stamped later, by the BLE path
        check_decodes(f.pkt[k], f.len[k]);
    }
    // Overflow (2 records) rides on the first notification only, whatever its protocol.
    CHECK(f.pkt[0][7] == 0x03 && f.pkt[0][9] == 2 && f.pkt[1][7] == 0x52);
    CHECK(f.pkt[0][3] == 0x10 && f.pkt[0][4] == 0x40);
    // Every protocol had loss since its last notification (the FPGA drop), so each
    // protocol's first notification carries the loss flags. The counter shares protocol
    // 02 with DIO-8, whose notification already reported it.
    for (unsigned k = 0; k < 6 && k < f.n; k++) {
        CHECK(((f.pkt[k][3] & 0x10) != 0) == (k != 3));
    }
    CHECK(p.stats.sent[SB_REC_KIND_I2C] == 3 && p.stats.sent[SB_REC_KIND_SPI] == 2 && p.stats.notifications == 6);

    // Next read: loss flags cleared.
    f.n = 0; f.calls = 0;
    CHECK(sb_rec_pipe_ingest(&p, REC_UART_1K, 8, 0, false, 1100));
    CHECK(sb_rec_pipe_send(&p, 1100, &io) && f.n == 1 && f.pkt[0][3] == 0 && f.pkt[0][4] == 0);

    // Filter: only UART forwarded; the rest is consumed (not loss), I2C pending dropped too.
    f.n = 0; f.only = 0x04;
    CHECK(sb_rec_pipe_ingest(&p, s, n, 0, false, 1200));
    CHECK(sb_rec_pipe_send(&p, 1200, &io) && f.n == 1 && f.pkt[0][5] == 0x04);
    CHECK(p.stats.filtered == 8 && sb_rec_pipe_queued(&p) == 0 && p.stats.no_client == 0);

    // Idle flush: an open I2C transaction is held until 10 ms without new I2C records.
    f.n = 0; f.only = 0xFF;
    CHECK(sb_rec_pipe_ingest(&p, REC_I2C_ADDR, 8, 0, false, 2000));
    CHECK(sb_rec_pipe_send(&p, 2000, &io) && f.n == 0 && sb_rec_pipe_pending(&p) == 1);
    CHECK(sb_rec_pipe_send(&p, 2009, &io) && f.n == 0);
    CHECK(sb_rec_pipe_send(&p, 2010, &io) && f.n == 1 && sb_rec_pipe_pending(&p) == 0);
    CHECK(f.pkt[0][5] == 0x00 && f.pkt[0][f.len[0] - 1] == 0x11);   // start|cont_next
    // The continuation arrives later: cont_prev.
    f.n = 0;
    CHECK(sb_rec_pipe_ingest(&p, REC_I2C_STOP, 8, 0, false, 2050));
    CHECK(sb_rec_pipe_send(&p, 2050, &io) && f.n == 1 && f.pkt[0][f.len[0] - 1] == 0x84);
    // A refused idle flush keeps the segment.
    f.n = 0; f.calls = 0; f.refuse_at = 0;
    CHECK(sb_rec_pipe_ingest(&p, REC_I2C_ADDR, 8, 0, false, 3000));
    CHECK(sb_rec_pipe_send(&p, 3000, &io));                      // absorbed only, no tx
    CHECK(!sb_rec_pipe_send(&p, 3020, &io) && sb_rec_pipe_pending(&p) == 1 && f.n == 0);
    f.refuse_at = -1;
    CHECK(sb_rec_pipe_send(&p, 3030, &io) && f.n == 1 && sb_rec_pipe_pending(&p) == 0);

    // No subscriber: everything queued and pending is discarded and counted.
    f.n = 0; f.ready = false;
    CHECK(sb_rec_pipe_ingest(&p, s, n, 0, false, 4000));
    CHECK(sb_rec_pipe_send(&p, 4000, &io) && f.n == 0 && p.stats.no_client == 9);

    // Overflow rides on a notification that is actually sent; filtered ones do not count.
    // Here the only records are filtered, so it goes out alone, as the selected protocol.
    f.ready = true; f.only = 0x03;
    sb_rec_pipe_set_ready(&p, true);
    CHECK(sb_rec_pipe_ingest(&p, REC_UART_1K, 8, 5, false, 5000));
    CHECK(sb_rec_pipe_send(&p, 5000, &io) && f.n == 1 && p.drop_records == 0 && p.stats.overflow_only == 1);
    CHECK(f.len[0] == 11 && f.pkt[0][5] == 0x03 && f.pkt[0][7] == 0x03 && f.pkt[0][9] == 5);
    f.n = 0;
    CHECK(sb_rec_pipe_ingest(&p, REC_CAN_STD, 20, 3, false, 5010));
    CHECK(sb_rec_pipe_send(&p, 5010, &io) && f.n == 1 && f.pkt[0][7] == 0x03 && f.pkt[0][9] == 3 && p.drop_records == 0);

    // Link loss at resync marks every protocol's next notification lossy.
    f.n = 0; f.only = 0xFF;
    sb_rec_pipe_resync(&p, true);
    CHECK(sb_rec_pipe_ingest(&p, REC_DIO_HB, 10, 0, false, 6000));
    CHECK(sb_rec_pipe_send(&p, 6000, &io) && f.n == 1 && f.pkt[0][3] == 0x10 && f.pkt[0][4] == 0x40);
}

// ---------------------------------------------------------------------------
// Review fixes: loss flags, overflow-only, SPI mode change, cont pairing, header rules
// ---------------------------------------------------------------------------

// Walk the groups of one I2C / SPI notification; returns the number of groups and writes
// each group's status byte (in order) to st[].
static size_t seg_statuses(const uint8_t *pkt, size_t len, uint8_t status_type, uint8_t *st, size_t cap)
{
    size_t n = 0;
    for (size_t i = SB_WIRE_HEADER_LEN; i + 2u <= len; i += 2u + pkt[i + 1u]) {
        if (pkt[i] == status_type && n < cap) st[n++] = pkt[i + 2u];
    }
    return n;
}

// Fix 1: stale or false loss marks.
static void test_loss_flags_not_stale(void)
{
    static sb_rec_pipe_t p;
    static fake_io_t f;
    sb_rec_pipe_io_t io;

    // (a) Loss while nobody was subscribed is not reported to the next subscriber.
    sb_rec_pipe_init(&p);
    memset(&f, 0, sizeof(f));
    f.refuse_at = -1; f.ready = false; f.only = 0xFF;
    io = make_io(&f);
    sb_rec_pipe_set_ready(&p, false);
    sb_rec_pipe_resync(&p, true);                                   // link jump: all protocols lossy
    CHECK(sb_rec_pipe_ingest(&p, REC_CAN_STD, 20, 7, false, 100));  // + 7 FPGA drops
    CHECK(sb_rec_pipe_send(&p, 100, &io) && f.n == 0 && p.stats.no_client == 1);
    f.ready = true;
    sb_rec_pipe_set_ready(&p, true);                                // new subscriber
    CHECK(p.drop_records == 0 && p.link_dropped == 0 && p.stats.loss_unreported == 8);
    CHECK(sb_rec_pipe_ingest(&p, REC_UART_1K, 8, 0, false, 200));
    CHECK(sb_rec_pipe_send(&p, 200, &io) && f.n == 1);
    CHECK(f.pkt[0][3] == 0x00 && f.pkt[0][4] == 0x00 && f.pkt[0][7] == 0x52);   // no loss bits, no TLV 03
    // Drops ingested after the subscriber became ready are its own: reported.
    f.n = 0;
    CHECK(sb_rec_pipe_ingest(&p, REC_UART_1K, 8, 2, false, 300));
    CHECK(sb_rec_pipe_send(&p, 300, &io) && f.n == 1 && f.pkt[0][7] == 0x03 && f.pkt[0][9] == 2);

    // (b) A filtered protocol's loss mark is cleared with its records.
    sb_rec_pipe_init(&p);
    f.n = 0; f.only = 0x04;
    sb_rec_pipe_resync(&p, true);
    static const uint8_t i2c_closed[16] = { 0x1C, 0x94, 0xA0, 0x00, 0x1E, 0x84, 0x80, 0xC1,
                                            0x1C, 0x30, 0x30, 0x00, 0x1E, 0x85, 0x8E, 0xC1 };
    CHECK(sb_rec_pipe_ingest(&p, i2c_closed, 16, 0, false, 400));
    CHECK(sb_rec_pipe_send(&p, 400, &io) && f.n == 0 && p.stats.filtered == 2);
    CHECK((p.link_dropped & 0x01u) == 0u && (p.link_dropped & 0x08u) != 0u);   // I2C cleared, CAN kept
    f.only = 0xFF;
    CHECK(sb_rec_pipe_ingest(&p, i2c_closed, 16, 0, false, 500));
    CHECK(sb_rec_pipe_send(&p, 500, &io) && f.n == 1 && f.pkt[0][5] == 0x00 && f.pkt[0][3] == 0x00 && f.pkt[0][4] == 0x00);

    // (c) A confirmed probe_mode change clears every protocol's mark (Overflow counts stay).
    sb_rec_pipe_init(&p);
    f.n = 0;
    sb_rec_pipe_resync(&p, true);
    p.drop_records = 4;
    sb_rec_pipe_mode_changed(&p);
    CHECK(p.link_dropped == 0 && p.drop_records == 4);
    CHECK(sb_rec_pipe_ingest(&p, REC_DIO_HB, 10, 0, false, 600));
    CHECK(sb_rec_pipe_send(&p, 600, &io) && f.n == 1 && f.pkt[0][7] == 0x03 && f.pkt[0][9] == 4);
    sb_rec_pipe_set_ready(NULL, true);
    sb_rec_pipe_mode_changed(NULL);
    CHECK(!sb_rec_pipe_has_work(NULL));
}

// Fix 2: drops with no record to carry them still reach the subscriber (reviewer T3).
static void test_overflow_only(void)
{
    static sb_rec_pipe_t p;
    static fake_io_t f;
    sb_rec_pipe_io_t io;
    const sb_wire_status_t status = {.battery_pct = 50, .fpga_errors = 0, .mcu_errors = 0x01};
    uint8_t pkt[SB_WIRE_MAX_FRAME_LEN];

    // Nothing selected: protocol FF, TLV 03 only.
    sb_rec_pipe_init(&p);
    memset(&f, 0, sizeof(f));
    f.refuse_at = -1; f.ready = true; f.only = 0xFF;
    io = make_io(&f);
    CHECK(sb_rec_pipe_ingest(&p, NULL, 0, 5, false, 0));
    CHECK(sb_rec_pipe_has_work(&p));
    CHECK(sb_rec_pipe_send(&p, 100, &io) && f.n == 1 && p.drop_records == 0 && !sb_rec_pipe_has_work(&p));
    const uint8_t ff_exp[] = {0x00,0x00,0xFF,0x10,0xFF,0xFF,0x04, 0x03,0x02,0x05,0x00};
    check_bytes("overflow-only, nothing selected", f.pkt[0], f.len[0], ff_exp, sizeof(ff_exp));
    check_decodes(f.pkt[0], f.len[0]);
    // Send path: MCU FF while nothing is selected; with "all" selected the real bits + FRAME_LOSS.
    memcpy(pkt, f.pkt[0], f.len[0]);
    CHECK(sb_wire_prepare_notification(pkt, f.len[0], false, &status) && pkt[4] == 0xFF && pkt[5] == 0xFF);
    memcpy(pkt, f.pkt[0], f.len[0]);
    CHECK(sb_wire_prepare_notification(pkt, f.len[0], true, &status) && pkt[4] == 0x41 && pkt[5] == 0xFF);

    // One protocol selected: that protocol.
    f.n = 0; f.only = 0x00;
    CHECK(sb_rec_pipe_ingest(&p, NULL, 0, 0x12345, false, 200));
    CHECK(sb_rec_pipe_send(&p, 200, &io) && f.n == 1 && f.pkt[0][5] == 0x00 && f.pkt[0][4] == 0x40);
    CHECK(f.pkt[0][9] == 0xFF && f.pkt[0][10] == 0xFF && p.drop_records == 0x12345u - 0xFFFFu);
    CHECK(sb_rec_pipe_send(&p, 201, &io) && f.n == 2 && f.pkt[1][9] == 0x46 && f.pkt[1][10] == 0x23 && p.drop_records == 0);
    check_decodes(f.pkt[0], f.len[0]);
    p.drop_records = 0;

    // Refused: kept and retried.
    f.n = 0; f.calls = 0; f.refuse_at = 0;
    CHECK(sb_rec_pipe_ingest(&p, NULL, 0, 3, false, 300));
    CHECK(!sb_rec_pipe_send(&p, 300, &io) && f.n == 0 && p.drop_records == 3);
    f.refuse_at = -1;
    CHECK(sb_rec_pipe_send(&p, 301, &io) && f.n == 1 && f.pkt[0][9] == 3 && p.drop_records == 0);

    // Records absorbed into an open I2C segment: the I2C encoder itself reports the drops
    // at once (I2C notification with TLV 03 only); no second overflow-only notification.
    f.n = 0; f.only = 0xFF;
    const uint32_t ovf_only_before = p.stats.overflow_only;
    CHECK(sb_rec_pipe_ingest(&p, REC_I2C_ADDR, 8, 6, false, 400));
    CHECK(sb_rec_pipe_send(&p, 400, &io) && f.n == 1 && f.len[0] == 11 && f.pkt[0][5] == 0x00 &&
          f.pkt[0][9] == 6 && p.drop_records == 0 && sb_rec_pipe_pending(&p) == 1 &&
          p.stats.overflow_only == ovf_only_before);
    CHECK(sb_rec_pipe_send(&p, 410, &io) && f.n == 2 && f.pkt[1][7] == 0x14 && sb_rec_pipe_pending(&p) == 0);
}

// Fix 8: a confirmed CPOL/CPHA change writes the open SPI segment with the mode it was
// captured under before anything newer.
static void test_spi_mode_change_flushes(void)
{
    static sb_rec_pipe_t p;
    static fake_io_t f;
    sb_rec_pipe_io_t io;
    uint8_t st[8];
    // CS fall + 1 byte (CS still low), then CS rise byte after the mode change.
    static const uint8_t spi_open[10] = { 0x5B, 0x90, 0x11, 0x22, 0x00, 0x00, 0x00, 0x64, 0x08, 0xB5 };
    static const uint8_t spi_end[10]  = { 0x5B, 0x50, 0x33, 0x44, 0x00, 0x00, 0x00, 0x6E, 0x08, 0xB5 };

    sb_rec_pipe_init(&p);
    memset(&f, 0, sizeof(f));
    f.refuse_at = -1; f.ready = true; f.only = 0xFF;
    io = make_io(&f);
    CHECK(sb_rec_pipe_ingest(&p, spi_open, 10, 0, false, 1000));
    CHECK(sb_rec_pipe_send(&p, 1000, &io) && f.n == 0 && sb_rec_pipe_pending(&p) == 1);
    io.spi_mode = 0x03;                                  // SET_SPI_CFG confirmed: mode 3
    CHECK(sb_rec_pipe_ingest(&p, spi_end, 10, 0, false, 1001));
    CHECK(sb_rec_pipe_send(&p, 1001, &io) && f.n == 2 && sb_rec_pipe_pending(&p) == 0);
    CHECK(seg_statuses(f.pkt[0], f.len[0], 0x22, st, 8) == 1 && st[0] == (0x04 | 0x10 | 0x00));   // cs_start|cont_next, mode 0
    CHECK(seg_statuses(f.pkt[1], f.len[1], 0x22, st, 8) == 1 && st[0] == (0x08 | 0x80 | 0x03));   // cs_end|cont_prev, mode 3
    check_decodes(f.pkt[0], f.len[0]);
    check_decodes(f.pkt[1], f.len[1]);
    // Refused old-mode flush: retried, still under the old mode.
    sb_rec_pipe_init(&p);
    f.n = 0; f.calls = 0; f.refuse_at = 0;
    io.spi_mode = 0;
    CHECK(sb_rec_pipe_ingest(&p, spi_open, 10, 0, false, 2000));
    CHECK(sb_rec_pipe_send(&p, 2000, &io) && f.n == 0);
    io.spi_mode = 0x01;
    CHECK(!sb_rec_pipe_send(&p, 2001, &io) && p.spi_mode == 0 && sb_rec_pipe_pending(&p) == 1);
    f.refuse_at = -1;
    CHECK(sb_rec_pipe_send(&p, 2002, &io) && f.n == 1 && p.spi_mode == 1);
    CHECK(seg_statuses(f.pkt[0], f.len[0], 0x22, st, 8) == 1 && (st[0] & 0x03) == 0x00);
}

// Fix 6: every cont_next has exactly one matching cont_prev (reviewer T1, T2, T4).
static void test_cont_pairing(void)
{
    uint8_t out[SB_WIRE_MAX_FRAME_LEN];
    uint8_t st[64];
    size_t packed = 0, len, used;
    static sb_seg_asm_t a;
    static sb_i2c_record_t r[260];

    // T1: a long write cut by a full notification; the next record carries the dropped bit.
    // The continuation still says cont_prev (and dropped).
    sb_seg_init(&a, SB_SEG_I2C);
    size_t n = 0;
    r[n++] = i2c(0x80 | 0x10 | 0x04, 0xA0, 1000);
    for (unsigned i = 0; i < 230u; i++) r[n++] = i2c(0x10 | 0x04, (uint8_t)i, 1001u + i);
    len = sb_i2c_encode_frame(out, 244, &a, r, n, 0, false, false, &packed);
    CHECK(len == 244 && seg_statuses(out, len, 0x13, st, 64) == 1 && st[0] == 0x11);   // start|cont_next
    used = packed;
    r[used].flags |= SB_REC_DROPPED;
    len = sb_i2c_encode_frame(out, 244, &a, &r[used], n - used, 0, false, true, &packed);
    CHECK(seg_statuses(out, len, 0x13, st, 64) == 1 && st[0] == (0x80 | 0x20 | 0x10));   // cont_prev|dropped|cont_next(flush)
    CHECK((out[3] & 0x10) != 0);
    check_decodes(out, len);

    // T2: SPI capture starts mid-CS (no cs_start): the idle flush says cont_next and the
    // CS-rise continuation says cont_prev.
    sb_seg_asm_t *sa = &a;
    sb_seg_init(sa, SB_SEG_SPI);
    const sb_spi_record_t s2[3] = { spi(0x10, 1, 2, 10, 8), spi(0x10, 3, 4, 20, 8), spi(0x10 | 0x40, 5, 6, 30, 8) };
    len = sb_spi_encode_frame(out, 244, sa, s2, 2, 0, false, true, 0, &packed);
    CHECK(packed == 2 && seg_statuses(out, len, 0x22, st, 64) == 1 && st[0] == 0x10);
    len = sb_spi_encode_frame(out, 244, sa, &s2[2], 1, 0, false, false, 0, &packed);
    CHECK(packed == 1 && seg_statuses(out, len, 0x22, st, 64) == 1 && st[0] == 0x88);
    check_decodes(out, len);

    // T4: STOP-only record after an idle-flushed transaction: zero-byte continuation.
    sb_seg_init(&a, SB_SEG_I2C);
    const sb_i2c_record_t q[3] = { i2c(0x94, 0xA0, 1), i2c(0x14, 0x11, 2), i2c(0x20, 0, 50) };
    len = sb_i2c_encode_frame(out, 244, &a, q, 2, 0, false, true, &packed);
    CHECK(seg_statuses(out, len, 0x13, st, 64) == 1 && st[0] == 0x11);
    len = sb_i2c_encode_frame(out, 244, &a, &q[2], 1, 0, false, false, &packed);
    const uint8_t t4_exp[] = {0x00,0x00,0xFF,0x00,0x00,0x00,11, 0x14,4,50,0,0,0, 0x12,0, 0x13,1,0x84};
    check_bytes("I2C STOP-only continuation", out, len, t4_exp, sizeof(t4_exp));

    // rSTART after an idle-flushed (cont_next) segment: an empty cont_prev group closes the
    // continuation, then the rSTART segment starts clean with its address.
    sb_seg_init(&a, SB_SEG_I2C);
    const sb_i2c_record_t w[2] = { i2c(0x94, 0xA0, 100), i2c(0x14, 0x00, 190) };
    len = sb_i2c_encode_frame(out, 244, &a, w, 2, 0, false, true, &packed);
    CHECK(seg_statuses(out, len, 0x13, st, 64) == 1 && st[0] == 0x11);
    const sb_i2c_record_t rs[2] = { i2c(0x54, 0xA1, 30000), i2c(0x30, 0x55, 30090) };
    len = sb_i2c_encode_frame(out, 244, &a, rs, 2, 0, false, false, &packed);
    const uint8_t rs_exp[] = {0x00,0x00,0xFF,0x00,0x00,0x00,29,
        0x14,4,0x30,0x75,0,0, 0x12,0, 0x13,1,0x80,
        0x14,4,0x30,0x75,0,0, 0x10,1,0xA1, 0x11,1,0x55, 0x12,1,0x01, 0x13,1,0x06};
    check_bytes("I2C close group before rSTART", out, len, rs_exp, sizeof(rs_exp));
    check_decodes(out, len);

    // CS fall (with dropped) after a mid-CS idle flush: SPI close group, then a clean segment.
    sb_seg_init(sa, SB_SEG_SPI);
    len = sb_spi_encode_frame(out, 244, sa, s2, 1, 0, false, true, 2, &packed);
    CHECK(seg_statuses(out, len, 0x22, st, 64) == 1 && st[0] == (0x10 | 0x02));
    const sb_spi_record_t cs[1] = { spi(0x80 | 0x40 | 0x10 | SB_REC_DROPPED, 7, 8, 40, 8) };
    len = sb_spi_encode_frame(out, 244, sa, cs, 1, 0, false, false, 2, &packed);
    CHECK(seg_statuses(out, len, 0x22, st, 64) == 2 && st[0] == (0x80 | 0x02) && st[1] == (0x04 | 0x08 | 0x20 | 0x02));
    check_decodes(out, len);

    // Property: random I2C / SPI streams with random idle flushes and tiny MTUs; across all
    // notifications every cont_next group is immediately followed by a cont_prev group, a
    // cont_prev group never starts at START / rSTART / cs_start, and no record is lost.
    for (unsigned proto = 0; proto < 2u; proto++) {
        uint32_t rng = 0x12345678u + proto;
        static sb_seg_asm_t pa;
        sb_seg_init(&pa, proto == 0u ? SB_SEG_I2C : SB_SEG_SPI);
        const uint8_t st_type = proto == 0u ? 0x13 : 0x22;
        const uint8_t cn = 0x10, cp = 0x80, startbits = proto == 0u ? 0x03 : 0x04;
        bool owe = false;
        unsigned bad = 0, groups = 0;
        size_t bytes_in = 0, bytes_out = 0;
        for (unsigned it = 0; it < 4000u; it++) {
            rng = rng * 1103515245u + 12345u;
            const unsigned k = (rng >> 16) % 6u;
            static sb_i2c_record_t ir[8];
            static sb_spi_record_t sr[8];
            const size_t cnt = 1u + ((rng >> 8) % 4u);
            for (size_t j = 0; j < cnt; j++) {
                rng = rng * 1103515245u + 12345u;
                const unsigned e = (rng >> 16) % 16u;
                uint8_t fl = 0x10;
                if (proto == 0u) {
                    if (e == 0) fl |= 0x80; else if (e == 1) fl |= 0x40; else if (e == 2) fl |= 0x20;
                    else if (e == 3) fl |= 0x02; else if (e == 4) fl |= SB_REC_DROPPED;
                    else if (e == 5) fl |= 0x80 | SB_REC_DROPPED;
                    ir[j] = i2c(fl, (uint8_t)e, it * 100u + (uint32_t)j);
                } else {
                    if (e == 0) fl |= 0x80; else if (e == 1) fl |= 0x40; else if (e == 2) fl |= SB_REC_DROPPED;
                    else if (e == 3) fl |= 0x80 | SB_REC_DROPPED; else if (e == 4) fl |= 0x80 | 0x40;
                    sr[j] = spi(fl, (uint8_t)e, 0, it * 100u + (uint32_t)j, 8);
                }
            }
            bytes_in += cnt;
            const size_t mtu = (k == 0u) ? SB_SEG_FRAME_MIN_LEN : (k == 1u ? 40u : 244u);
            const bool flush = ((rng >> 4) % 3u) == 0u;
            size_t off = 0;
            for (unsigned guard = 0; off < cnt && guard < 32u; guard++) {
                len = (proto == 0u) ? sb_i2c_encode_frame(out, mtu, &pa, &ir[off], cnt - off, 0, false, flush, &packed)
                                    : sb_spi_encode_frame(out, mtu, &pa, &sr[off], cnt - off, 0, false, flush, 1, &packed);
                off += packed;
                if (len == 0u) continue;
                if (!v3_decode(out, len, NULL, NULL, NULL, 0)) bad++;
                for (size_t i = SB_WIRE_HEADER_LEN; i + 2u <= len; i += 2u + out[i + 1u]) {
                    if (out[i] == (proto == 0u ? 0x11 : 0x20)) bytes_out += out[i + 1u];
                    if (proto == 0u && out[i] == 0x10) bytes_out += 1u;
                    if (out[i] != st_type) continue;
                    const uint8_t v = out[i + 2u];
                    groups++;
                    if (owe != ((v & cp) != 0u)) bad++;
                    if ((v & cp) != 0u && (v & startbits) != 0u) bad++;
                    owe = (v & cn) != 0u;
                }
            }
        }
        // Drain: flush whatever is open.
        len = (proto == 0u) ? sb_i2c_encode_frame(out, 244, &pa, NULL, 0, 0, false, true, &packed)
                            : sb_spi_encode_frame(out, 244, &pa, NULL, 0, 0, false, true, 1, &packed);
        for (size_t i = SB_WIRE_HEADER_LEN; len > 0u && i + 2u <= len; i += 2u + out[i + 1u]) {
            if (out[i] == (proto == 0u ? 0x11 : 0x20)) bytes_out += out[i + 1u];
            if (proto == 0u && out[i] == 0x10) bytes_out += 1u;
            if (out[i] == st_type) {
                if (owe != ((out[i + 2u] & cp) != 0u)) bad++;
                owe = (out[i + 2u] & cn) != 0u;
            }
        }
        CHECK(bad == 0u && groups > 1000u && bytes_out == bytes_in);
        if (bad != 0u || bytes_out != bytes_in) {
            printf("  cont pairing property proto %u: %u violations, %u groups, bytes %zu in / %zu out\n",
                   proto, bad, groups, bytes_in, bytes_out);
        }
    }
}

// Fix 7: data notifications keep their protocol byte before SET_MODE (MCU err FF); the
// heartbeat is valid after selection too and then carries the real MCU bits.
static void test_header_selection_rules(void)
{
    uint8_t pkt[SB_WIRE_MAX_FRAME_LEN];
    const sb_wire_status_t status = {.battery_pct = 80, .fpga_errors = 0x20, .mcu_errors = 0x10};

    CHECK(sb_wire_write_header(pkt, 9, SB_BUS_UART, SB_WIRE_FLAG_DROPPED));
    pkt[7] = 0x52; pkt[8] = 0x00;
    CHECK(sb_wire_prepare_notification(pkt, 9, false, &status));
    const uint8_t before_sel[] = {0x00,0x00,80,0x20,0xFF,0x04,0x02,0x52,0x00};
    check_bytes("data before SET_MODE", pkt, 9, before_sel, sizeof(before_sel));

    CHECK(sb_wire_write_header(pkt, 7, SB_BUS_NONE, 0));
    CHECK(sb_wire_prepare_notification(pkt, 7, false, &status) && pkt[4] == 0xFF && pkt[5] == 0xFF && pkt[6] == 0);
    CHECK(sb_wire_write_header(pkt, 7, SB_BUS_NONE, 0));
    CHECK(sb_wire_prepare_notification(pkt, 7, true, &status));
    const uint8_t hb_sel[] = {0x00,0x00,80,0x20,0x10,0xFF,0x00};
    check_bytes("heartbeat after SET_MODE", pkt, 7, hb_sel, sizeof(hb_sel));

    // Protocol FF never carries record data.
    CHECK(sb_wire_write_header(pkt, 9, SB_BUS_NONE, 0));
    pkt[7] = 0x52; pkt[8] = 0x00;
    CHECK(!sb_wire_prepare_notification(pkt, 9, true, &status) && !sb_wire_prepare_notification(pkt, 9, false, &status));
    CHECK(!sb_wire_prepare_notification(pkt, 7, true, NULL));
}

// ---------------------------------------------------------------------------
// Seven-byte header and the seq rule
// ---------------------------------------------------------------------------

typedef struct { unsigned calls; bool accept; uint16_t seen[8]; } fake_stack_t;
static bool stack_tx(void *ctx, const uint8_t *pkt, size_t len)
{
    fake_stack_t *s = ctx;
    (void)len;
    if (s->calls < 8) s->seen[s->calls] = sb_wire_get_seq(pkt);
    s->calls++;
    return s->accept;
}

static void test_wire_header_and_seq(void)
{
    uint8_t pkt[SB_WIRE_MAX_FRAME_LEN];
    fake_stack_t st = {0};
    uint16_t seq = 0;

    CHECK(SB_WIRE_HEADER_LEN == 7u && SB_WIRE_PROTOCOL_OFFSET == 5u && SB_WIRE_LENGTH_OFFSET == 6u);
    memset(pkt, 0xEE, sizeof(pkt));
    CHECK(sb_wire_write_header(pkt, 9, SB_BUS_CAN, 0));
    pkt[7] = 0x22; pkt[8] = 0x33;
    const uint8_t hdr[] = {0x00, 0x00, 0xFF, 0x00, 0x00, 0x03, 0x02, 0x22, 0x33};
    check_bytes("write_header", pkt, 9, hdr, sizeof(hdr));
    CHECK(!sb_wire_write_header(pkt, 6, SB_BUS_CAN, 0) && !sb_wire_write_header(pkt, 245, SB_BUS_CAN, 0));
    CHECK(!sb_wire_write_header(pkt, 9, SB_BUS_CAN, 0x04));

    // prepare: status into bytes 2..4, protocol masked to FF before selection.
    const sb_wire_status_t status = {.battery_pct = 57, .fpga_errors = 0x01, .mcu_errors = 0x10};
    CHECK(sb_wire_prepare_notification(pkt, 9, true, &status));
    const uint8_t prep[] = {0x00, 0x00, 0x39, 0x01, 0x10, 0x03, 0x02, 0x22, 0x33};
    check_bytes("prepare_notification", pkt, 9, prep, sizeof(prep));
    CHECK(sb_wire_prepare_notification(pkt, 9, false, &status) && pkt[4] == 0xFF && pkt[5] == 0x03);   // real protocol kept
    pkt[6] = 3;
    CHECK(!sb_wire_apply_status(pkt, 9, &status));   // len mismatch

    // seq: stamped, advanced only on an accepted send; refusals keep the number.
    CHECK(sb_wire_write_header(pkt, 7, SB_BUS_NONE, 0));
    st.accept = true;
    CHECK(sb_wire_send_with_seq(pkt, 7, &seq, stack_tx, &st) && seq == 1);
    st.accept = false;
    CHECK(!sb_wire_send_with_seq(pkt, 7, &seq, stack_tx, &st) && seq == 1);
    CHECK(!sb_wire_send_with_seq(pkt, 7, &seq, stack_tx, &st) && seq == 1);
    st.accept = true;
    CHECK(sb_wire_send_with_seq(pkt, 7, &seq, stack_tx, &st) && seq == 2);
    CHECK(st.calls == 4 && st.seen[0] == 0 && st.seen[1] == 1 && st.seen[2] == 1 && st.seen[3] == 1);
    seq = 0xFFFF;
    CHECK(sb_wire_send_with_seq(pkt, 7, &seq, stack_tx, &st) && seq == 0 && pkt[0] == 0xFF && pkt[1] == 0xFF);
    seq = 0x1234;
    CHECK(sb_wire_send_with_seq(pkt, 7, &seq, stack_tx, &st) && pkt[0] == 0x34 && pkt[1] == 0x12);
    CHECK(!sb_wire_send_with_seq(pkt, 6, &seq, stack_tx, &st) && !sb_wire_send_with_seq(NULL, 7, &seq, stack_tx, &st));
    CHECK(!sb_wire_send_with_seq(pkt, 7, NULL, stack_tx, &st) && !sb_wire_send_with_seq(pkt, 7, &seq, NULL, &st));
}

// ---------------------------------------------------------------------------
// Battery frame (retired, test-only)
// ---------------------------------------------------------------------------

static void test_battery_frame(void)
{
    const sbb_battery_report_t r = {
        .uptime_ms = 0x00012345u, .vbat_mv = 3712u, .current_ma = -250, .soc_pct = 57u,
        .rm_mah = 640u, .fcc_mah = 1150u, .gauge_flags = 0x0189u, .state = SBB_BATT_STATE_NORMAL,
    };
    static const uint8_t exp[] = {
        0x00, 0x00, 0x39, 0x00, 0x00, 0x10, 0x10,   // seq, battery, FPGA, MCU, protocol, len
        0x45, 0x23, 0x01, 0x00, 0x80, 0x0E, 0x06, 0xFF, 0x39, 0x80, 0x02, 0x7E, 0x04, 0x89, 0x01, 0x00,
    };
    uint8_t out[64];
    size_t len = sb_battery_encode_frame(out, sizeof(out), &r);
    check_bytes("battery frame", out, len, exp, sizeof(exp));
    CHECK(SB_BATTERY_FRAME_LEN == 23 && SB_BATTERY_LINK_FRAME_LEN == 47);
    CHECK(sb_battery_encode_frame(out, 22, &r) == 0);
    const sb_link_stats_t ls = { .ble_failures_or_drops = 1u, .fpga_records_dropped = 2u };
    len = sb_battery_encode_frame_ex(out, sizeof(out), &r, &ls);
    CHECK(len == 47 && out[3] == 0x10 && out[4] == 0x08 && out[6] == 40);
}

// ---------------------------------------------------------------------------
// Record vector replay.
//   v3 format (contract section 6): "R <hex>" one record per line, in stream order;
//     the stream is their concatenation, fed in 2024-byte reads; every record must come
//     out of the demux, in order per type, with identical fields.
//   legacy format (fpga_bringup/.../frames_vectors_esp.txt): "P <hex>" link payload plus
//     "C"/"U"/"E" expected CAN/UART/counter records.
// The replay FAILS on a file with nothing to compare (a format mismatch must never pass).
// ---------------------------------------------------------------------------

static size_t parse_hex(const char *line, uint8_t *out, size_t cap)
{
    size_t n = 0;
    unsigned v;
    int used;
    while (n < cap && sscanf(line, " %2x%n", &v, &used) == 1) {
        out[n++] = (uint8_t)v;
        line += used;
    }
    return n;
}

static int replay_vectors(const char *path)
{
    FILE *f = fopen(path, "r");
    char *line = NULL;
    size_t cap = 0;
    enum { T_CAN, T_UART, T_CTR, T_I2C, T_SPI, T_DIO };
    static uint8_t exp[6][16384][SB_LINK_REC_MAX_LEN];
    static uint8_t stream[1u << 20];
    size_t nexp[6] = {0}, got[6] = {0};
    size_t nstream = 0, np = 0, mism = 0, bad_lines = 0, nr = 0;
    sb_link_rec_parser_t p;

    if (f == NULL) {
        printf("vectors: FAIL - %s not found\n", path);
        return 1;
    }
    sb_link_rec_parser_init(&p);

    static sb_can_record_t cq[512];
    static sb_uart_record_t uq[1100];
    static sb_ctr_record_t kq[700];
    static sb_i2c_record_t iq[1100];
    static sb_spi_record_t sq[900];
    static sb_dio_record_t dq[900];

#define TYPE_OF(b0) ((b0) == 0xAA ? T_CAN : (b0) == 0xC5 ? T_UART : (b0) == 0xE7 ? T_CTR : \
                     (b0) == 0x1C ? T_I2C : (b0) == 0x5B ? T_SPI : T_DIO)
    // Compare one decoded record against the next expected raw record of its type.
    #define CMP(T, dec_fn, rec_t, q, i) do { \
        rec_t e_; \
        memset(&e_, 0, sizeof(e_)); \
        if (got[T] >= nexp[T] || !dec_fn(exp[T][got[T]], &e_) || memcmp(&e_, &q[i], sizeof(e_)) != 0) mism++; \
        got[T]++; \
    } while (0)

    for (int pass = 0; pass < 2; pass++) {
        // pass 0: collect; pass 1 (v3 only): feed the R stream.
        if (pass == 1 && nr == 0) break;
        rewind(f);
        while (getline(&line, &cap, f) > 0) {
            uint8_t r[64];
            if (pass == 0 && (line[0] == 'R' || line[0] == 'C' || line[0] == 'U' || line[0] == 'E') && line[1] == ' ') {
                const size_t n = parse_hex(line + 2, r, sizeof(r));
                const uint8_t want = sb_link_rec_len_for(n ? r[0] : 0);
                const bool letter_ok = line[0] == 'R' || (line[0] == 'C' && r[0] == 0xAA) ||
                                       (line[0] == 'U' && r[0] == 0xC5) || (line[0] == 'E' && r[0] == 0xE7);
                if (want == 0u || n != want || r[n - 1] != sb_link_rec_end_for(r[0]) || !letter_ok) {
                    bad_lines++;
                    continue;
                }
                const int t = TYPE_OF(r[0]);
                if (nexp[t] < 16384) memcpy(exp[t][nexp[t]++], r, n);
                if (line[0] == 'R') {
                    nr++;
                    if (nstream + n <= sizeof(stream)) { memcpy(&stream[nstream], r, n); nstream += n; }
                }
            } else if (pass == 0 && line[0] == 'P' && line[1] == ' ') {
                static uint8_t buf[8192];
                const size_t n = parse_hex(line + 2, buf, sizeof(buf));
                sb_link_rec_out_t out = { .can = cq, .can_cap = 512, .uart = uq, .uart_cap = 1100, .ctr = kq, .ctr_cap = 700,
                                          .i2c = iq, .i2c_cap = 1100, .spi = sq, .spi_cap = 900, .dio = dq, .dio_cap = 900 };
                np++;
                if (sb_link_rec_feed(&p, buf, n, &out) != n) mism++;
                for (size_t i = 0; i < out.can_n; i++) CMP(T_CAN, sb_can_rec_decode, sb_can_record_t, cq, i);
                for (size_t i = 0; i < out.uart_n; i++) CMP(T_UART, sb_uart_rec_decode, sb_uart_record_t, uq, i);
                for (size_t i = 0; i < out.ctr_n; i++) CMP(T_CTR, sb_ctr_rec_decode, sb_ctr_record_t, kq, i);
                if (out.i2c_n + out.spi_n + out.dio_n != 0u) mism++;   // legacy payload has none
            }
        }
        if (pass == 1 || nr == 0) break;
        // v3: replay the concatenated R records in read-sized chunks.
        sb_link_rec_parser_init(&p);
        for (size_t off = 0; off < nstream;) {
            const size_t n = (nstream - off > 2024u) ? 2024u : (nstream - off);
            sb_link_rec_out_t out = { .can = cq, .can_cap = 512, .uart = uq, .uart_cap = 1100, .ctr = kq, .ctr_cap = 700,
                                      .i2c = iq, .i2c_cap = 1100, .spi = sq, .spi_cap = 900, .dio = dq, .dio_cap = 900 };
            np++;
            if (sb_link_rec_feed(&p, &stream[off], n, &out) != n) mism++;
            for (size_t i = 0; i < out.can_n; i++) CMP(T_CAN, sb_can_rec_decode, sb_can_record_t, cq, i);
            for (size_t i = 0; i < out.uart_n; i++) CMP(T_UART, sb_uart_rec_decode, sb_uart_record_t, uq, i);
            for (size_t i = 0; i < out.ctr_n; i++) CMP(T_CTR, sb_ctr_rec_decode, sb_ctr_record_t, kq, i);
            for (size_t i = 0; i < out.i2c_n; i++) CMP(T_I2C, sb_i2c_rec_decode, sb_i2c_record_t, iq, i);
            for (size_t i = 0; i < out.spi_n; i++) CMP(T_SPI, sb_spi_rec_decode, sb_spi_record_t, sq, i);
            for (size_t i = 0; i < out.dio_n; i++) CMP(T_DIO, sb_dio_rec_decode, sb_dio_record_t, dq, i);
            off += n;
        }
        break;
    }
#undef CMP
#undef TYPE_OF
    free(line);
    fclose(f);
    size_t tot_exp = 0, tot_got = 0;
    bool all = true;
    for (int t = 0; t < 6; t++) {
        tot_exp += nexp[t];
        tot_got += got[t];
        if (got[t] != nexp[t]) all = false;
    }
    printf("vectors: %s (%s format)\n", path, nr ? "v3 R" : "legacy P/C/U/E");
    printf("vectors: %zu reads; expected CAN %zu UART %zu counter %zu I2C %zu SPI %zu DIO %zu; decoded "
           "%zu/%zu/%zu/%zu/%zu/%zu; %zu mismatches, %zu bad record lines, %u resyncs\n",
           np, nexp[0], nexp[1], nexp[2], nexp[3], nexp[4], nexp[5], got[0], got[1], got[2], got[3], got[4], got[5],
           mism, bad_lines, (unsigned)p.stats.resyncs);
    if (tot_exp == 0 || np == 0 || tot_got == 0) {
        printf("vectors: FAIL - zero records/payload (no R / C/U/E+P lines, or nothing decoded): wrong format?\n");
        return 1;
    }
    return (mism == 0 && bad_lines == 0 && all && p.stats.resyncs == 0) ? 0 : 1;
}

// The replay gate must not pass on nothing.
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
    fputs("E e7 00 00 00 00 01 00 00 00 64 00 7e\n", f);   // legacy record, but no P line
    fclose(f);
    CHECK(replay_vectors(path) == 1);

    f = fopen(path, "w");
    assert(f != NULL);
    fputs("R 5b 90 9f ff 00 2d c6 c0 08 b5\nR d1 01 00 00 00 3d 09 00 00 1d\n", f);   // v3: passes
    fclose(f);
    CHECK(replay_vectors(path) == 0);

    f = fopen(path, "w");
    assert(f != NULL);
    fputs("R 5b 90 9f ff 00 2d c6 c0 08 1d\n", f);          // SPI start, DIO end: bad line
    fclose(f);
    CHECK(replay_vectors(path) == 1);

    (void)remove(path);
    CHECK(replay_vectors(path) == 1);                       // missing file
}

int main(int argc, char **argv)
{
    test_decode();
    test_can_uart_encoders();
    test_dio_encoders();
    test_i2c_segments();
    test_spi_segments();
    test_demux_all_types();
    test_demux_resync();
    test_pipeline();
    test_loss_flags_not_stale();
    test_overflow_only();
    test_spi_mode_change_flushes();
    test_cont_pairing();
    test_header_selection_rules();
    test_wire_header_and_seq();
    test_battery_frame();
    test_replay_gate_fails_closed();
    for (int i = 1; i < argc; i++) {
        fails += replay_vectors(argv[i]);
    }
    if (fails != 0) {
        printf("%d FAILURE(S)\n", fails);
        return 1;
    }
    puts("PASS: record table/decoders, start-byte demux/resync, CAN/UART/DIO-8/counter TLVs, I2C+SPI segments "
         "(ack bitmap, rSTART, partial, cont split at frame-full, idle flush), pipeline order/overflow/refusal/filter, "
         "7-byte header + seq rule, battery helper, record vector replay; review fixes: stale/filtered/mode-change loss "
         "marks, overflow-only notification, SPI mode-change flush, cont_next/cont_prev pairing (T1/T2/T4, close group, "
         "property), protocol byte before SET_MODE + selected heartbeat MCU bits");
    return 0;
}
