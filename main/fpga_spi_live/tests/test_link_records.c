// Host test for the V5 record parser and TLV packet encoders
// (signalbench_link_records.c). Expected bytes are written by hand from
// V5_FPGA_SPEC sections 7, 7b, 8 and V5_MCU_APP_SPEC M7.
#include "signalbench_link_records.h"
#include "test_util.h"

static size_t feed_all(sb_link_rec_parser_t *p, const uint8_t *b, size_t n, sb_rec_t *q, size_t cap)
{
    size_t got = 0;
    CHECK_EQ(sb_link_rec_feed(p, b, n, q, cap, &got), n);
    return got;
}

static void test_can(void)
{
    // Extended ID 0x1ABCDEF0 & 29 bits, DLC 8, CRC OK + ACK OK, ts 0x00012345 us.
    const uint8_t rec[20] = {0xAA, 0x98, 0x1A, 0xBC, 0xDE, 0xF0, 0x08, 1, 2, 3, 4, 5, 6, 7, 8,
                             0x00, 0x01, 0x23, 0x45, 0x55};
    sb_can_record_t r;
    CHECK(sb_can_rec_decode(rec, &r));
    CHECK_EQ(r.id, 0x1ABCDEF0u & 0x1FFFFFFFu);
    CHECK_EQ(r.dlc, 8);
    CHECK_EQ(r.timestamp, 0x12345);
    uint8_t out[244];
    size_t n = 0;
    size_t len = sb_can_encode_frame(out, sizeof(out), &r, 1, 0, false, &n);
    const uint8_t exp[] = {0xFF, 0x00, 0x00, 0x03, 29,
                           0x40, 4, 0xF0, 0xDE, 0xBC, 0x1A, 0x41, 1, 8, 0x42, 8, 1, 2, 3, 4, 5, 6, 7, 8,
                           0x43, 2, 0x98, 0x00, 0x44, 4, 0x45, 0x23, 0x01, 0x00};
    CHECK_BYTES("CAN DLC 8", out, len, exp, sizeof(exp));
    CHECK_EQ(n, 1);

    // RTR with DLC 4: no 42; error code 2 sets capture error; dropped bit + link drop.
    sb_can_record_t rtr = r;
    rtr.flags = 0x40 | 0x02;
    rtr.dlc = 4;
    rtr.id = 0x123;
    rtr.dropped = true;
    len = sb_can_encode_frame(out, sizeof(out), &rtr, 1, 7, true, &n);
    const uint8_t exp2[] = {0xFF, 0x50, 0x40, 0x03, 23, 0x03, 2, 7, 0,
                            0x40, 4, 0x23, 0x01, 0, 0, 0x41, 1, 4, 0x43, 2, 0x42, 0x03,
                            0x44, 4, 0x45, 0x23, 0x01, 0x00};
    CHECK_BYTES("CAN RTR, overflow, error", out, len, exp2, sizeof(exp2));

    // Packing: 8 DLC-8 groups fit 244 with no overflow (5 + 8*29 = 237); a 9th does not.
    sb_can_record_t many[9];
    for (int i = 0; i < 9; i++) many[i] = r;
    len = sb_can_encode_frame(out, 244, many, 9, 0, false, &n);
    CHECK_EQ(n, 8);
    CHECK_EQ(len, 237);
    CHECK_EQ(sb_can_encode_frame(out, SB_CAN_FRAME_MIN_LEN - 1, many, 1, 0, false, &n), 0);
}

static void test_uart(void)
{
    // RX 'A' at ts 10000, TX bit 8 set + parity error, line bit 7.
    const uint8_t rx_rec[8] = {0xC5, 0x00, 0x41, 0x00, 0x00, 0x27, 0x10, 0x5A};
    const uint8_t tx_rec[8] = {0xC5, 0x85, 0x55, 0x00, 0x00, 0x27, 0x20, 0x5A};
    sb_uart_record_t a, b;
    CHECK(sb_uart_rec_decode(rx_rec, &a));
    CHECK(sb_uart_rec_decode(tx_rec, &b));
    CHECK_EQ(a.line, 0);
    CHECK_EQ(a.data, 0x41);
    CHECK_EQ(b.line, 1);
    CHECK_EQ(b.data, 0x155);
    CHECK(b.parity_err && !b.framing_err && !b.brk && !b.dropped);
    CHECK_EQ(b.timestamp, 10016);

    uint8_t out[244];
    size_t n = 0;
    sb_uart_record_t run[3] = {a, a, a};
    run[1].data = 'T';
    run[1].timestamp = 10087;   // one byte time at 115200 later
    run[2].line = 1;            // line change starts a new run
    run[2].data = 'x';
    run[2].timestamp = 10100;
    size_t len = sb_uart_encode_frame(out, sizeof(out), 115200, run, 3, 0, false, &n);
    const uint8_t exp[] = {0xFF, 0x00, 0x00, 0x04, 37,
                           0x52, 1, 0, 0x50, 4, 0x00, 0xC2, 0x01, 0x00, 0x54, 4, 0x10, 0x27, 0, 0, 0x51, 2, 'A', 'T',
                           0x52, 1, 1, 0x50, 4, 0x00, 0xC2, 0x01, 0x00, 0x54, 4, 0x74, 0x27, 0, 0, 0x51, 1, 'x'};
    CHECK_BYTES("UART two runs", out, len, exp, sizeof(exp));
    CHECK_EQ(n, 3);

    // 9-bit byte with parity error: 55 mask and 53 parity bit, ends the run, capture error.
    sb_uart_record_t p2[2] = {b, b};
    p2[1].parity_err = false;
    p2[1].data = 0x033;
    len = sb_uart_encode_frame(out, sizeof(out), 9600, p2, 2, 0, false, &n);
    const uint8_t exp2[] = {0xFF, 0x40, 0x00, 0x04, 42,
                            0x52, 1, 1, 0x50, 4, 0x80, 0x25, 0, 0, 0x54, 4, 0x20, 0x27, 0, 0, 0x51, 1, 0x55,
                            0x55, 1, 0x01, 0x53, 1, 0x08,
                            0x52, 1, 1, 0x50, 4, 0x80, 0x25, 0, 0, 0x54, 4, 0x20, 0x27, 0, 0, 0x51, 1, 0x33};
    CHECK_BYTES("UART 9-bit + parity", out, len, exp2, sizeof(exp2));

    // Gap rule: > 11 byte times at 9600 (11 * 10 / 9600 s = 11458 us) splits.
    sb_uart_record_t g[2] = {a, a};
    g[1].timestamp = a.timestamp + 11458;
    len = sb_uart_encode_frame(out, sizeof(out), 9600, g, 2, 0, false, &n);
    CHECK_EQ(out[4], 19);   // one run of 2 bytes
    g[1].timestamp = a.timestamp + 11460;
    len = sb_uart_encode_frame(out, sizeof(out), 9600, g, 2, 0, false, &n);
    CHECK_EQ(out[4], 36);   // two runs

    // Break + framing, dropped bit, link_dropped on the first run only.
    sb_uart_record_t e[3] = {a, a, a};
    e[0].brk = true; e[0].framing_err = true; e[0].data = 0;
    e[1].dropped = true;
    len = sb_uart_encode_frame(out, sizeof(out), 0, e, 3, 0, true, &n);
    const uint8_t exp3[] = {0xFF, 0x50, 0x40, 0x04, 43,
                            0x52, 1, 0, 0x50, 4, 0, 0, 0, 0, 0x54, 4, 0x10, 0x27, 0, 0, 0x51, 1, 0x00, 0x53, 1, 0x07,
                            0x52, 1, 0, 0x50, 4, 0, 0, 0, 0, 0x54, 4, 0x10, 0x27, 0, 0, 0x51, 2, 'A', 'A', 0x53, 1, 0x04};
    CHECK_BYTES("UART break/framing/loss", out, len, exp3, sizeof(exp3));

    // A full run: 222 bytes fit 244 (5 + 17 + 222).
    static sb_uart_record_t big[300];
    for (int i = 0; i < 300; i++) { big[i] = a; big[i].timestamp = 10000u + (uint32_t)i * 87u; }
    len = sb_uart_encode_frame(out, 244, 115200, big, 300, 0, false, &n);
    CHECK_EQ(n, 222);
    CHECK_EQ(len, 244);
}

static void test_dio(void)
{
    const uint8_t rec[8] = {0xD1, 0x7D, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1D};   // starting snapshot
    const uint8_t rec2[8] = {0xD1, 0x79, 0x04, 0x00, 0x01, 0x86, 0xA0, 0x1D};  // IDC3 fell at 100000 us
    sb_dio_record_t r[2];
    CHECK(sb_dio_rec_decode(rec, &r[0]));
    CHECK(sb_dio_rec_decode(rec2, &r[1]));
    uint8_t out[244];
    size_t n;
    size_t len = sb_dio_encode_frame(out, sizeof(out), r, 2, false, &n);
    const uint8_t exp[] = {0xFF, 0x00, 0x00, 0x02, 24,
                           0x30, 1, 0x7D, 0x31, 1, 0x00, 0x32, 4, 0, 0, 0, 0,
                           0x30, 1, 0x79, 0x31, 1, 0x04, 0x32, 4, 0xA0, 0x86, 0x01, 0x00};
    CHECK_BYTES("DIO snapshot + edge", out, len, exp, sizeof(exp));
    static sb_dio_record_t many[30];
    len = sb_dio_encode_frame(out, 244, many, 30, true, &n);
    CHECK_EQ(n, 19);   // (244 - 5) / 12
    CHECK_EQ(out[1], 0x10);
    CHECK_EQ(out[2], 0x40);
}

static void test_i2c(void)
{
    // Write to 0x50: 2 data bytes, address ACK + both ACKed, STOP, ts 0x01020304.
    // Record ACK is FPGA order: bit 8 address, bit 7 = data byte 0, bit 6 = data byte 1
    // (0x01C0). Decoded BLE ack is 0x0103 (bit k = data byte k).
    const uint8_t rec[20] = {0xB2, 0x20, 0x50, 2, 0x10, 0x20, 0, 0, 0, 0, 0, 0, 0x01, 0xC0,
                             0x01, 0x02, 0x03, 0x04, 0x00, 0x2B};
    sb_i2c_record_t r[2];
    CHECK(sb_i2c_rec_decode(rec, &r[0]));
    CHECK_EQ(r[0].addr, 0x50);
    CHECK_EQ(r[0].ack, 0x103);
    // Read from 0x50 with repeated START, 0 data bytes, address NACK.
    const uint8_t rec2[20] = {0xB2, 0xC0, 0x50, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x00, 0x00,
                              0, 0, 0, 9, 0x00, 0x2B};
    CHECK(sb_i2c_rec_decode(rec2, &r[1]));
    uint8_t out[244];
    size_t n;
    size_t len = sb_i2c_encode_frame(out, sizeof(out), r, 2, false, &n);
    const uint8_t exp[] = {0xFF, 0x00, 0x00, 0x00, 36,
                           0x20, 1, 0xA0, 0x21, 2, 0x10, 0x20, 0x22, 2, 0x03, 0x01, 0x23, 1, 0x20, 0x24, 4, 4, 3, 2, 1,
                           0x20, 1, 0xA1, 0x22, 2, 0x00, 0x00, 0x23, 1, 0x40, 0x24, 4, 9, 0, 0, 0};
    CHECK_BYTES("I2C write + read", out, len, exp, sizeof(exp));
    // Length clamp, CONT + dropped.
    uint8_t rec3[20];
    memcpy(rec3, rec, 20);
    rec3[1] = 0x0C;
    rec3[3] = 12;
    sb_i2c_record_t c;
    CHECK(sb_i2c_rec_decode(rec3, &c));
    CHECK_EQ(c.len, 8);
    len = sb_i2c_encode_frame(out, sizeof(out), &c, 1, false, &n);
    CHECK_EQ(len, 5 + 26);
    CHECK_EQ(out[5 + 3 + 10 + 4 + 2], 0x0C);
    CHECK_EQ(out[1], 0x10);
}

static void test_spi(void)
{
    uint8_t rec[24] = {0xA6, 0x80, 3, 0x9F, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xEF, 0x40, 0, 0, 0, 0, 0,
                       0, 0, 0x01, 0x00, 0x6A};
    sb_spi_record_t r[2];
    CHECK(sb_spi_rec_decode(rec, &r[0]));
    rec[1] = 0x40;   // CONT, CS not ended, 0 bytes
    rec[2] = 0;
    CHECK(sb_spi_rec_decode(rec, &r[1]));
    uint8_t out[244];
    size_t n;
    size_t len = sb_spi_encode_frame(out, sizeof(out), r, 2, false, &n);
    const uint8_t exp[] = {0xFF, 0x00, 0x00, 0x01, 32,
                           0x60, 3, 0x9F, 0, 0, 0x61, 3, 0xFF, 0xEF, 0x40, 0x62, 1, 0x80, 0x63, 4, 0x00, 0x01, 0, 0,
                           0x60, 0, 0x61, 0, 0x62, 1, 0x40, 0x63, 4, 0x00, 0x01, 0, 0};
    CHECK_BYTES("SPI transfer + empty CONT", out, len, exp, sizeof(exp));
    static sb_spi_record_t full[10];
    for (int i = 0; i < 10; i++) full[i].count = 8;
    len = sb_spi_encode_frame(out, 244, full, 10, false, &n);
    CHECK_EQ(n, 8);   // (244 - 5) / 29
    CHECK_EQ(len, 5 + 8 * 29);
}

static void test_parser(void)
{
    sb_link_rec_parser_t p;
    static sb_rec_t q[64];
    const uint8_t can[20] = {0xAA, 0, 0, 0, 1, 0x23, 2, 0xAA, 0x55, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0x55};
    const uint8_t uart[8] = {0xC5, 0x80, 0x5A, 0, 0, 0, 1, 0x5A};
    const uint8_t dio[8] = {0xD1, 1, 1, 0, 0, 0, 2, 0x1D};
    uint8_t i2c[20] = {0xB2, 0x20, 0x11, 0};
    i2c[19] = 0x2B;
    uint8_t spi[24] = {0xA6, 0x80, 1, 0x5A};
    spi[23] = 0x6A;
    uint8_t stream[200];
    size_t n = 0;
    memcpy(stream + n, can, 20); n += 20;
    memcpy(stream + n, uart, 8); n += 8;
    memcpy(stream + n, dio, 8); n += 8;
    memcpy(stream + n, i2c, 20); n += 20;
    memcpy(stream + n, spi, 24); n += 24;

    sb_link_rec_parser_init(&p);
    // Byte by byte (records straddle feeds).
    size_t got = 0;
    for (size_t i = 0; i < n; i++) CHECK_EQ(sb_link_rec_feed(&p, &stream[i], 1, q, 64, &got), 1);
    CHECK_EQ(got, 5);
    CHECK_EQ(q[0].kind, SB_REC_CAN);
    CHECK_EQ(q[0].u.can.id, 0x123);
    CHECK_EQ(q[1].kind, SB_REC_UART);
    CHECK_EQ(q[2].kind, SB_REC_DIO);
    CHECK_EQ(q[3].kind, SB_REC_I2C);
    CHECK_EQ(q[3].u.i2c.addr, 0x11);
    CHECK_EQ(q[4].kind, SB_REC_SPI);
    CHECK_EQ(p.stats.resyncs, 0);

    // Garbage in front and a corrupt record: resync to the next good one.
    uint8_t bad[60];
    size_t m = 0;
    bad[m++] = 0x00; bad[m++] = 0x13;
    memcpy(bad + m, uart, 8); m += 8;
    memcpy(bad + m, uart, 8); bad[m + 7] = 0x00; m += 8;   // wrong end marker
    memcpy(bad + m, dio, 8); m += 8;
    sb_link_rec_parser_init(&p);
    got = feed_all(&p, bad, m, q, 64);
    CHECK_EQ(got, 2);
    CHECK_EQ(q[0].kind, SB_REC_UART);
    CHECK_EQ(q[1].kind, SB_REC_DIO);
    CHECK_EQ(p.stats.resyncs, 1);
    CHECK(p.stats.skipped_bytes >= 2);

    // Mixed queue: one packet per kind run.
    uint8_t out[244];
    size_t packed;
    sb_link_rec_parser_init(&p);
    got = feed_all(&p, stream, n, q, 64);
    size_t len = sb_rec_encode_packet(out, sizeof(out), 9600, q, got, 0, false, &packed);
    CHECK_EQ(packed, 1);
    CHECK_EQ(out[3], 0x03);
    len = sb_rec_encode_packet(out, sizeof(out), 9600, &q[1], got - 1, 0, false, &packed);
    CHECK_EQ(packed, 1);
    CHECK_EQ(out[3], 0x04);
    CHECK_EQ(out[5 + 2], 1);   // TX line
    len = sb_rec_encode_packet(out, sizeof(out), 9600, &q[3], 2, 0, false, &packed);
    CHECK_EQ(out[3], 0x00);
    CHECK(len > 0);
    CHECK_EQ(sb_rec_transport(SB_REC_SPI), 0x01);
}

int main(void)
{
    test_can();
    test_uart();
    test_dio();
    test_i2c();
    test_spi();
    test_parser();
    return test_summary("test_link_records");
}
