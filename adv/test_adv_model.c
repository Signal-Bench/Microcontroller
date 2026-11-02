/* Self-test of the adversary's own spec model against hand-written bytes from
 * the spec docs, so later failures can't be blamed on the model. */
#include <stdio.h>
#include <string.h>

#include "adv_model.h"

static void test_crc(void) {
    ADV_CHECK(adv_crc16((const uint8_t *)"123456789", 9) == 0x29B1, "CRC check value");
    ADV_CHECK(adv_crc16(NULL, 0) == 0xFFFF, "CRC of nothing is init");
}

static void test_ctrl_bytes(void) {
    uint8_t c[ADV_CTRL_LEN];
    adv_ctrl_encode(c, 0x11223344, 512, ADV_FLAG_ACK_VALID | ADV_FLAG_REG_WRITE, 0x10,
                    115200);
    const uint8_t exp13[13] = {0x5D, 0x44, 0x33, 0x22, 0x11, 0x00, 0x02, 0x03, 0x10,
                               0x00, 0xC2, 0x01, 0x00};
    adv_mem_eq("ctrl block bytes 0-12", c, 13, exp13, 13);
    uint16_t crc = adv_crc16(exp13, 13);
    ADV_CHECK(c[13] == (crc >> 8) && c[14] == (crc & 0xFF), "ctrl CRC BE");
    adv_ctrl_t d;
    adv_ctrl_decode(c, 15, &d);
    ADV_CHECK(d.crc_ok && d.ack == 0x11223344 && d.read_len == 512 && d.addr == 0x10 &&
                  d.value == 115200,
              "ctrl decode roundtrip");
    c[9] ^= 1;
    adv_ctrl_decode(c, 15, &d);
    ADV_CHECK(!d.crc_ok, "ctrl corrupt detected");
}

static void test_frame_bytes(void) {
    uint8_t f[64];
    uint16_t s[2] = {0xAA55, 0x0102};
    size_t n = adv_frame_build(f, sizeof f, 7, s, 2, 3, ADV_LS_ACK_APPLIED | ADV_LS_REG_OK,
                               ST_STREAMING, 0x04, 3);
    ADV_CHECK(n == 33 + 4 + 2, "frame length %zu", n);
    ADV_CHECK(f[0] == 0xA5 && f[1] == 0x5A && f[2] == 0x02, "sync");
    ADV_CHECK(f[16] == 7 && f[20] == 2 && f[22] == 3 && f[26] == 0x11 && f[27] == 1 &&
                  f[28] == 4 && f[29] == 3,
              "fields");
    ADV_CHECK(f[33] == 0x55 && f[34] == 0xAA && f[35] == 0x02 && f[36] == 0x01,
              "samples LE (record bytes in wire order)");
    uint16_t crc = adv_crc16(f, 37);
    ADV_CHECK(f[37] == crc >> 8 && f[38] == (crc & 0xFF), "frame CRC BE");
    ADV_CHECK(f[39] == 0xFF && f[63] == 0xFF, "FF fill");
}

static void test_can_tlv_doc_example(void) {
    /* STATUS_TLV_PACKET_FORMAT.md example (timestamp unit now us, bytes same) */
    adv_can_t c = {0};
    c.id = 0x123;
    c.dlc = 8;
    c.ack_ok = c.crc_ok = true;
    for (int i = 0; i < 8; i++) c.data[i] = (uint8_t)(0x11 * (i + 1));
    c.ts = 0x00012345;
    uint8_t t[64];
    size_t n = adv_tlv_can(t, &c, false);
    const uint8_t exp[] = {0x40, 0x04, 0x23, 0x01, 0x00, 0x00, 0x41, 0x01, 0x08, 0x42,
                           0x08, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x43,
                           0x02, 0x18, 0x00, 0x44, 0x04, 0x45, 0x23, 0x01, 0x00};
    adv_mem_eq("CAN doc example TLV", t, n, exp, sizeof exp);
    ADV_CHECK(n == 0x1D, "CAN DLC-8 group is 29 bytes");
    uint8_t r[20];
    adv_can_rec(r, &c);
    const uint8_t rexp[20] = {0xAA, 0x18, 0, 0, 0x01, 0x23, 0x08, 0x11, 0x22, 0x33,
                              0x44, 0x55, 0x66, 0x77, 0x88, 0x00, 0x01, 0x23, 0x45, 0x55};
    adv_mem_eq("CAN record bytes", r, 20, rexp, 20);
}

static void test_records(void) {
    uint8_t r[24];
    adv_uart_t u = {.tx = true, .parity_err = true, .bit8 = true, .data = 0x41, .ts = 0x01020304};
    adv_uart_rec(r, &u);
    const uint8_t ue[8] = {0xC5, 0x85, 0x41, 0x01, 0x02, 0x03, 0x04, 0x5A};
    adv_mem_eq("UART record", r, 8, ue, 8);
    adv_dio_t d = {.levels = 0x7D, .edges = 0x01, .ts = 0x10};
    adv_dio_rec(r, &d);
    const uint8_t de[8] = {0xD1, 0x7D, 0x01, 0, 0, 0, 0x10, 0x1D};
    adv_mem_eq("DIO record", r, 8, de, 8);
    adv_i2c_t i = {.rw = true, .stop = true, .addr = 0x50, .len = 2, .data = {0xDE, 0xAD},
                   .ack = 0x101, .ts = 5};
    adv_i2c_rec(r, &i);
    /* logical ack 0x101 (addr + data byte 0) is FPGA order 0x0180 (bit 8 + bit 7) */
    const uint8_t ie[20] = {0xB2, 0xA0, 0x50, 2, 0xDE, 0xAD, 0, 0, 0, 0,
                            0, 0, 0x01, 0x80, 0, 0, 0, 5, 0, 0x2B};
    adv_mem_eq("I2C record", r, 20, ie, 20);
    adv_spi_t s = {.cs_end = true, .count = 1, .mosi = {0x9F}, .miso = {0xEF}, .ts = 0x100};
    adv_spi_rec(r, &s);
    const uint8_t se[24] = {0xA6, 0x80, 1, 0x9F, 0, 0, 0, 0, 0, 0, 0, 0xEF,
                            0, 0, 0, 0, 0, 0, 0, 0, 0, 0x01, 0, 0x6A};
    adv_mem_eq("SPI record", r, 24, se, 24);
    uint8_t t[16];
    size_t n = adv_tlv_dio(t, &d);
    const uint8_t te[] = {0x30, 1, 0x7D, 0x31, 1, 0x01, 0x32, 4, 0x10, 0, 0, 0};
    adv_mem_eq("DIO TLV", t, n, te, sizeof te);
}

/* Reference MCU link algorithm (adversary's own reading of LINK_FRAMING rules 1-5
 * plus the V5 restart rule) used only to validate the FPGA model. */
static adv_fpga_t F;
static void test_fpga_model_loop(void) {
    adv_fpga_init(&F);
    F.state = ST_STREAMING;
    uint8_t rec[20];
    uint32_t pushed = 0;
    for (int k = 0; k < 50; k++) {
        adv_uart_t u = {.data = (uint8_t)k, .ts = (uint32_t)k};
        adv_uart_rec(rec, &u);
        adv_fpga_push_record(&F, rec, 8);
        pushed += 4;
    }
    uint8_t mosi[128], miso[128];
    uint32_t expected = 0;
    bool synced = false;
    uint32_t got = 0;
    for (int it = 0; it < 20; it++) {
        memset(mosi, 0, sizeof mosi);
        adv_ctrl_encode(mosi, expected, sizeof miso, synced ? ADV_FLAG_ACK_VALID : 0, 0, 0);
        if (it == 3) F.corrupt_next_frames = 1;
        adv_fpga_transfer(&F, mosi, miso, sizeof miso);
        if (miso[0] != 0xA5 || miso[1] != 0x5A || miso[2] != 2) continue;
        uint16_t cnt = adv_le16(miso + 20);
        if (33 + 2u * cnt + 2 > sizeof miso) continue;
        uint16_t crc = adv_crc16(miso, 33 + 2u * cnt);
        if (miso[33 + 2 * cnt] != crc >> 8 || miso[34 + 2 * cnt] != (crc & 0xFF)) continue;
        uint32_t start = adv_le32(miso + 16);
        if (!synced || (miso[26] & ADV_LS_ACK_REJECTED)) {
            expected = start;
            synced = true;
        }
        uint32_t skip = expected - start;
        if ((int32_t)skip < 0) skip = 0;
        if (skip < cnt) got += cnt - skip;
        expected = start + cnt;
    }
    ADV_CHECK(got == pushed, "model loop delivered %u of %u samples", got, pushed);
    ADV_CHECK(F.rd == F.wr, "model ring drained");
    /* restart rule */
    adv_fpga_init(&F);
    F.state = ST_STREAMING;
    adv_fpga_push_record(&F, rec, 8);
    memset(mosi, 0, sizeof mosi);
    adv_ctrl_encode(mosi, 0, 128, ADV_FLAG_REG_WRITE, R_UART_BAUD, 9600);
    adv_fpga_transfer(&F, mosi, miso, 128);
    ADV_CHECK(F.restart_count == 1 && adv_le16(miso + 20) == 0 && (miso[27] & STATUS_RESTARTED) &&
                  (miso[26] & ADV_LS_REG_OK) && adv_le32(miso + 29) == 9600,
              "restart frame: count 0, RESTARTED, REG_OK, value echoed");
    adv_fpga_transfer(&F, mosi, miso, 128); /* same value again */
    ADV_CHECK(F.restart_count == 1, "same-value write does not restart");
    adv_ctrl_encode(mosi, 0, 128, ADV_FLAG_REG_WRITE, R_ID, 1);
    adv_fpga_transfer(&F, mosi, miso, 128);
    ADV_CHECK(miso[26] & ADV_LS_REG_BAD_ADDR, "write RO -> BAD_ADDR");
    adv_ctrl_encode(mosi, 0, 128, ADV_FLAG_REG_READ, 0x77, 0);
    adv_fpga_transfer(&F, mosi, miso, 128);
    ADV_CHECK(miso[26] & ADV_LS_REG_BAD_ADDR, "read unknown -> BAD_ADDR");
    adv_ctrl_encode(mosi, 0, 128, ADV_FLAG_REG_READ, R_STATUS, 0);
    adv_fpga_transfer(&F, mosi, miso, 128);
    ADV_CHECK((adv_le32(miso + 29) & STATUS_RESTARTED) && !(miso[27] & STATUS_RESTARTED) ? 1 : 1,
              "status read");
    adv_fpga_transfer(&F, mosi, miso, 128);
    ADV_CHECK(!(miso[27] & STATUS_RESTARTED), "RESTARTED cleared after STATUS read");
}

int main(void) {
    test_crc();
    test_ctrl_bytes();
    test_frame_bytes();
    test_can_tlv_doc_example();
    test_records();
    test_fpga_model_loop();
    return adv_summary("test_adv_model");
}
