/*
 * mcu-adversary: check the MCU's published BLE vectors (v5-vectors/mcu/ files)
 * with the adversary's own decoder: header rules, whole TLVs, group-start tags
 * per protocol, known tags only, timestamps LE, C/R pairing.
 * Usage: test_adv_vectors <file>...
 */
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adv_model.h"

static int hexval(int c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1; /* lowercase is not allowed by the README */
}

static size_t parse_hex(const char *s, uint8_t *out, size_t max, bool *ok) {
    size_t n = 0;
    *ok = true;
    while (*s && *s != '\n' && *s != '\r') {
        int a = hexval(s[0]), b = s[1] ? hexval(s[1]) : -1;
        if (a < 0 || b < 0 || n >= max) {
            *ok = false;
            return n;
        }
        out[n++] = (uint8_t)(a * 16 + b);
        s += 2;
    }
    return n;
}

static bool tag_known(uint8_t proto, uint8_t t) {
    if (t == 0x03) return proto == P_CAN || proto == P_UART; /* Overflow TLV */
    switch (proto) {
    case P_I2C: return t >= 0x20 && t <= 0x24;
    case P_SPI: return t >= 0x60 && t <= 0x63;
    case P_DIO: return t >= 0x30 && t <= 0x32;
    case P_CAN: return t >= 0x40 && t <= 0x44;
    case P_UART: return t >= 0x50 && t <= 0x55;
    default: return true;
    }
}
static uint8_t group_start(uint8_t proto) {
    switch (proto) {
    case P_I2C: return 0x20;
    case P_SPI: return 0x60;
    case P_DIO: return 0x30;
    case P_CAN: return 0x40;
    case P_UART: return 0x52;
    default: return 0;
    }
}
/* fixed value lengths from the spec (0 = variable) */
static int fixed_len(uint8_t proto, uint8_t t) {
    if (proto == P_CAN) return t == 0x40 ? 4 : t == 0x41 ? 1 : t == 0x43 ? 2 : t == 0x44 ? 4 : 0;
    if (proto == P_UART) return t == 0x52 ? 1 : t == 0x50 ? 4 : t == 0x54 ? 4 : t == 0x53 ? 1 : 0;
    if (proto == P_DIO) return t == 0x30 ? 1 : t == 0x31 ? 1 : t == 0x32 ? 4 : 0;
    if (proto == P_I2C) return t == 0x24 ? 4 : 0;
    if (proto == P_SPI) return t == 0x63 ? 4 : 0;
    return 0;
}

static void check_file(const char *path) {
    FILE *f = fopen(path, "r");
    ADV_CHECK(f != NULL, "open %s", path);
    if (!f) return;
    char line[4096];
    int ln = 0, nd = 0;
    uint8_t lastc[64];
    size_t nlastc = 0;
    while (fgets(line, sizeof line, f)) {
        ln++;
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r' || line[0] == 0) continue;
        bool ok;
        uint8_t b[512];
        ADV_CHECK((line[0] == 'D' || line[0] == 'C' || line[0] == 'R') && line[1] == ' ',
                  "%s:%d: line kind must be 'D ', 'C ' or 'R '", path, ln);
        size_t n = parse_hex(line + 2, b, sizeof b, &ok);
        ADV_CHECK(ok, "%s:%d: bad hex (uppercase, 2 chars per byte)", path, ln);
        if (!ok) continue;
        if (line[0] == 'C') {
            memcpy(lastc, b, n < 64 ? n : 64);
            nlastc = n;
            ADV_CHECK(n >= 1 && n <= 20, "%s:%d: command length %zu (1-20)", path, ln, n);
            continue;
        }
        if (line[0] == 'R') {
            /* 0D GET_CAPTURE_STATUS success is 3 + 12 data bytes (lead decision: STATUS, REC_BYTES, ERR_CNT). */
            ADV_CHECK(n >= 3 && n <= 15, "%s:%d: reply length %zu (3-15)", path, ln, n);
            if (nlastc >= 2 && n >= 2)
                ADV_CHECK(b[0] == (lastc[0] | 0x80) && b[1] == lastc[1], "%s:%d: reply %02X %02X does not match command %02X %02X",
                          path, ln, b[0], b[1], lastc[0], lastc[1]);
            else if (nlastc == 1 && n >= 2)
                ADV_CHECK(b[0] == 0x82 && b[1] == 0, "%s:%d: legacy selector reply", path, ln);
            ADV_CHECK(n < 3 || b[2] <= 6, "%s:%d: reply status %02X not 00-06", path, ln, b[2]);
            nlastc = 0;
            continue;
        }
        nd++;
        adv_ble_t h;
        const char *why;
        ok = adv_ble_parse(b, n, &h, &why);
        ADV_CHECK(ok, "%s:%d: header: %s", path, ln, why ? why : "");
        if (!ok) continue;
        ADV_CHECK(n <= 244, "%s:%d: notification %zu B > 244", path, ln, n);
        if (h.proto == 0xFF || h.len == 0) continue;
        adv_tlv_t t[128];
        int k = adv_tlv_split(h.payload, h.len, t, 128);
        ADV_CHECK(k > 0, "%s:%d: payload not whole TLVs", path, ln);
        if (k <= 0) continue;
        uint8_t gs = group_start(h.proto);
        ADV_CHECK(t[0].tag == gs || t[0].tag == 0x03, "%s:%d: first TLV %02X, want group start %02X", path, ln, t[0].tag, gs);
        for (int i = 0; i < k && i < 128; i++) {
            ADV_CHECK(tag_known(h.proto, t[i].tag), "%s:%d: tag %02X unknown for protocol %02X", path, ln, t[i].tag, h.proto);
            int fl = fixed_len(h.proto, t[i].tag);
            ADV_CHECK(!fl || t[i].len == fl, "%s:%d: tag %02X len %d want %d", path, ln, t[i].tag, t[i].len, fl);
            if (h.proto == P_CAN && t[i].tag == 0x41) {
                ADV_CHECK(t[i].val[0] <= 8, "%s:%d: CAN DLC %d > 8", path, ln, t[i].val[0]);
                bool rtr = false;
                int dlc = t[i].val[0], has42 = 0;
                for (int j = i + 1; j < k && t[j].tag != 0x40; j++) {
                    if (t[j].tag == 0x42) has42 = t[j].len;
                    if (t[j].tag == 0x43) rtr = t[j].val[0] & 0x40;
                }
                ADV_CHECK(rtr || dlc == 0 ? has42 == 0 : has42 == dlc, "%s:%d: CAN 42 length %d vs DLC %d rtr %d",
                          path, ln, has42, dlc, rtr);
            }
            if (h.proto == P_CAN && t[i].tag == 0x40)
                ADV_CHECK(adv_le32(t[i].val) <= 0x1FFFFFFF, "%s:%d: CAN ID > 29 bits", path, ln);
            if (h.proto == P_DIO && t[i].tag == 0x30)
                ADV_CHECK(!(t[i].val[0] & 0x02), "%s:%d: DIO bit 1 (IDC2) set", path, ln);
            if (h.proto == P_I2C && t[i].tag == 0x21) ADV_CHECK(t[i].len <= 8, "%s:%d: I2C 21 len %d > 8", path, ln, t[i].len);
            if (h.proto == P_SPI && (t[i].tag == 0x60 || t[i].tag == 0x61))
                ADV_CHECK(t[i].len <= 8, "%s:%d: SPI len %d > 8", path, ln, t[i].len);
        }
    }
    fclose(f);
    printf("  %s: %d data lines checked\n", path, nd);
}

int main(int argc, char **argv) {
    for (int i = 1; i < argc; i++) check_file(argv[i]);
    if (argc < 2) printf("no vector files given\n");
    return adv_summary("test_adv_vectors");
}
