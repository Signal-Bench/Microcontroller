#pragma once

// Protocol v3 notification decoder for the host tests and the vector generator.
// Written from docs/PROTOCOL_V3_CONTRACT.md section 4, independently of the encoders:
// it validates the header and TLV framing the way a receiver must (FSR-APP-001 skip
// unknown types, FSR-APP-002 reject TLV overrun / len mismatch) and prints a one-line
// decoded meaning. Header-only; every function is static.

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    // Counts of decoded items, for round-trip checks against the input records.
    unsigned can_groups, uart_bytes, dio_samples, ctr_samples;
    unsigned i2c_groups, i2c_bytes, spi_groups, spi_bytes;
    unsigned unknown_tlvs;
    unsigned overflow;   // sum of Overflow TLV values
} v3_counts_t;

typedef struct {
    char *buf;
    size_t cap;
    size_t len;
} v3_text_t;

static void v3_put(v3_text_t *t, const char *fmt, ...)
{
    va_list ap;
    if (t == NULL || t->len >= t->cap) return;
    va_start(ap, fmt);
    const int n = vsnprintf(t->buf + t->len, t->cap - t->len, fmt, ap);
    va_end(ap);
    if (n > 0) t->len += (size_t)n;
    if (t->len >= t->cap) t->len = t->cap - 1u;
}

static uint32_t v3_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static const char *v3_proto_name(uint8_t p)
{
    switch (p) {
    case 0x00: return "I2C";
    case 0x01: return "SPI";
    case 0x02: return "DIO";
    case 0x03: return "CAN";
    case 0x04: return "UART";
    case 0xFF: return "none";
    default:   return "?";
    }
}

static void v3_hex(v3_text_t *t, const uint8_t *p, size_t n)
{
    for (size_t i = 0; i < n; i++) v3_put(t, i ? " %02X" : "%02X", p[i]);
}

static void v3_flags(v3_text_t *t, uint8_t v, const char *const names[8])
{
    bool any = false;
    for (unsigned b = 0; b < 8u; b++) {
        if ((v & (1u << b)) != 0u && names[b] != NULL) {
            v3_put(t, "%s%s", any ? "|" : "", names[b]);
            any = true;
        }
    }
    if (!any) v3_put(t, "-");
}

static const char *const k_i2c_st[8] = {"start", "rstart", "stop", "timeout", "cont_next", "dropped", "partial", "cont_prev"};
static const char *const k_spi_st[8] = {NULL, NULL, "cs_start", "cs_end", "cont_next", "dropped", "partial", "cont_prev"};

// Decode one notification. Returns true when a receiver must accept it; on false,
// `why` (if non-NULL) names the rejection. `t` receives the meaning (may be NULL).
static bool v3_decode(const uint8_t *n, size_t len, v3_text_t *t, v3_counts_t *c, char *why, size_t why_cap)
{
#define V3_REJECT(...) do { if (why) snprintf(why, why_cap, __VA_ARGS__); return false; } while (0)
    v3_counts_t dummy;
    if (c == NULL) c = &dummy;
    memset(c, 0, sizeof(*c));
    if (n == NULL || len < 7u) V3_REJECT("shorter than the 7-byte header");
    if (len > 244u) V3_REJECT("longer than 244 bytes");
    if (n[6] != len - 7u) V3_REJECT("len %u != notification length - 7 (%u)", n[6], (unsigned)(len - 7u));
    const uint16_t seq = (uint16_t)(n[0] | (n[1] << 8));
    const uint8_t proto = n[5];
    if (n[2] > 100u && n[2] != 0xFFu) V3_REJECT("battery %u out of range", n[2]);
    v3_put(t, "seq=%u batt=", seq);
    if (n[2] == 0xFFu) v3_put(t, "unknown"); else v3_put(t, "%u%%", n[2]);
    v3_put(t, " fpga_err=%02X mcu_err=%02X proto=%s len=%u", n[3], n[4], v3_proto_name(proto), n[6]);
    if (proto == 0xFFu && len == 7u) {
        v3_put(t, " | heartbeat");
        return true;
    }
    v3_put(t, " |");

    // First pass: framing only (a receiver rejects the whole notification on overrun).
    for (size_t i = 7u; i < len;) {
        if (i + 2u > len || i + 2u + n[i + 1u] > len) V3_REJECT("TLV 0x%02X at offset %u overruns len", n[i], (unsigned)i);
        i += 2u + n[i + 1u];
    }

    // Second pass: meaning. Groups are announced by their first TLV (40 CAN, 52 UART,
    // 14 I2C, 23 SPI); 30/31 DIO are single TLVs.
    unsigned i2c_nbytes = 0;   // bytes in the current I2C group (address + data)
    bool open = false;         // a "{" group is open
    for (size_t i = 7u; i < len; i += 2u + n[i + 1u]) {
        const uint8_t ty = n[i], ln = n[i + 1u];
        const uint8_t *v = &n[i + 2u];
        // A group runs from its first TLV (40 CAN, 52 UART, 14 I2C, 23 SPI) to the next
        // group start or stand-alone TLV.
        const bool member = (ty >= 0x41u && ty <= 0x44u) || (ty == 0x50u) || (ty == 0x51u) || (ty == 0x53u) ||
                            (ty == 0x54u) || (ty >= 0x10u && ty <= 0x13u) || (ty >= 0x20u && ty <= 0x22u) || ty == 0x24u;
        if (open && !member) {
            v3_put(t, "}");
            open = false;
        }
        if (ty == 0x40u || ty == 0x52u || ty == 0x14u || ty == 0x23u) {
            open = true;
        }
        switch (ty) {
        case 0x03:
            if (ln != 2u) V3_REJECT("overflow TLV length %u", ln);
            c->overflow += (unsigned)(v[0] | (v[1] << 8));
            v3_put(t, " overflow=%u", (unsigned)(v[0] | (v[1] << 8)));
            break;
        // CAN
        case 0x40: if (ln != 4u) V3_REJECT("CAN id length"); c->can_groups++; v3_put(t, " can{id=0x%X", v3_le32(v)); break;
        case 0x41: if (ln != 1u) V3_REJECT("CAN dlc length"); v3_put(t, " dlc=%u", v[0]); break;
        case 0x42: v3_put(t, " data="); v3_hex(t, v, ln); break;
        case 0x43: if (ln != 2u) V3_REJECT("CAN status length"); v3_put(t, " flags=%02X st=%02X", v[0], v[1]); break;
        case 0x44: if (ln != 4u) V3_REJECT("CAN ts length"); v3_put(t, " ts=%u", v3_le32(v)); break;
        // UART
        case 0x52: if (ln != 1u) V3_REJECT("UART chan length"); v3_put(t, " uart{ch=%u", v[0]); break;
        case 0x50: if (ln != 4u) V3_REJECT("UART baud length"); v3_put(t, " baud=%u", v3_le32(v)); break;
        case 0x54: if (ln != 4u) V3_REJECT("UART ts length"); v3_put(t, " ts=%u", v3_le32(v)); break;
        case 0x51: c->uart_bytes += ln; v3_put(t, " data="); v3_hex(t, v, ln); break;
        case 0x53: if (ln != 1u) V3_REJECT("UART status length"); v3_put(t, " st=%02X", v[0]); break;
        // I2C
        case 0x14: if (ln != 4u) V3_REJECT("I2C ts length"); c->i2c_groups++; i2c_nbytes = 0;
                   v3_put(t, " i2c{ts=%u", v3_le32(v)); break;
        case 0x10: if (ln != 1u) V3_REJECT("I2C addr length"); i2c_nbytes++; c->i2c_bytes++;
                   v3_put(t, " addr=0x%02X%s", v[0] >> 1, (v[0] & 1u) ? "R" : "W"); break;
        case 0x11: i2c_nbytes += ln; c->i2c_bytes += ln; v3_put(t, " data="); v3_hex(t, v, ln); break;
        case 0x12:
            if (ln != (i2c_nbytes + 7u) / 8u) V3_REJECT("I2C ack bitmap length %u for %u bytes", ln, i2c_nbytes);
            v3_put(t, " ack=");
            for (unsigned b = 0; b < i2c_nbytes; b++) v3_put(t, "%c", ((v[b / 8u] >> (b % 8u)) & 1u) ? 'A' : 'N');
            // Zero-byte group (STOP-only, or an empty cont_prev closing group): "ack=" stays
            // empty so a parser still sees the group, e.g. i2c{ts=.. ack= st=cont_prev}.
            break;
        case 0x13: if (ln != 1u) V3_REJECT("I2C status length"); v3_put(t, " st="); v3_flags(t, v[0], k_i2c_st); break;
        // SPI
        case 0x23: if (ln != 4u) V3_REJECT("SPI ts length"); c->spi_groups++; v3_put(t, " spi{ts=%u", v3_le32(v)); break;
        case 0x20: c->spi_bytes += ln; v3_put(t, " mosi="); v3_hex(t, v, ln); break;
        case 0x21: v3_put(t, " miso="); v3_hex(t, v, ln); break;
        case 0x22: if (ln != 1u) V3_REJECT("SPI status length");
                   v3_put(t, " mode=%u st=", (unsigned)((v[0] & 1u) | (v[0] & 2u))); v3_flags(t, v[0], k_spi_st); break;
        case 0x24: if (ln != 1u) V3_REJECT("SPI nbits length"); v3_put(t, " (last byte nbits=%u)", v[0]); break;
        // DIO
        case 0x30:
            if (ln != 7u) V3_REJECT("DIO sample length %u", ln);
            c->dio_samples++;
            v3_put(t, " dio{levels=%02X changed=%02X ts=%u%s%s}", v[1], v[2], v3_le32(&v[3]),
                   (v[0] & 1u) ? " heartbeat" : "", (v[0] & 2u) ? " dropped" : "");
            break;
        case 0x31:
            if (ln != 10u) V3_REJECT("counter length %u", ln);
            c->ctr_samples++;
            v3_put(t, " ctr{level=%u glitch=%u rise=%u ts=%u%s}", v[0] & 1u, v[1], v3_le32(&v[2]), v3_le32(&v[6]),
                   (v[0] & 2u) ? " dropped" : "");
            break;
        default:
            c->unknown_tlvs++;
            v3_put(t, " unknown{type=0x%02X len=%u: skipped}", ty, ln);
            break;
        }
    }
    if (open) v3_put(t, "}");
    return true;
#undef V3_REJECT
}
