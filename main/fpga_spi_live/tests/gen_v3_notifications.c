// gen_v3_notifications: protocol v3 golden notification vectors (contract section 6).
//
//   gen_v3_notifications <records.txt> <notifications.txt>          write the file
//   gen_v3_notifications --check <records.txt> <notifications.txt>  regenerate in memory,
//                                       require a byte-identical file and run the checks
//
// Input: "R <hex>" record lines in stream order (validation/vectors/v3_records.txt from the
// FPGA testbench, or this repo's vectors/v3_records_esp.txt). "# esp ..." comment
// directives (see vectors/mk_v3_records_esp.py) steer the ESP-side simulation; without
// any "# esp read" directive the stream is cut into reads of at most one 2048-byte SPI
// read's payload (2024 bytes), at record boundaries.
//
// The records run through the firmware's own record pipeline (signalbench_rec_pipeline.c:
// parser, encoders, I2C/SPI segment assembly, Overflow accounting) and the firmware's
// seq rule (sb_wire_send_with_seq: stamp after prepare_notification, advance only on an
// accepted send). Time: before each read the pipeline is polled at the read's first
// record timestamp (idle flush, as the firmware's 10 ms poll does), and the read itself
// is processed at its last record timestamp (FPGA us / 1000 as ESP ms).
//
// Output: "N <hex>" per notification, each preceded by "# expect <decoded meaning>"
// (independent decoder, v3_decode.h). Deliberate test cases, each announced by a
// "# note" line: heartbeats (protocol FF, before protocol selection); one seq gap (the
// second heartbeat, accepted by the stack, is withheld as if lost in the air, so no
// record data is hidden); one BLE refusal
// (no seq advance, same records resent); one unknown TLV (0x7E) injected for receivers
// to skip; and two malformed notifications marked "# expect reject".
// After the rejects ("# esp rejects"), the contract section 4 clarification cases
// (2026-11-01): data before SET_MODE with its real protocol byte and MCU err FF; a
// heartbeat after selection with real MCU bits; overflow-only notifications as protocol
// FF (nothing selected) and as the selected protocol; empty cont_prev closing groups
// before an I2C rSTART and an SPI CS fall; an SPI segment that starts mid-CS. Their seq
// continues after the earlier lines. The generator fails if any of them is missing.
//
// Checks (--check and on every write): every N line except the rejects decodes; every
// reject is rejected; the decoded totals (CAN groups, UART bytes, DIO samples, counter
// samples, I2C bytes, SPI bytes, overflow) equal what the input records carry,
// including the withheld notification.

#define _POSIX_C_SOURCE 200809L

#include "signalbench_rec_pipeline.h"
#include "../../signalbench_wire_format.h"
#include "v3_decode.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GAP_SEQ          1u      // this seq (the second heartbeat) is accepted but withheld
#define READ_PAYLOAD_MAX 2024u   // 2048-byte read - 24 bytes of frame overhead
#define MAX_RECORDS      65536u
#define OUT_CAP          (4u * 1024u * 1024u)
#define BATTERY_PCT      85u

typedef enum {
    EV_REC, EV_READ, EV_DROPPED, EV_BAUD, EV_SPI_CFG, EV_REFUSE,
    EV_REJECTS, EV_UNSELECTED, EV_SELECT, EV_MCU, EV_HEARTBEAT,
} ev_kind_t;

typedef struct {
    ev_kind_t kind;
    uint8_t len;
    uint8_t b[SB_LINK_REC_MAX_LEN];
    uint32_t a, v;
} event_t;

static event_t s_ev[MAX_RECORDS];
static size_t s_nev;
static char s_out[OUT_CAP];
static size_t s_out_len;
static sb_rec_pipe_t s_pipe;

static struct {
    uint16_t seq;
    uint32_t baud[4];
    uint8_t spi_cfg;
    bool received;               // a SET_MODE succeeded (else MCU err FF, all forwarded)
    uint8_t selected;            // SET_MODE transport, 0xFF = all
    uint8_t mcu;                 // current MCU error bits (send-path status)
    bool rejects_done;
    unsigned cases;              // section 4 clarification cases written (see the notes)
    bool refuse_next;
    bool unknown_done;
    bool gap_done;
    bool gap_pending;            // the next written line follows the withheld one
    v3_counts_t totals;
    unsigned written, bad;
    uint8_t last[SB_WIRE_MAX_FRAME_LEN];
    size_t last_len;
} G;

static void out(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    const int n = vsnprintf(s_out + s_out_len, OUT_CAP - s_out_len, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= OUT_CAP - s_out_len) {
        fprintf(stderr, "output buffer full\n");
        exit(2);
    }
    s_out_len += (size_t)n;
}

static void add_counts(const v3_counts_t *c)
{
    G.totals.can_groups += c->can_groups;
    G.totals.uart_bytes += c->uart_bytes;
    G.totals.dio_samples += c->dio_samples;
    G.totals.ctr_samples += c->ctr_samples;
    G.totals.i2c_groups += c->i2c_groups;
    G.totals.i2c_bytes += c->i2c_bytes;
    G.totals.spi_groups += c->spi_groups;
    G.totals.spi_bytes += c->spi_bytes;
    G.totals.unknown_tlvs += c->unknown_tlvs;
    G.totals.overflow += c->overflow;
}

static void write_n(const uint8_t *p, size_t len)
{
    out("N");
    for (size_t i = 0; i < len; i++) out(" %02x", p[i]);
    out("\n");
}

// Section 4 clarification cases (written after the rejects), checked to be present.
enum {
    CASE_DATA_UNSELECTED = 1u << 0,   // data, real protocol byte, MCU err FF
    CASE_HB_SELECTED     = 1u << 1,   // heartbeat after selection, real MCU bits
    CASE_OVF_ONLY_FF     = 1u << 2,   // overflow-only, protocol FF
    CASE_OVF_ONLY_PROTO  = 1u << 3,   // overflow-only, selected protocol
    CASE_I2C_CLOSE       = 1u << 4,   // empty I2C cont_prev group, then an rSTART group
    CASE_SPI_CLOSE       = 1u << 5,   // empty SPI cont_prev group, then a cs_start group
    CASE_SPI_MID_CS      = 1u << 6,   // SPI cont_next group without cs_start
    CASE_ALL             = 0x7Fu,
};

static void classify(const uint8_t *p, size_t len)
{
    const uint8_t proto = p[SB_WIRE_PROTOCOL_OFFSET], mcu = p[SB_WIRE_MCU_ERR_OFFSET];
    if (proto == 0xFFu && len == SB_WIRE_HEADER_LEN && mcu != 0xFFu) G.cases |= CASE_HB_SELECTED;
    if (len == SB_WIRE_HEADER_LEN + 4u && p[7] == 0x03u) G.cases |= (proto == 0xFFu) ? CASE_OVF_ONLY_FF : CASE_OVF_ONLY_PROTO;
    if (proto != 0xFFu && len > SB_WIRE_HEADER_LEN && mcu == 0xFFu) G.cases |= CASE_DATA_UNSELECTED;
    int prev_close = 0;   // 1 = the previous group was an empty I2C / SPI cont_prev closing group
    size_t nbytes = 0;
    for (size_t i = SB_WIRE_HEADER_LEN; i + 2u <= len; i += 2u + p[i + 1u]) {
        const uint8_t ty = p[i], v = (p[i + 1u] > 0u) ? p[i + 2u] : 0u;
        if (ty == 0x14u || ty == 0x23u) nbytes = 0;
        if (ty == 0x10u || ty == 0x11u || ty == 0x20u) nbytes += (ty == 0x10u) ? 1u : p[i + 1u];
        if (ty == 0x13u) {
            if (prev_close && (v & 0x02u) != 0u) G.cases |= CASE_I2C_CLOSE;
            prev_close = (v == 0x80u && nbytes == 0u);
        } else if (ty == 0x22u) {
            if (prev_close && (v & 0x04u) != 0u) G.cases |= CASE_SPI_CLOSE;
            if ((v & 0x10u) != 0u && (v & 0x84u) == 0u) G.cases |= CASE_SPI_MID_CS;
            prev_close = ((v & 0xFCu) == 0x80u && nbytes == 0u);
        }
    }
}

// Write one accepted notification with its decoded meaning.
static void emit_line(const uint8_t *p, size_t len, const char *extra)
{
    char text[4096], why[160];
    v3_text_t t = {text, sizeof(text), 0};
    v3_counts_t c;
    text[0] = '\0';
    if (!v3_decode(p, len, &t, &c, why, sizeof(why))) {
        fprintf(stderr, "generated notification rejected by the decoder: %s\n", why);
        G.bad++;
    }
    add_counts(&c);
    if (G.rejects_done) classify(p, len);
    out("# expect %s%s\n", text, extra != NULL ? extra : "");
    write_n(p, len);
    memcpy(G.last, p, len);
    G.last_len = len;
    G.written++;
}

// The BLE stack, as seen by sb_wire_send_with_seq().
static bool stack_tx(void *ctx, const uint8_t *pkt, size_t len)
{
    (void)ctx;
    if (G.refuse_next) {
        G.refuse_next = false;
        out("# note: BLE refused the next notification (no ESP_OK): seq stays %u, the same records are resent\n",
            (unsigned)sb_wire_get_seq(pkt));
        return false;
    }
    if (!G.gap_done && sb_wire_get_seq(pkt) == GAP_SEQ) {
        v3_counts_t c;
        G.gap_done = true;
        G.gap_pending = true;
        (void)v3_decode(pkt, len, NULL, &c, NULL, 0);
        add_counts(&c);   // its records are part of the input totals
        out("# note: seq %u (a heartbeat) was accepted by the stack (ESP_OK) and lost in the air: deliberately\n"
            "# note: withheld, so the next notification shows a gap of 1 ((seq - last - 1) & 0xFFFF = 1)\n", GAP_SEQ);
        return true;
    }
    char extra[96] = "";
    if (G.gap_pending) {
        G.gap_pending = false;
        snprintf(extra, sizeof(extra), "  [gap=1: seq %u missing]", GAP_SEQ);
    }
    emit_line(pkt, len, extra);
    return true;
}

// The firmware's sb_ble_send_data_stream(), minus the radio checks.
static bool io_tx(void *ctx, const uint8_t *pkt, size_t len)
{
    (void)ctx;
    uint8_t packet[SB_WIRE_MAX_FRAME_LEN];
    const sb_wire_status_t status = {.battery_pct = BATTERY_PCT, .fpga_errors = 0, .mcu_errors = G.mcu};
    if (len > sizeof(packet)) return false;
    memcpy(packet, pkt, len);
    if (!sb_wire_prepare_notification(packet, len, G.received, &status)) {
        fprintf(stderr, "prepare_notification refused a pipeline notification\n");
        G.bad++;
        return false;
    }
    // Inject one unknown TLV (0x7E) into the first DIO notification with room for it.
    if (!G.unknown_done && packet[SB_WIRE_PROTOCOL_OFFSET] == SB_DIO_TRANSPORT && len + 5u <= SB_WIRE_MAX_FRAME_LEN &&
        !G.refuse_next && G.seq != GAP_SEQ) {
        static const uint8_t unk[5] = {0x7E, 0x03, 0x01, 0x02, 0x03};
        memcpy(&packet[len], unk, sizeof(unk));
        len += sizeof(unk);
        packet[SB_WIRE_LENGTH_OFFSET] = (uint8_t)(len - SB_WIRE_HEADER_LEN);
        G.unknown_done = true;
        out("# note: unknown TLV 7E 03 01 02 03 appended by the vector tool: receivers skip it (FSR-APP-001)\n");
    }
    return sb_wire_send_with_seq(packet, len, &G.seq, stack_tx, NULL);
}

static bool io_ready(void *ctx) { (void)ctx; return true; }
static size_t io_max_len(void *ctx) { (void)ctx; return SB_WIRE_MAX_FRAME_LEN; }
// The firmware's sb_ble_control_transport_forwarded() / sb_ble_control_get_protocol().
static bool io_forwarded(void *ctx, uint8_t protocol)
{
    (void)ctx;
    return !G.received || G.selected == 0xFFu || G.selected == protocol;
}
static uint8_t io_selected(void *ctx) { (void)ctx; return G.received ? G.selected : 0xFFu; }

static void pipe_send(uint32_t now_ms)
{
    const sb_rec_pipe_io_t io = {
        .tx = io_tx, .ready = io_ready, .max_len = io_max_len, .forwarded = io_forwarded,
        .selected = io_selected, .baud = G.baud, .spi_mode = (uint8_t)(G.spi_cfg & 0x03u),
    };
    for (unsigned tries = 0; !sb_rec_pipe_send(&s_pipe, now_ms, &io); tries++) {
        if (tries > 4u) {
            fprintf(stderr, "pipeline send keeps failing (mtu_too_small=%u)\n", (unsigned)s_pipe.stats.mtu_too_small);
            G.bad++;
            return;
        }
    }
}

static uint32_t rec_ts_us(const event_t *e)
{
    const uint8_t *b = e->b;
    switch (b[0]) {
    case SB_CAN_REC_START:  return 0u;   // CAN ts is in bit times: no us information
    case SB_UART_REC_START: return ((uint32_t)b[3] << 24) | ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 8) | b[6];
    case SB_CTR_REC_START:  return ((uint32_t)b[6] << 24) | ((uint32_t)b[7] << 16) | ((uint32_t)b[8] << 8) | b[9];
    case SB_I2C_REC_START:  return ((uint32_t)b[3] << 24) | ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 8) | b[6];
    case SB_SPI_REC_START:
    case SB_DIO_REC_START:  return ((uint32_t)b[4] << 24) | ((uint32_t)b[5] << 16) | ((uint32_t)b[6] << 8) | b[7];
    default:                return 0u;
    }
}

static size_t parse_hex(const char *s, uint8_t *b, size_t cap)
{
    size_t n = 0;
    unsigned v;
    int used;
    while (n < cap && sscanf(s, " %2x%n", &v, &used) == 1) {
        b[n++] = (uint8_t)v;
        s += used;
    }
    return n;
}

static int load(const char *path)
{
    FILE *f = fopen(path, "r");
    char *line = NULL;
    size_t cap = 0;
    bool any_read = false;
    unsigned bad = 0;

    if (f == NULL) {
        fprintf(stderr, "%s: cannot open\n", path);
        return 1;
    }
    while (getline(&line, &cap, f) > 0 && s_nev < MAX_RECORDS - 1u) {
        event_t *e = &s_ev[s_nev];
        memset(e, 0, sizeof(*e));
        unsigned a = 0, v = 0;
        if (line[0] == 'R' && line[1] == ' ') {
            uint8_t b[64];
            const size_t n = parse_hex(line + 2, b, sizeof(b));
            const uint8_t want = sb_link_rec_len_for(n > 0 ? b[0] : 0);
            if (want == 0u || n != want) { bad++; continue; }
            e->kind = EV_REC;
            e->len = (uint8_t)n;
            memcpy(e->b, b, n);
        } else if (strncmp(line, "# esp read", 10) == 0) {
            e->kind = EV_READ;
            any_read = true;
        } else if (sscanf(line, "# esp dropped %u", &v) == 1) {
            e->kind = EV_DROPPED; e->v = v;
        } else if (sscanf(line, "# esp baud %u %u", &a, &v) == 2 && a < 4u) {
            e->kind = EV_BAUD; e->a = a; e->v = v;
        } else if (sscanf(line, "# esp spi_cfg %u", &v) == 1) {
            e->kind = EV_SPI_CFG; e->v = v;
        } else if (strncmp(line, "# esp refuse", 12) == 0) {
            e->kind = EV_REFUSE;
        } else if (strncmp(line, "# esp rejects", 13) == 0) {
            e->kind = EV_REJECTS;
        } else if (strncmp(line, "# esp unselected", 16) == 0) {
            e->kind = EV_UNSELECTED;
        } else if (sscanf(line, "# esp select %u", &v) == 1 && (v <= 4u || v == 255u)) {
            e->kind = EV_SELECT; e->v = v;
        } else if (sscanf(line, "# esp mcu %x", &v) == 1 && v <= 0xFEu) {
            e->kind = EV_MCU; e->v = v;
        } else if (strncmp(line, "# esp heartbeat", 15) == 0) {
            e->kind = EV_HEARTBEAT;
        } else {
            continue;
        }
        s_nev++;
    }
    free(line);
    fclose(f);
    if (bad != 0u) {
        fprintf(stderr, "%s: %u malformed R lines\n", path, bad);
        return 1;
    }
    if (!any_read) {
        // FPGA testbench file: cut into reads at record boundaries.
        static event_t tmp[MAX_RECORDS];
        size_t m = 0, bytes = 0;
        for (size_t i = 0; i < s_nev && m < MAX_RECORDS - 2u; i++) {
            if (s_ev[i].kind == EV_REC && bytes + s_ev[i].len > READ_PAYLOAD_MAX) {
                tmp[m++] = (event_t){.kind = EV_READ};
                bytes = 0;
            }
            if (s_ev[i].kind == EV_REC) bytes += s_ev[i].len;
            tmp[m++] = s_ev[i];
        }
        memcpy(s_ev, tmp, m * sizeof(event_t));
        s_nev = m;
    }
    if (s_nev == 0 || s_ev[s_nev - 1u].kind != EV_READ) {
        s_ev[s_nev++] = (event_t){.kind = EV_READ};
    }
    return 0;
}

// Two malformed notifications: receivers must reject both. They reuse the last accepted
// notification and the next (unadvanced) seq.
static void write_rejects(void)
{
    G.rejects_done = true;
    uint8_t m[SB_WIRE_MAX_FRAME_LEN];
    char why[160];
    memcpy(m, G.last, G.last_len);
    sb_wire_stamp_seq(m, G.seq);
    m[SB_WIRE_LENGTH_OFFSET] = (uint8_t)(m[SB_WIRE_LENGTH_OFFSET] + 1u);
    if (v3_decode(m, G.last_len, NULL, NULL, why, sizeof(why))) G.bad++;
    out("# note: malformed copy of the previous notification: len byte one too large\n");
    out("# expect reject: %s (FSR-APP-002)\n", why);
    write_n(m, G.last_len);

    static const uint8_t overrun[] = {0x00, 0x00, BATTERY_PCT, 0x00, 0x00, 0x04, 0x05, 0x52, 0x01, 0x03, 0x51, 0x05};
    memcpy(m, overrun, sizeof(overrun));
    sb_wire_stamp_seq(m, G.seq);
    if (v3_decode(m, sizeof(overrun), NULL, NULL, why, sizeof(why))) G.bad++;
    out("# note: malformed UART notification: TLV 51 claims 5 bytes, none remain\n");
    out("# expect reject: %s (FSR-APP-002)\n", why);
    write_n(m, sizeof(overrun));
}

static int generate(const char *records_path)
{
    v3_counts_t expect_counts = {0};
    uint32_t pending_drop = 0, last_ms = 0;
    uint8_t stream[8192];

    memset(&G, 0, sizeof(G));
    G.baud[0] = G.baud[1] = G.baud[2] = 9600u;
    G.baud[3] = 115200u;
    sb_rec_pipe_init(&s_pipe);
    s_out_len = 0;

    out("# SignalBench protocol v3 BLE notifications (docs/PROTOCOL_V3_CONTRACT.md section 4/6).\n");
    out("# Generated by main/fpga_spi_live/tests/gen_v3_notifications from %s\n", records_path);
    out("# through the firmware record pipeline. One line per notification: \"N <hex>\", preceded by\n");
    out("# \"# expect <decoded meaning>\". Header: seq(LE16) batt fpga_err mcu_err protocol len.\n");
    out("# Status used: battery %u %%, no FPGA/MCU errors, SET_MODE 0xFF (all protocols forwarded).\n", BATTERY_PCT);
    out("# Initial live bauds 9600/9600/9600/115200, spi_cfg 0. Receivers reset their seq tracker here (connect).\n");

    // Heartbeats before any protocol is selected: protocol FF, len 0, MCU err FF. The
    // second one (seq GAP_SEQ) is the deliberately lost notification.
    out("# note: heartbeats every ~1 s while no protocol is selected\n");
    for (unsigned h = 0; h < 2u; h++) {
        uint8_t hb[SB_WIRE_HEADER_LEN];
        const sb_wire_status_t st = {.battery_pct = BATTERY_PCT};
        if (!sb_wire_write_header(hb, sizeof(hb), SB_BUS_NONE, 0) ||
            !sb_wire_prepare_notification(hb, sizeof(hb), false, &st) ||
            !sb_wire_send_with_seq(hb, sizeof(hb), &G.seq, stack_tx, NULL)) {
            G.bad++;
        }
    }
    out("# note: SET_MODE 0xFF: all protocols selected and forwarded\n");
    G.received = true;
    G.selected = 0xFFu;
    bool clarified = false;

    size_t start = 0;
    for (size_t i = 0; i < s_nev; i++) {
        const event_t *e = &s_ev[i];
        switch (e->kind) {
        case EV_DROPPED: pending_drop += e->v; expect_counts.overflow += e->v; break;
        case EV_BAUD:    G.baud[e->a] = e->v; out("# note: FPGA confirmed UART ch%u = %u baud (SET_BAUD)\n", e->a, e->v); break;
        case EV_SPI_CFG: G.spi_cfg = (uint8_t)e->v; out("# note: FPGA confirmed spi_cfg %u (SET_SPI_CFG)\n", e->v); break;
        case EV_REFUSE:  G.refuse_next = true; break;
        case EV_REJECTS:
            pipe_send(last_ms + 1000u);               // idle: flush every open segment
            if (sb_rec_pipe_queued(&s_pipe) != 0u || sb_rec_pipe_pending(&s_pipe) != 0u) G.bad++;
            last_ms += 1000u;
            write_rejects();
            out("# note: contract section 4 clarification cases (2026-11-01) follow; seq continues\n");
            clarified = true;
            break;
        case EV_UNSELECTED:
            G.received = false;
            G.selected = 0xFFu;
            out("# note: no protocol selected (as after a new connection; seq continues so the file stays one\n"
                "# note: tracker run): data keeps its real protocol byte, MCU err FF\n");
            break;
        case EV_SELECT:
            G.received = true;
            G.selected = (uint8_t)e->v;
            if (e->v == 255u) out("# note: SET_MODE 0xFF: all protocols selected and forwarded\n");
            else out("# note: SET_MODE %u: only protocol %02X forwarded; overflow-only notifications use it\n", e->v, e->v);
            break;
        case EV_MCU:
            G.mcu = (uint8_t)e->v;
            out("# note: send-path MCU error bits now %02X\n", e->v);
            break;
        case EV_HEARTBEAT: {
            uint8_t hb[SB_WIRE_HEADER_LEN];
            const sb_wire_status_t st = {.battery_pct = BATTERY_PCT, .mcu_errors = G.mcu};
            out("# note: nothing sent for ~1 s: heartbeat (protocol FF, len 0)%s\n",
                G.received ? ", selected: real MCU bits" : ", nothing selected: MCU err FF");
            if (!sb_wire_write_header(hb, sizeof(hb), SB_BUS_NONE, 0) ||
                !sb_wire_prepare_notification(hb, sizeof(hb), G.received, &st) ||
                !sb_wire_send_with_seq(hb, sizeof(hb), &G.seq, stack_tx, NULL)) {
                G.bad++;
            }
            break;
        }
        case EV_REC:     break;
        case EV_READ: {
            size_t n = 0;
            uint32_t first_ms = 0, end_ms = 0;
            bool have_ts = false;
            for (size_t k = start; k < i; k++) {
                if (s_ev[k].kind != EV_REC) continue;
                const event_t *r = &s_ev[k];
                const uint32_t ts = rec_ts_us(r);
                if (ts != 0u) {
                    if (!have_ts) first_ms = ts / 1000u;
                    end_ms = ts / 1000u;
                    have_ts = true;
                }
                memcpy(&stream[n], r->b, r->len);
                n += r->len;
                switch (r->b[0]) {
                case SB_CAN_REC_START:  expect_counts.can_groups++; break;
                case SB_UART_REC_START: expect_counts.uart_bytes++; break;
                case SB_DIO_REC_START:  expect_counts.dio_samples++; break;
                case SB_CTR_REC_START:  expect_counts.ctr_samples++; break;
                case SB_I2C_REC_START:
                    if ((r->b[1] & (SB_I2C_REC_F_VALID | SB_I2C_REC_F_PARTIAL)) != 0u) expect_counts.i2c_bytes++;
                    break;
                case SB_SPI_REC_START:
                    if ((r->b[1] & SB_SPI_REC_F_VALID) != 0u ||
                        ((r->b[1] & SB_SPI_REC_F_PARTIAL) != 0u && r->b[8] >= 1u && r->b[8] <= 7u)) expect_counts.spi_bytes++;
                    break;
                default: break;
                }
            }
            if (!have_ts) { first_ms = last_ms; end_ms = last_ms; }
            if (first_ms < last_ms) first_ms = last_ms;
            if (end_ms < first_ms) end_ms = first_ms;
            pipe_send(first_ms);                      // the firmware's poll between reads
            if (!sb_rec_pipe_ingest(&s_pipe, stream, n, pending_drop, false, end_ms)) G.bad++;
            pending_drop = 0;
            pipe_send(end_ms);
            last_ms = end_ms;
            start = i + 1u;
            break;
        }
        default: break;
        }
    }
    // Final idle: flush every open segment.
    pipe_send(last_ms + 1000u);
    if (sb_rec_pipe_queued(&s_pipe) != 0u || sb_rec_pipe_pending(&s_pipe) != 0u) G.bad++;
    if (!G.rejects_done) write_rejects();
    if (clarified && G.cases != CASE_ALL) {
        fprintf(stderr, "section 4 clarification cases missing: have %02X of %02X\n", G.cases, (unsigned)CASE_ALL);
        G.bad++;
    }

    // Round trip: everything the records carried reached the notifications exactly once.
    const v3_counts_t *t = &G.totals;
    out("# totals: notifications=%u (+1 withheld heartbeat, +2 rejects) can=%u uart_bytes=%u dio=%u counter=%u "
        "i2c_bytes=%u i2c_groups=%u spi_bytes=%u spi_groups=%u overflow=%u unknown_tlv=%u\n",
        G.written, t->can_groups, t->uart_bytes, t->dio_samples, t->ctr_samples, t->i2c_bytes, t->i2c_groups,
        t->spi_bytes, t->spi_groups, t->overflow, t->unknown_tlvs);
    if (t->can_groups != expect_counts.can_groups || t->uart_bytes != expect_counts.uart_bytes ||
        t->dio_samples != expect_counts.dio_samples || t->ctr_samples != expect_counts.ctr_samples ||
        t->i2c_bytes != expect_counts.i2c_bytes || t->spi_bytes != expect_counts.spi_bytes ||
        t->overflow != expect_counts.overflow) {
        fprintf(stderr, "round trip mismatch: records carried can=%u uart=%u dio=%u ctr=%u i2c=%u spi=%u ovf=%u\n",
                expect_counts.can_groups, expect_counts.uart_bytes, expect_counts.dio_samples,
                expect_counts.ctr_samples, expect_counts.i2c_bytes, expect_counts.spi_bytes, expect_counts.overflow);
        G.bad++;
    }
    if (!G.gap_done || !G.unknown_done) {
        fprintf(stderr, "deliberate cases missing: gap=%d unknown=%d\n", G.gap_done, G.unknown_done);
        G.bad++;
    }
    fprintf(stderr, "gen_v3_notifications: %u notifications, %u+%u+%u+%u+%u+%u (CAN groups, UART bytes, DIO, counter, "
            "I2C bytes, SPI bytes), %u problems\n", G.written, t->can_groups, t->uart_bytes, t->dio_samples,
            t->ctr_samples, t->i2c_bytes, t->spi_bytes, G.bad);
    return G.bad == 0u ? 0 : 1;
}

int main(int argc, char **argv)
{
    const bool check = argc == 4 && strcmp(argv[1], "--check") == 0;
    if (!(argc == 3 || check)) {
        fprintf(stderr, "usage: %s [--check] <records.txt> <notifications.txt>\n", argv[0]);
        return 2;
    }
    const char *rec_path = argv[check ? 2 : 1];
    const char *out_path = argv[check ? 3 : 2];
    if (load(rec_path) != 0) return 1;
    if (generate(rec_path) != 0) return 1;

    if (check) {
        FILE *f = fopen(out_path, "r");
        static char file[OUT_CAP];
        size_t n = 0;
        if (f == NULL) { fprintf(stderr, "%s: cannot open\n", out_path); return 1; }
        n = fread(file, 1, sizeof(file), f);
        fclose(f);
        if (n != s_out_len || memcmp(file, s_out, n) != 0) {
            fprintf(stderr, "FAIL: %s differs from the regenerated vectors (run `make vectors`)\n", out_path);
            return 1;
        }
        printf("PASS: %s matches the pipeline output (%u notifications incl. heartbeat; seq gap, refusal, unknown TLV, 2 rejects%s)\n",
               out_path, G.written, G.rejects_done && G.cases == CASE_ALL ?
               "; section 4 cases: data before SET_MODE, selected heartbeat, overflow-only FF + protocol, "
               "I2C/SPI closing groups, SPI mid-CS" : "");
        return 0;
    }
    FILE *f = fopen(out_path, "w");
    if (f == NULL || fwrite(s_out, 1, s_out_len, f) != s_out_len || fclose(f) != 0) {
        fprintf(stderr, "%s: write failed\n", out_path);
        return 1;
    }
    printf("wrote %s (%u notifications)\n", out_path, G.written);
    return 0;
}
