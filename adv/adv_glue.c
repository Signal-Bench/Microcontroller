/*
 * mcu-adversary: adv_mcu.h mapped onto the builder's firmware.
 *  - link tests drive the whole sb_v5_engine (link v2 + register controller +
 *    record parser); delivered data = the records the engine queues, re-encoded
 *    with the adversary's own record encoders (byte-exact for CAN/UART);
 *  - register ops go in as controller commands (SET_MODE / SET_SETTING /
 *    GET_SETTING), as the BLE command path does;
 *  - record/TLV tests feed sb_link_rec_feed and encode with sb_rec_encode_packet;
 *  - command tests run sb_ctl_dispatch with a platform whose fpga_cmd runs the
 *    engine against the adversary's FPGA model until the command finishes.
 * Names from notes/v5team/mcu-builder.md and the public headers only.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adv_mcu.h"
#include "signalbench_v5_engine.h"
#include "signalbench_ble_control_proto.h"

#define GLUE_MAX_READ SB_V5_MAX_READ

static sb_v5_engine_t E;
static size_t E_len;
static bool E_init;
static int op_state; /* 0 none, 1 running */
static int op_result;
static uint32_t op_value;
static uint8_t op_kind;

static void eng_init(size_t read_len) {
    if (read_len > GLUE_MAX_READ) read_len = GLUE_MAX_READ;
    sb_v5_engine_init(&E, read_len);
    E_len = read_len;
    E_init = true;
}

/* BLE packet collection (as the firmware sender: header ORed with the status snapshot) */
static bool ble_mode;
static ad_pkt_t PK[4096];
static int npk;
static void collect_packets(void) {
    for (;;) {
        uint8_t out[256];
        size_t nrec = 0;
        size_t n = sb_v5_engine_next_packet(&E, out, 244, &nrec);
        if (n == 0) break;
        uint8_t f = 0, m = 0;
        sb_v5_engine_status(&E, &f, &m);
        out[1] |= f;
        out[2] |= m;
        if (npk < (int)(sizeof PK / sizeof PK[0])) {
            memcpy(PK[npk].b, out, n);
            PK[npk].n = n;
            npk++;
        }
        sb_v5_engine_packet_sent(&E, nrec);
    }
}
static int take_packets(ad_pkt_t *p, int max) {
    int n = npk < max ? npk : max;
    memcpy(p, PK, (size_t)n * sizeof PK[0]);
    if (n < npk) memmove(PK, PK + n, (size_t)(npk - n) * sizeof PK[0]);
    npk -= n;
    return n;
}
void ad_link_ble(bool on) { ble_mode = on; npk = 0; }
int ad_link_packets(ad_pkt_t *p, int max) { return take_packets(p, max); }
int ad_cmd_packets(ad_pkt_t *p, int max) { return take_packets(p, max); }
void ad_status(uint8_t *f, uint8_t *m) { sb_v5_engine_status(&E, f, m); }

/* records the engine queued -> bytes, then drop them from the queue */
static void drain_queue(uint8_t *data, size_t *dn) {
    if (ble_mode) {
        collect_packets();
        return;
    }
    for (size_t i = 0; i < E.q_n; i++) {
        const sb_rec_t *r = &E.q[(E.q_head + i) % SB_V5_QCAP];
        uint8_t b[24];
        size_t n = 0;
        switch (r->kind) {
        case SB_REC_CAN: {
            adv_can_t c = {0};
            uint8_t f = r->u.can.flags;
            c.ide = f >> 7 & 1; c.rtr = f >> 6 & 1; c.overload = f >> 5 & 1; c.ack_ok = f >> 4 & 1;
            c.crc_ok = f >> 3 & 1; c.err = f & 7;
            c.id = r->u.can.id; c.dlc = r->u.can.dlc; c.dropped = r->u.can.dropped;
            memcpy(c.data, r->u.can.data, 8); c.ts = r->u.can.timestamp;
            adv_can_rec(b, &c);
            n = 20;
            break;
        }
        case SB_REC_UART: {
            adv_uart_t u = {.tx = r->u.uart.line, .framing = r->u.uart.framing_err, .brk = r->u.uart.brk,
                            .dropped = r->u.uart.dropped, .parity_err = r->u.uart.parity_err,
                            .bit8 = (r->u.uart.data >> 8) & 1, .data = (uint8_t)r->u.uart.data,
                            .ts = r->u.uart.timestamp};
            adv_uart_rec(b, &u);
            n = 8;
            break;
        }
        default:
            fprintf(stderr, "glue: unexpected record kind %u in link test\n", r->kind);
            break;
        }
        if (data && dn) {
            memcpy(data + *dn, b, n);
            *dn += n;
        }
    }
    sb_v5_engine_discard(&E);
}

/* ================= link ================= */
void ad_link_init(void) {
    eng_init(512);
    ble_mode = false;
    npk = 0;
    op_state = 0;
    op_result = 0;
}

/* tests vary read_len per transfer; the engine reads it from e->read_len */
static void set_len(size_t read_len) {
    if (read_len > GLUE_MAX_READ) read_len = GLUE_MAX_READ;
    E.read_len = read_len;
    E_len = read_len;
}

void ad_link_ctrl(uint8_t *mosi, size_t read_len) {
    set_len(read_len);
    memset(mosi, 0, read_len);
    sb_v5_engine_build_tx(&E, mosi);
}

void ad_link_stream(bool on) {
    sb_ctl_cmd_t c;
    memset(&c, 0, sizeof c);
    c.request_id = 1;
    c.opcode = SB_CTL_OP_STREAM_ENABLE;
    c.enable = on;
    op_kind = 1;
    sb_ctl_status_t s = sb_fctl_cmd_begin(&E.ctl, &c);
    op_state = s == SB_CTL_ST_OK;
    op_result = s == SB_CTL_ST_OK ? 0 : -1;
}

static void poll_op(void) {
    if (op_state != 1) return;
    uint8_t d[16];
    size_t dl = 0;
    int r = sb_fctl_cmd_finish(&E.ctl, d, &dl);
    if (r == SB_FCTL_PENDING) return;
    op_state = 0;
    op_result = r == SB_CTL_ST_OK ? 1 : -1;
    if (r == SB_CTL_ST_OK && op_kind == 2 && dl >= 4) op_value = adv_le32(d);
}

bool ad_link_rx(const uint8_t *miso, size_t read_len, uint8_t *data, size_t *dn) {
    set_len(read_len);
    bool more = false;
    bool ok = sb_v5_engine_on_rx(&E, miso, &more);
    drain_queue(data, dn);
    poll_op();
    return ok;
}

void ad_link_reg_write(uint8_t addr, uint32_t value) {
    sb_ctl_cmd_t c;
    memset(&c, 0, sizeof c);
    c.request_id = 1;
    if (addr == R_PROTO_SEL) {
        c.opcode = SB_CTL_OP_SET_MODE;
        c.transport = (uint8_t)value;
    } else {
        c.opcode = SB_CTL_OP_SET_SETTING;
        c.setting = addr;
        c.value = value;
    }
    op_kind = 1;
    op_value = value;
    sb_ctl_status_t s = sb_fctl_cmd_begin(&E.ctl, &c);
    if (s != SB_CTL_ST_OK) {
        op_state = 0;
        op_result = -1;
    } else {
        op_state = 1;
        op_result = 0;
    }
}

void ad_link_reg_read(uint8_t addr) {
    sb_ctl_cmd_t c;
    memset(&c, 0, sizeof c);
    c.request_id = 1;
    c.opcode = SB_CTL_OP_GET_SETTING;
    c.setting = addr;
    op_kind = 2;
    sb_ctl_status_t s = sb_fctl_cmd_begin(&E.ctl, &c);
    op_state = s == SB_CTL_ST_OK;
    op_result = s == SB_CTL_ST_OK ? 0 : -1;
}

int ad_link_reg_result(uint32_t *value) {
    poll_op();
    if (op_result == 1 && value) *value = op_value;
    return op_result;
}

uint8_t ad_link_ble_fpga_err(void) {
    uint8_t f = 0, m = 0;
    sb_v5_engine_status(&E, &f, &m);
    return f;
}

/* ================= records -> BLE ================= */
static sb_link_rec_parser_t RP;
static sb_rec_t RQ[8192];
static size_t RQn;
static uint32_t R_baud;

void ad_rec_init(uint8_t proto, uint32_t uart_baud) {
    (void)proto;
    sb_link_rec_parser_init(&RP);
    RQn = 0;
    R_baud = uart_baud;
}

void ad_rec_feed(const uint8_t *bytes, size_t n) {
    size_t off = 0;
    while (off < n) {
        size_t used = sb_link_rec_feed(&RP, bytes + off, n - off, RQ, sizeof RQ / sizeof RQ[0], &RQn);
        if (used == 0) break;
        off += used;
    }
}

int ad_rec_flush(ad_pkt_t *pk, int max) {
    int np = 0;
    size_t i = 0;
    while (i < RQn && np < max) {
        size_t used = 0;
        size_t n = sb_rec_encode_packet(pk[np].b, 244, R_baud, RQ + i, RQn - i, 0, false, &used);
        if (n == 0 || used == 0) {
            fprintf(stderr, "glue: encoder returned %zu bytes / %zu records\n", n, used);
            break;
        }
        pk[np].n = n;
        np++;
        i += used;
    }
    RQn = 0;
    return np;
}

uint32_t ad_rec_resyncs(void) { return RP.stats.resyncs + RP.stats.skipped_bytes; }

/* ================= commands ================= */
static adv_fpga_t *CF;
static uint8_t c_filter = 0xFF;
static uint8_t c_tx[GLUE_MAX_READ], c_rx[GLUE_MAX_READ];

static void one_xfer(void) {
    memset(c_tx, 0, E_len);
    sb_v5_engine_build_tx(&E, c_tx);
    adv_fpga_transfer(CF, c_tx, c_rx, E_len);
    bool more;
    sb_v5_engine_on_rx(&E, c_rx, &more);
    collect_packets();
}

static uint8_t p_get_filter(void *x) { (void)x; return c_filter; }
static void p_set_filter(void *x, uint8_t t) { (void)x; c_filter = t; }
static uint8_t p_get_src(void *x) { (void)x; return 0; }
static sb_ctl_status_t p_sel_src(void *x, uint8_t t) { (void)x; (void)t; return SB_CTL_ST_NOT_SUPPORTED; }
static bool p_get_se(void *x) { (void)x; return sb_fctl_stream_enabled(&E.ctl); }
static void p_set_se(void *x, bool en) { (void)x; (void)en; }
static sb_ctl_status_t p_set_baud(void *x, uint8_t ch, uint32_t b) { (void)x; (void)ch; (void)b; return SB_CTL_ST_NOT_SUPPORTED; }
static uint32_t p_get_baud(void *x, uint8_t ch) { (void)x; (void)ch; return 0; }
static sb_ctl_status_t p_board(void *x, sb_ctl_board_status_t *o) {
    (void)x;
    memset(o, 0, sizeof *o);
    o->battery_pct = 50;
    return SB_CTL_ST_OK;
}
static sb_ctl_status_t p_poff(void *x, sb_ctl_poweroff_outcome_t *o) { (void)x; *o = SB_CTL_POWEROFF_LOOKS_OFF; return SB_CTL_ST_OK; }

#define CMD_MAX_TRANSFERS 300
static sb_ctl_status_t p_fpga_cmd(void *x, const sb_ctl_cmd_t *cmd, uint8_t *data, size_t *dl) {
    (void)x;
    sb_ctl_status_t s = sb_fctl_cmd_begin(&E.ctl, cmd);
    if (s != SB_CTL_ST_OK) return s;
    for (int i = 0; i < CMD_MAX_TRANSFERS; i++) {
        size_t n = 0;
        int r = sb_fctl_cmd_finish(&E.ctl, data, &n);
        if (r != SB_FCTL_PENDING) {
            *dl = n;
            return (sb_ctl_status_t)r;
        }
        one_xfer();
    }
    sb_fctl_cmd_cancel(&E.ctl);
    return SB_CTL_ST_FAILED; /* the firmware's timeout path */
}

static sb_ctl_platform_t PL = {
    .records_build = true,
    .baud_runtime_supported = true,
    .get_filter = p_get_filter,
    .set_filter = p_set_filter,
    .get_active_source = p_get_src,
    .select_source = p_sel_src,
    .get_stream_enabled = p_get_se,
    .set_stream_enabled = p_set_se,
    .set_uart_baud = p_set_baud,
    .get_uart_baud = p_get_baud,
    .get_board_status = p_board,
    .power_off_check = p_poff,
    .fpga_cmd = p_fpga_cmd,
};

void ad_cmd_init(adv_fpga_t *f) {
    CF = f;
    c_filter = 0xFF;
    eng_init(512);
    npk = 0;
    one_xfer(); /* first frame: the engine learns the FPGA state */
}

size_t ad_cmd(const uint8_t *cmd, size_t n, uint8_t *reply, size_t reply_max) {
    sb_ctl_post_action_t post = SB_CTL_POST_NONE;
    uint8_t out[64];
    size_t rn = sb_ctl_dispatch(cmd, n, &PL, out, sizeof out, &post);
    if (rn > reply_max) rn = reply_max;
    memcpy(reply, out, rn);
    return rn;
}

void ad_cmd_run_link(int transfers) {
    for (int i = 0; i < transfers; i++) one_xfer();
}
