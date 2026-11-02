// Host test for the V5 register controller + engine (signalbench_fpga_ctl.c,
// signalbench_v5_engine.c) driven in a closed loop against the FPGA model
// (fpga_model.c), plus the BLE command path through sb_ctl_dispatch().
#include <stdlib.h>

#include "signalbench_v5_engine.h"
#include "fpga_model.h"
#include "test_util.h"
#include "../signalbench_ble_control_proto.h"
#include "../signalbench_wire_format.h"

#define RL 512u

static fm_t F;
static sb_v5_engine_t E;
static uint8_t tx[RL], rx[RL];
static sb_rec_t sent[400000], expect[400000];
static size_t nsent, nexpect;
static uint8_t pkt[244];
static uint32_t pkts, ovf_sum;
static uint8_t hdr_or[5];     // OR of all packet header bytes since setup
static uint8_t last_proto;
static bool subscriber;
static int corrupt_mosi;      // flip a control-block bit in the next N transfers

static void drain(void)
{
    size_t n = 0;
    size_t len;
    if (!subscriber) {
        sb_v5_engine_discard(&E);
        return;
    }
    while ((len = sb_v5_engine_next_packet(&E, pkt, sizeof(pkt), &n)) > 0) {
        CHECK_EQ(pkt[4], len - 5);
        CHECK(nsent + n <= 400000);
        memcpy(&sent[nsent], &E.q[E.q_head], n * sizeof(sb_rec_t));
        nsent += n;
        for (int i = 1; i < 4; i++) hdr_or[i] |= pkt[i];
        last_proto = pkt[3];
        if (pkt[5] == 0x03) ovf_sum += (uint32_t)pkt[7] | ((uint32_t)pkt[8] << 8);
        pkts++;
        sb_v5_engine_packet_sent(&E, n);
    }
}

static bool step(void)
{
    bool more = false;
    sb_v5_engine_build_tx(&E, tx);
    if (corrupt_mosi > 0) {
        corrupt_mosi--;
        tx[3] ^= 0x04;
    }
    fm_transfer(&F, tx, rx, RL);
    const bool ok = sb_v5_engine_on_rx(&E, rx, &more);
    drain();
    return ok;
}

static void steps(int n)
{
    for (int i = 0; i < n; i++) (void)step();
}

// Run until the FPGA ring and the MCU queue are empty (plus the final ack).
static void flush_all(void)
{
    for (int i = 0; i < 2000 && (fm_buffered(&F) > 0 || sb_v5_engine_queued(&E) > 0); i++) (void)step();
    steps(3);
}

static void setup(void)
{
    fm_init(&F);
    sb_v5_engine_init(&E, RL);
    nsent = nexpect = 0;
    pkts = ovf_sum = 0;
    memset(hdr_or, 0, sizeof(hdr_or));
    last_proto = 0;
    subscriber = true;
}

static int run_cmd(const sb_ctl_cmd_t *c, uint8_t *data, size_t *dl)
{
    uint8_t d[12];
    size_t n = 0;
    const sb_ctl_status_t st = sb_fctl_cmd_begin(&E.ctl, c);
    if (st != SB_CTL_ST_OK) return st;
    for (int i = 0; i < 300; i++) {
        const int r = sb_fctl_cmd_finish(&E.ctl, data ? data : d, dl ? dl : &n);
        if (r != SB_FCTL_PENDING) return r;
        (void)step();
    }
    sb_fctl_cmd_cancel(&E.ctl);
    return -2;   // timeout
}

static sb_ctl_cmd_t op_mode(uint8_t p) { sb_ctl_cmd_t c = {.opcode = SB_CTL_OP_SET_MODE, .request_id = 1, .transport = p}; return c; }
static sb_ctl_cmd_t op_baud(uint32_t b) { sb_ctl_cmd_t c = {.opcode = SB_CTL_OP_SET_BAUD, .request_id = 1, .baud = b}; return c; }
static sb_ctl_cmd_t op_set(uint8_t a, uint32_t v) { sb_ctl_cmd_t c = {.opcode = SB_CTL_OP_SET_SETTING, .request_id = 1, .setting = a, .value = v}; return c; }
static sb_ctl_cmd_t op_get(uint8_t a) { sb_ctl_cmd_t c = {.opcode = SB_CTL_OP_GET_SETTING, .request_id = 1, .setting = a}; return c; }
static sb_ctl_cmd_t op_plain(uint8_t o) { sb_ctl_cmd_t c = {.opcode = o, .request_id = 1}; return c; }
static sb_ctl_cmd_t op_stream(uint8_t en) { sb_ctl_cmd_t c = {.opcode = SB_CTL_OP_STREAM_ENABLE, .request_id = 1, .enable = en}; return c; }
static sb_ctl_cmd_t op_trig(uint8_t len, uint32_t t) { sb_ctl_cmd_t c = {.opcode = SB_CTL_OP_SET_TRIGGER, .request_id = 1, .trig_len = len, .trig = t}; return c; }

static void push_uart(uint32_t k)
{
    const uint32_t ts = 1000u + k * 90u;
    const uint8_t r[8] = {0xC5, (uint8_t)((k & 1u) << 7), (uint8_t)k, (uint8_t)(ts >> 24), (uint8_t)(ts >> 16),
                          (uint8_t)(ts >> 8), (uint8_t)ts, 0x5A};
    if (fm_push_record(&F, r, 8)) {
        expect[nexpect].kind = SB_REC_UART;
        CHECK(sb_uart_rec_decode(r, &expect[nexpect].u.uart));
        nexpect++;
    }
}

static void push_can(uint32_t k)
{
    const uint32_t ts = 5000u + k * 230u;
    const uint32_t id = 0x100u + (k & 0x3FFu);
    uint8_t r[20] = {0xAA, 0x18, 0, 0, (uint8_t)(id >> 8), (uint8_t)id, 8, (uint8_t)k, 1, 2, 3, 4, 5, 6,
                     (uint8_t)(k >> 8), (uint8_t)(ts >> 24), (uint8_t)(ts >> 16), (uint8_t)(ts >> 8), (uint8_t)ts, 0x55};
    if (fm_push_record(&F, r, 20)) {
        expect[nexpect].kind = SB_REC_CAN;
        CHECK(sb_can_rec_decode(r, &expect[nexpect].u.can));
        nexpect++;
    }
}

static bool rec_eq(const sb_rec_t *a, const sb_rec_t *b)
{
    if (a->kind != b->kind) return false;
    switch (a->kind) {
    case SB_REC_UART:
        return a->u.uart.timestamp == b->u.uart.timestamp && a->u.uart.data == b->u.uart.data &&
               a->u.uart.line == b->u.uart.line;
    case SB_REC_CAN:
        return a->u.can.timestamp == b->u.can.timestamp && a->u.can.id == b->u.can.id &&
               a->u.can.dlc == b->u.can.dlc && memcmp(a->u.can.data, b->u.can.data, 8) == 0;
    case SB_REC_DIO:
        return a->u.dio.timestamp == b->u.dio.timestamp && a->u.dio.levels == b->u.dio.levels &&
               a->u.dio.edges == b->u.dio.edges;
    default:
        return false;
    }
}

// sent[from..) == expect[efrom..) exactly.
static void check_delivered(const char *what, size_t from, size_t efrom)
{
    const size_t ns = nsent - from, ne = nexpect - efrom;
    bool ok = ns == ne;
    size_t bad = 0;
    for (size_t i = 0; ok && i < ns; i++) {
        if (!rec_eq(&sent[from + i], &expect[efrom + i])) { ok = false; bad = i; }
    }
    if (!ok) printf("  %s: sent %zu expected %zu, first difference at %zu\n", what, ns, ne, bad);
    CHECK(ok);
}

static void stream_uart(void)
{
    CHECK_EQ(run_cmd(&(sb_ctl_cmd_t){.opcode = SB_CTL_OP_SET_MODE, .request_id = 1, .transport = SB_BUS_UART}, NULL, NULL),
             SB_CTL_ST_OK);
    steps(4);
    CHECK_EQ(F.state, 1);
    CHECK_EQ(F.regs[0x04], 4);
}

// ---------------------------------------------------------------------------

static void test_power_up(void)
{
    uint8_t fe, me;
    setup();
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe, SB_FPGA_ERROR_UNKNOWN);
    steps(10);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe, 0);
    CHECK_EQ(me, 0);
    CHECK_EQ(F.writes_applied, 0);       // nothing chosen yet: only STATUS polls
    CHECK_EQ(F.state, 0);
    CHECK_EQ(sb_fctl_mode(&E.ctl), SB_FMODE_STOPPED);
    CHECK_EQ(F.last_flags & 0x04, 0x04);
}

static void test_stream_and_settings(void)
{
    uint8_t d[12];
    size_t dl = 0;
    setup();
    steps(2);
    stream_uart();
    for (uint32_t k = 0; k < 3000; k++) push_uart(k);
    flush_all();
    check_delivered("UART stream", 0, 0);
    CHECK_EQ(last_proto, 0x04);
    CHECK_EQ(hdr_or[1] | hdr_or[2], 0);

    // SET_BAUD while streaming: restart, resync, no duplicates.
    for (uint32_t k = 0; k < 400; k++) push_uart(10000 + k);
    steps(1);
    const size_t s0 = nsent;
    const size_t e_old = nexpect - 400;
    sb_ctl_cmd_t c = op_baud(9600);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    CHECK_EQ(F.regs[0x10], 9600);
    CHECK_EQ(F.restarts, 1);
    const size_t m = nsent - s0;   // old records delivered before the flush
    CHECK(m < 400);
    for (size_t i = 0; i < m; i++) CHECK(rec_eq(&sent[s0 + i], &expect[e_old + i]));
    nexpect = e_old + m;           // the rest was flushed by the restart
    const size_t s1 = nsent, e1 = nexpect;
    for (uint32_t k = 0; k < 500; k++) push_uart(20000 + k);
    flush_all();
    check_delivered("after SET_BAUD restart", s1, e1);
    CHECK_EQ(sb_v5_engine_uart_baud(&E), 9600);
    CHECK_EQ(F.state, 1);

    c = op_plain(SB_CTL_OP_GET_BAUD);
    CHECK_EQ(run_cmd(&c, d, &dl), SB_CTL_ST_OK);
    CHECK_EQ(dl, 4);
    const uint8_t b9600[4] = {0x80, 0x25, 0, 0};
    CHECK_BYTES("GET_BAUD from FPGA", d, dl, b9600, 4);

    // Read-back mismatch: the FPGA keeps 16 bits. 3 tries, then FAILED and want = FPGA value.
    F.clamp_mask[0x34] = 0xFFFF;
    const int w0 = F.writes_applied;
    c = op_set(0x34, 0x123456);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_FAILED);
    CHECK_EQ(F.writes_applied - w0, 3);
    CHECK_EQ(sb_fctl_want(&E.ctl, 0x34), 0x3456);
    steps(30);
    CHECK_EQ(F.writes_applied - w0, 3);   // no write storm
    c = op_get(0x34);
    CHECK_EQ(run_cmd(&c, d, &dl), SB_CTL_ST_OK);
    CHECK_EQ(d[0] | (d[1] << 8), 0x3456);

    // Missing register: BAD_ADDR -> FAILED, not retried.
    F.no_reg[0x40] = true;
    c = op_set(0x40, 100000);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_FAILED);
    steps(30);
    CHECK_EQ(E.ctl.stats.bad_addr, 1);
    c = op_get(0x40);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_FAILED);

    // Still streaming; the restarts were planned: no link error bits.
    uint8_t fe, me;
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe, 0);
    CHECK_EQ(me, 0);
    CHECK_EQ(E.link.stats.resyncs, 0);
    CHECK_EQ(F.state, 1);
}

static void test_validation_and_cutoff(void)
{
    setup();
    steps(2);
    sb_ctl_cmd_t c = op_baud(250001);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);   // RS-232 limit
    c = op_baud(299);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);
    c = op_set(0x11, 0x04);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);   // 4 data bits
    c = op_set(0x11, 0x58);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);   // parity 5
    c = op_set(0x04, 1);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);   // PROTO_SEL only via 02
    c = op_set(0x20, 0);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);
    c = op_get(0x02);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);   // CTRL is write-only
    c = op_plain(SB_CTL_OP_ARM_RECORD);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);   // no protocol
    c = op_plain(SB_CTL_OP_DOWNLOAD);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_FAILED);         // nothing recorded
    CHECK_EQ(F.writes_applied, 0);

    stream_uart();
    c = op_set(0x14, SB_USRC_TTL);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    c = op_baud(1500001);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);
    c = op_baud(1000000);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    c = op_set(0x14, SB_USRC_RS232);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);   // 1 M does not fit RS-232
    // Over the streaming cutoff: the MCU stops the stream; record only.
    steps(5);
    CHECK_EQ(sb_fctl_stream_allowed(&E.ctl), false);
    CHECK_EQ(F.state, 0);
    c = op_stream(1);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);
    c = op_baud(115200);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    steps(4);
    CHECK_EQ(F.state, 1);   // back under the cutoff: streaming again

    // Cutoff edges (spec A3).
    uint32_t w[SB_FCTL_NSET] = {0, 115200, 0x08, SB_USRC_RS232, 3, 0, 0, 0, 0, 0};
    CHECK(sb_fctl_cutoff_ok(SB_BUS_UART, w));
    w[1] = 230400;
    CHECK(!sb_fctl_cutoff_ok(SB_BUS_UART, w));   // 2 lines x 8 B per byte > 2.8 Mbit/s
    w[3] = SB_USRC_RS485;
    CHECK(sb_fctl_cutoff_ok(SB_BUS_UART, w));    // one line
    CHECK(sb_fctl_cutoff_ok(SB_BUS_CAN, w));     // BRP 3 = 500 kbit/s
    w[4] = 1;
    CHECK(!sb_fctl_cutoff_ok(SB_BUS_CAN, w));    // 1 Mbit/s: record only
    w[6] = 2000000;
    CHECK(!sb_fctl_cutoff_ok(SB_BUS_SPI, w));
    w[6] = 400000;
    CHECK(sb_fctl_cutoff_ok(SB_BUS_SPI, w));
    w[7] = 400000;
    CHECK(sb_fctl_cutoff_ok(SB_BUS_I2C, w));
    CHECK(sb_fctl_cutoff_ok(SB_BUS_DIO, w));

    // Triggers.
    c = op_mode(SB_BUS_CAN);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    c = op_trig(1, 0x800);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);   // > 11 bits without IDE
    c = op_trig(1, SB_TRIG_CAN_IDE | 0x1ABCDEF0u);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    CHECK_EQ(F.regs[0x50], SB_TRIG_CAN_IDE | 0x1ABCDEF0u);
    CHECK_EQ(F.regs[0x51], 1);
    c = op_trig(5, 0);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BAD_ARGUMENT);
    c = op_mode(SB_BUS_DIO);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    c = op_trig(1, 1);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_NOT_SUPPORTED);
    c = op_plain(SB_CTL_OP_ARM_RECORD);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_NOT_SUPPORTED);
    steps(4);
    CHECK_EQ(F.state, 1);
    flush_all();
    CHECK(nsent >= 1);
    CHECK_EQ(sent[nsent - 1].kind, SB_REC_DIO);   // the starting snapshot
    CHECK_EQ(sent[nsent - 1].u.dio.edges, 0);
    CHECK_EQ(last_proto, 0x02);
}

static void test_glitch_and_wrong_protocol(void)
{
    uint8_t fe, me;
    setup();
    steps(2);
    stream_uart();
    sb_ctl_cmd_t c = op_baud(57600);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    c = op_set(0x11, 0x29);   // 9 data bits, parity 2
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    for (uint32_t k = 0; k < 500; k++) push_uart(k);
    flush_all();
    check_delivered("before glitch", 0, 0);

    // FPGA power glitch: defaults, IDLE, offset 0. The MCU rewrites everything and streams again.
    fm_reset(&F);
    steps(15);
    CHECK_EQ(F.regs[0x04], 4);
    CHECK_EQ(F.regs[0x10], 57600);
    CHECK_EQ(F.regs[0x11], 0x29);
    CHECK_EQ(F.state, 1);
    CHECK(E.ctl.stats.rewrites >= 1);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK(fe & SB_FPGA_ERROR_LINK_OTHER);   // unexpected discontinuity
    CHECK(fe & SB_FPGA_ERROR_CONTROL);      // unexpected ACK_REJECTED
    CHECK_EQ(fe & SB_FPGA_ERROR_UNKNOWN, 0);
    const size_t s0 = nsent, e0 = nexpect;
    for (uint32_t k = 0; k < 500; k++) push_uart(1000 + k);
    flush_all();
    check_delivered("after glitch", s0, e0);

    // Protocol changed behind the MCU's back: seen in a STATUS poll and rewritten.
    F.regs[0x04] = 1;
    steps(10);
    CHECK_EQ(F.regs[0x04], 4);
    CHECK_EQ(F.state, 1);
    const size_t s1 = nsent, e1 = nexpect;
    for (uint32_t k = 0; k < 200; k++) push_uart(3000 + k);
    flush_all();
    check_delivered("after protocol fix", s1, e1);
}

static void record_some(uint32_t n)
{
    sb_ctl_cmd_t c = op_mode(SB_BUS_CAN);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    c = op_trig(1, 0x123);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    flush_all();
    c = op_plain(SB_CTL_OP_ARM_RECORD);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    CHECK_EQ(F.state, 2);
    c = op_plain(SB_CTL_OP_DOWNLOAD);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_BUSY);
    const size_t e_before = nexpect;
    push_can(99999);              // before the trigger: not recorded
    CHECK_EQ(nexpect, e_before);
    fm_trigger(&F);
    for (uint32_t k = 0; k < n; k++) push_can(k);
    steps(5);
    CHECK_EQ(F.state, 3);
    CHECK_EQ(sb_v5_engine_queued(&E), 0);
    fm_record_done(&F);
    steps(3);
    CHECK_EQ(E.ctl.rec_phase, SB_FREC_DONE);
}

static void test_record_download(void)
{
    uint8_t d[12];
    size_t dl = 0;
    setup();
    steps(2);
    record_some(800);
    const size_t s0 = nsent, e0 = nexpect - 800;

    sb_ctl_cmd_t c = op_plain(SB_CTL_OP_GET_CAPTURE_STATUS);
    CHECK_EQ(run_cmd(&c, d, &dl), SB_CTL_ST_OK);
    CHECK_EQ(dl, 12);
    const uint8_t exp[12] = {0x04, 0x03, 0, 0, 0x80, 0x3E, 0, 0, 0, 0, 0, 0};   // DONE, CAN, 16000 B, 0 errors
    CHECK_BYTES("GET_CAPTURE_STATUS", d, dl, exp, 12);

    c = op_plain(SB_CTL_OP_DOWNLOAD);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    flush_all();
    check_delivered("download", s0, e0);
    CHECK_EQ(F.state, 0);
    CHECK_EQ(E.ctl.stats.downloads_done, 1);
    CHECK_EQ(E.ctl.rec_phase, SB_FREC_NONE);
    CHECK_EQ(last_proto, 0x03);
    steps(20);
    CHECK_EQ(F.state, 0);   // stays stopped (ARM turned streaming off)
    CHECK_EQ(nsent - s0, 800);

    // STREAM_ENABLE 1 goes back to streaming.
    c = op_stream(1);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    CHECK_EQ(F.state, 1);
}

static void test_stop_in_done(void)
{
    setup();
    steps(2);
    record_some(50);
    // STOP whose frame is lost while DONE: verified from the next frame, not repeated.
    sb_ctl_cmd_t c = op_plain(SB_CTL_OP_STOP);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_OK);
    const int w0 = F.writes_applied;
    F.corrupt_frames = 1;
    int r = SB_FCTL_PENDING;
    for (int i = 0; i < 20 && r == SB_FCTL_PENDING; i++) {
        (void)step();
        r = sb_fctl_cmd_finish(&E.ctl, NULL, NULL);
    }
    CHECK_EQ(r, SB_CTL_ST_OK);
    CHECK_EQ(F.writes_applied - w0, 1);
    CHECK_EQ(F.state, 0);
    CHECK_EQ(F.rec_n, 0);
    steps(10);
    CHECK_EQ(F.state, 0);
    CHECK_EQ(E.ctl.rec_phase, SB_FREC_NONE);
    c = op_plain(SB_CTL_OP_DOWNLOAD);
    CHECK_EQ(sb_fctl_cmd_begin(&E.ctl, &c), SB_CTL_ST_FAILED);

    // A settings change while DONE discards the recording (FPGA restart rule).
    record_some(10);
    c = op_baud(19200);
    CHECK_EQ(run_cmd(&c, NULL, NULL), SB_CTL_ST_OK);
    steps(3);
    CHECK_EQ(F.state, 0);
    CHECK_EQ(E.ctl.rec_phase, SB_FREC_NONE);
}

static void test_overflow_and_errors(void)
{
    uint8_t fe, me;
    setup();
    steps(2);
    stream_uart();
    for (uint32_t k = 0; k < 17000; k++) push_uart(k);   // ring holds 16384 UART records
    CHECK(F.dropped > 0);
    flush_all();
    check_delivered("ring overflow", 0, 0);
    CHECK_EQ(ovf_sum, F.dropped);
    CHECK(hdr_or[1] & SB_FPGA_ERROR_DROPPED);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK(fe & SB_FPGA_ERROR_DROPPED);

    setup();
    steps(2);
    stream_uart();
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe, 0);
    F.err_flags = 0x10;   // RATE_ERR
    steps(2);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe, SB_FPGA_ERROR_RATE);
    F.err_flags = 0x80 | 0x20;   // BUS_STUCK + FRAME_ERR
    steps(2);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe, SB_FPGA_ERROR_BUS_STUCK | SB_FPGA_ERROR_CAPTURE);
    F.err_flags = 0;
    steps(2);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe, 0);   // live bits follow STATUS
    F.corrupt_frames = 1;
    steps(2);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe, SB_FPGA_ERROR_LINK_FRAME);   // cumulative
    F.bad_sync_frames = 8;
    steps(8);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK(fe & SB_FPGA_ERROR_UNKNOWN);
    steps(1);
    sb_v5_engine_status(&E, &fe, &me);
    CHECK_EQ(fe & SB_FPGA_ERROR_UNKNOWN, 0);
    CHECK_EQ(me, 0);

    // No subscriber: records are consumed (the FPGA ring does not back up).
    subscriber = false;
    for (uint32_t k = 0; k < 300; k++) push_uart(k);
    flush_all();
    CHECK_EQ(fm_buffered(&F), 0);
    CHECK_EQ(E.stats.discarded, 300);
}

// Random link faults (bad CRC, bad sync, corrupt control block) while
// streaming, with settings commands in between. Without commands every record
// arrives exactly once; with them, records are never duplicated or reordered
// and only the ones flushed by a restart are missing.
static void test_fault_soak(void)
{
    setup();
    steps(2);
    stream_uart();
    srand(11);
    uint32_t k = 0;
    for (int t = 0; t < 3000; t++) {
        const int burst = rand() % 70;
        for (int i = 0; i < burst; i++) push_uart(k++);
        const int f = rand() % 12;
        if (f == 0) F.corrupt_frames = 1;
        if (f == 1) F.bad_sync_frames = 1 + rand() % 3;
        if (f == 2) corrupt_mosi = 1;
        (void)step();
    }
    F.corrupt_frames = F.bad_sync_frames = 0;
    corrupt_mosi = 0;
    flush_all();
    check_delivered("fault soak", 0, 0);
    CHECK(E.link.stats.bad_crc > 0 && E.link.stats.bad_sync > 0 && E.link.stats.ctrl_bad > 0);
    CHECK_EQ(E.link.stats.resyncs, 0);
    CHECK_EQ(E.parser.stats.resyncs, 0);
    CHECK_EQ(F.state, 1);

    // Same with commands (SET_BAUD alternating) issued while faults happen.
    const size_t s0 = nsent;
    int cmds = 0, cmd_ok = 0;
    for (int t = 0; t < 3000; t++) {
        const int burst = rand() % 40;
        for (int i = 0; i < burst; i++) push_uart(k++);
        const int f = rand() % 10;
        if (f == 0) F.corrupt_frames = 1;
        if (f == 1) F.bad_sync_frames = 1;
        if (f == 2) corrupt_mosi = 1;
        if (t % 150 == 0) {
            sb_ctl_cmd_t c = op_baud((t / 150) % 2 ? 9600 : 19200);
            cmds++;
            if (sb_fctl_cmd_begin(&E.ctl, &c) == SB_CTL_ST_OK) cmd_ok++;
        }
        (void)step();
        (void)sb_fctl_cmd_finish(&E.ctl, NULL, NULL);
    }
    F.corrupt_frames = F.bad_sync_frames = 0;
    corrupt_mosi = 0;
    flush_all();
    CHECK_EQ(cmd_ok, cmds);
    bool mono = true;
    for (size_t i = s0 + 1; i < nsent; i++) {
        if (sent[i].u.uart.timestamp <= sent[i - 1].u.uart.timestamp) mono = false;
    }
    CHECK(mono);
    CHECK(F.restarts >= 15);
    CHECK_EQ(F.regs[0x10], 9600);
    CHECK_EQ(F.state, 1);
    CHECK_EQ(E.link.stats.resyncs, 0);   // every restart was planned
    // The last records (after the final restart) all arrived.
    const size_t s1 = nsent, e1 = nexpect;
    for (uint32_t i = 0; i < 300; i++) push_uart(k++);
    flush_all();
    check_delivered("after soak", s1, e1);
}

// ---- BLE command path: sb_ctl_dispatch -> fpga_cmd -> controller ----

static uint8_t g_filter = 0xFF;
static uint8_t p_get_filter(void *x) { (void)x; return g_filter; }
static void p_set_filter(void *x, uint8_t t) { (void)x; g_filter = t; }
static uint8_t p_src(void *x) { (void)x; return 0; }
static sb_ctl_status_t p_sel(void *x, uint8_t t) { (void)x; (void)t; return SB_CTL_ST_NOT_SUPPORTED; }
static bool p_gse(void *x) { (void)x; return sb_fctl_stream_enabled(&E.ctl); }
static void p_sse(void *x, bool e) { (void)x; (void)e; }
static sb_ctl_status_t p_sb(void *x, uint8_t ch, uint32_t b) { (void)x; (void)ch; (void)b; return SB_CTL_ST_NOT_SUPPORTED; }
static uint32_t p_gb(void *x, uint8_t ch) { (void)x; (void)ch; return 0; }
static sb_ctl_status_t p_bs(void *x, sb_ctl_board_status_t *o) { (void)x; memset(o, 0, sizeof(*o)); return SB_CTL_ST_OK; }
static sb_ctl_status_t p_po(void *x, sb_ctl_poweroff_outcome_t *o) { (void)x; *o = SB_CTL_POWEROFF_OFF_NOW; return SB_CTL_ST_OK; }
static sb_ctl_status_t p_fpga(void *x, const sb_ctl_cmd_t *cmd, uint8_t *data, size_t *dl)
{
    (void)x;
    const int r = run_cmd(cmd, data, dl);
    return (r < 0) ? SB_CTL_ST_FAILED : (sb_ctl_status_t)r;
}

static void dispatch_case(const sb_ctl_platform_t *p, const uint8_t *in, size_t n, const uint8_t *exp, size_t en)
{
    uint8_t out[SB_CTL_MAX_REPLY_LEN];
    sb_ctl_post_action_t post;
    const size_t len = sb_ctl_dispatch(in, n, p, out, sizeof(out), &post);
    char what[16];
    snprintf(what, sizeof(what), "op %02X", in[0]);
    CHECK_BYTES(what, out, len, exp, en);
}

static void test_dispatch(void)
{
    setup();
    steps(2);
    const sb_ctl_platform_t p = {
        .records_build = true, .baud_runtime_supported = true,
        .get_filter = p_get_filter, .set_filter = p_set_filter, .get_active_source = p_src,
        .select_source = p_sel, .get_stream_enabled = p_gse, .set_stream_enabled = p_sse,
        .set_uart_baud = p_sb, .get_uart_baud = p_gb, .get_board_status = p_bs,
        .power_off_check = p_po, .fpga_cmd = p_fpga,
    };
#define CASE(IN, EXP) do { const uint8_t i_[] = IN, e_[] = EXP; dispatch_case(&p, i_, sizeof(i_), e_, sizeof(e_)); } while (0)
#define B(...) {__VA_ARGS__}
    CASE(B(0x02, 0x01, 0x04), B(0x82, 0x01, 0x00));
    CHECK_EQ(g_filter, 4);
    CHECK_EQ(F.regs[0x04], 4);
    CASE(B(0x08, 0x02, 0x10, 0x80, 0x25, 0x00, 0x00), B(0x88, 0x02, 0x00));
    CASE(B(0x09, 0x03, 0x10), B(0x89, 0x03, 0x00, 0x80, 0x25, 0x00, 0x00));
    CASE(B(0x04, 0x04, 0x00, 0xA0, 0x86, 0x01, 0x00), B(0x84, 0x04, 0x00));
    CASE(B(0x05, 0x05, 0x01), B(0x85, 0x05, 0x00, 0xA0, 0x86, 0x01, 0x00));
    CASE(B(0x04, 0x06, 0x00, 0x90, 0xD0, 0x03, 0x00), B(0x84, 0x06, 0x00));   // 250000 on RS-232
    CASE(B(0x04, 0x07, 0x00, 0x91, 0xD0, 0x03, 0x00), B(0x84, 0x07, 0x03));   // 250001
    CASE(B(0x0A, 0x08, 0x02, 0x41, 0x42), B(0x8A, 0x08, 0x00));
    CHECK_EQ(F.regs[0x50], 0x4241);
    CHECK_EQ(F.regs[0x51], 2);
    CASE(B(0x0A, 0x09, 0x01, 1, 2, 3, 4, 5), B(0x8A, 0x09, 0x02));            // too long
    // 250000 on 2 RS-232 lines is over the streaming cutoff: the stream stops
    // (the CTRL write follows the pending register writes).
    steps(3);
    CHECK_EQ(F.state, 0);
    CASE(B(0x03, 0x17, 0x01), B(0x83, 0x17, 0x03));
    CASE(B(0x04, 0x18, 0x00, 0x00, 0xC2, 0x01, 0x00), B(0x84, 0x18, 0x00));   // 115200: streams again
    steps(3);
    CHECK_EQ(F.state, 1);
    {
        const uint8_t in[] = {0x0D, 0x0A};
        uint8_t out[SB_CTL_MAX_REPLY_LEN];
        sb_ctl_post_action_t post;
        const size_t len = sb_ctl_dispatch(in, 2, &p, out, sizeof(out), &post);
        CHECK_EQ(len, 15);
        CHECK_EQ(out[2], 0);
        CHECK_EQ(out[3] & 0xF7, 0x01);   // STREAMING (RESTARTED may still be set from the 250000 restart)
        CHECK_EQ(out[4], 0x04);          // active protocol UART
        CHECK_EQ(out[7] | out[8] | out[9] | out[10], 0);   // REC_BYTES 0
    }
    CASE(B(0x0D, 0x19), B(0x8D, 0x19, 0x00, 0x01, 0x04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0));   // RESTARTED cleared by the read
    CASE(B(0x0E, 0x0B), B(0x8E, 0x0B, 0x06));                                 // nothing recorded
    CASE(B(0x09, 0x0C, 0x02), B(0x89, 0x0C, 0x03));                           // CTRL not readable
    CASE(B(0x09, 0x0D, 0x00), B(0x89, 0x0D, 0x00, 0x5B, 0, 0, 0));            // ID
    CASE(B(0x08, 0x0E, 0x99, 0, 0, 0, 0), B(0x88, 0x0E, 0x03));
    CASE(B(0x08, 0x0F, 0x10, 0), B(0x88, 0x0F, 0x02));
    CASE(B(0x0C, 0x10), B(0x8C, 0x10, 0x00));
    CHECK_EQ(F.state, 0);
    CASE(B(0x03, 0x11, 0x01), B(0x83, 0x11, 0x00));
    CHECK_EQ(F.state, 1);
    CASE(B(0x03, 0x12, 0x00), B(0x83, 0x12, 0x00));
    CHECK_EQ(F.state, 0);
    CASE(B(0x0B, 0x13), B(0x8B, 0x13, 0x00));
    CHECK_EQ(F.state, 2);
    CASE(B(0x0E, 0x14), B(0x8E, 0x14, 0x05));                                 // still armed
    F.no_reg[0x34] = true;
    CASE(B(0x08, 0x15, 0x34, 0x40, 0x42, 0x0F, 0x00), B(0x88, 0x15, 0x06));
    // FPGA gone (no frames): commands time out with FAILED.
    F.bad_sync_frames = 1000000;
    CASE(B(0x08, 0x16, 0x10, 0x00, 0x4B, 0x00, 0x00), B(0x88, 0x16, 0x06));
#undef CASE
#undef B
}

int main(void)
{
    test_power_up();
    test_stream_and_settings();
    test_validation_and_cutoff();
    test_glitch_and_wrong_protocol();
    test_record_download();
    test_stop_in_done();
    test_overflow_and_errors();
    test_fault_soak();
    test_dispatch();
    return test_summary("test_v5_engine");
}
