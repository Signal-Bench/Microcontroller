// Writes the MCU BLE notification vectors (v5-vectors/mcu/*.txt, format in
// v5-vectors/README.md). Runs the firmware's pure-C pipeline on the host:
// FPGA model (fpga_model.c) -> link v2 -> register controller -> record parser
// -> TLV encoder -> status header (sb_wire_prepare_notification), and the BLE
// command path (sb_ctl_dispatch -> controller). Usage: gen_v5_vectors <outdir>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "signalbench_v5_engine.h"
#include "fpga_model.h"
#include "../signalbench_ble_control_proto.h"
#include "../signalbench_wire_format.h"

#define RL 512u

static fm_t F;
static sb_v5_engine_t E;
static FILE *out;
static uint8_t battery = 57;
static bool hold;            // keep records queued (BLE stalled)
static int nd;               // D lines in this file

static void hex_line(char tag, const uint8_t *b, size_t n)
{
    fprintf(out, "%c ", tag);
    for (size_t i = 0; i < n; i++) fprintf(out, "%02X", b[i]);
    fprintf(out, "\n");
}

static void comment(const char *s)
{
    fprintf(out, "# %s\n", s);
}

// What the firmware sender does with each packet before notifying it.
static void notify(uint8_t *pkt, size_t len)
{
    uint8_t fe, me;
    sb_v5_engine_status(&E, &fe, &me);
    const sb_wire_status_t st = {.battery_pct = battery, .fpga_errors = fe, .mcu_errors = me};
    const bool selected = sb_fctl_proto(&E.ctl) != SB_FPROTO_NONE;
    if (!sb_wire_prepare_notification(pkt, len, selected, &st)) {
        fprintf(stderr, "gen: packet rejected by prepare_notification\n");
        exit(1);
    }
    hex_line('D', pkt, len);
    nd++;
}

static void drain(void)
{
    uint8_t pkt[SB_WIRE_MAX_FRAME_LEN];
    size_t n, len;
    while (!hold && (len = sb_v5_engine_next_packet(&E, pkt, sizeof(pkt), &n)) > 0) {
        notify(pkt, len);
        sb_v5_engine_packet_sent(&E, n);
    }
}

static void step(void)
{
    static uint8_t tx[RL], rx[RL];
    bool more;
    sb_v5_engine_build_tx(&E, tx);
    fm_transfer(&F, tx, rx, RL);
    (void)sb_v5_engine_on_rx(&E, rx, &more);
    drain();
}

static void steps(int n)
{
    for (int i = 0; i < n; i++) step();
}

static void flush_all(void)
{
    for (int i = 0; i < 2000 && (fm_buffered(&F) > 0 || sb_v5_engine_queued(&E) > 0); i++) step();
    steps(3);
}

// Heartbeat with no records (the firmware sends one per second while idle).
static void heartbeat(void)
{
    uint8_t pkt[SB_WIRE_HEADER_LEN];
    (void)sb_wire_write_header(pkt, sizeof(pkt), sb_fctl_proto(&E.ctl), 0, 0);
    notify(pkt, sizeof(pkt));
}

// ---- BLE command path ----
static uint8_t p_get_filter(void *x) { (void)x; return sb_fctl_proto(&E.ctl); }
static void p_set_filter(void *x, uint8_t t) { (void)x; (void)t; }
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
    const sb_ctl_status_t st = sb_fctl_cmd_begin(&E.ctl, cmd);
    if (st != SB_CTL_ST_OK) return st;
    for (int i = 0; i < 300; i++) {
        const int r = sb_fctl_cmd_finish(&E.ctl, data, dl);
        if (r != SB_FCTL_PENDING) return (sb_ctl_status_t)r;
        step();
    }
    sb_fctl_cmd_cancel(&E.ctl);
    return SB_CTL_ST_FAILED;
}

static const sb_ctl_platform_t PLAT = {
    .records_build = true, .baud_runtime_supported = true,
    .get_filter = p_get_filter, .set_filter = p_set_filter, .get_active_source = p_src,
    .select_source = p_sel, .get_stream_enabled = p_gse, .set_stream_enabled = p_sse,
    .set_uart_baud = p_sb, .get_uart_baud = p_gb, .get_board_status = p_bs,
    .power_off_check = p_po, .fpga_cmd = p_fpga,
};

static uint8_t req_id;

static uint8_t cmd(const uint8_t *args, size_t n)
{
    uint8_t in[16], rep[SB_CTL_MAX_REPLY_LEN];
    sb_ctl_post_action_t post;
    in[0] = args[0];
    in[1] = ++req_id;
    memcpy(&in[2], &args[1], n - 1);
    hex_line('C', in, n + 1);
    const size_t len = sb_ctl_dispatch(in, n + 1, &PLAT, rep, sizeof(rep), &post);
    hex_line('R', rep, len);
    return len >= 3 ? rep[2] : 0xFF;
}
#define CMD(...) do { const uint8_t a_[] = {__VA_ARGS__}; (void)cmd(a_, sizeof(a_)); } while (0)

// ---- record builders (FPGA spec section 7/7b/8 layouts) ----
static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

static void push(const uint8_t *r, size_t n)
{
    if (!fm_push_record(&F, r, n)) {
        fprintf(stderr, "gen: record not accepted (state %u)\n", F.state);
        exit(1);
    }
}

static void can(uint32_t id, bool ext, bool rtr, uint8_t dlc, const uint8_t *data, uint8_t err, bool dropped, uint32_t ts)
{
    uint8_t r[20] = {0xAA};
    r[1] = (uint8_t)((ext ? 0x80 : 0) | (rtr ? 0x40 : 0) | (err ? err : 0x18));
    put_be32(&r[2], id);
    r[6] = (uint8_t)(dlc | (dropped ? 0x80 : 0));
    for (int i = 0; i < 8 && data && i < dlc; i++) r[7 + i] = data[i];
    put_be32(&r[15], ts);
    r[19] = 0x55;
    push(r, 20);
}

static void uart(uint8_t line, uint16_t data, uint8_t errs, uint32_t ts)
{
    uint8_t r[8] = {0xC5, (uint8_t)((line ? 0x80 : 0) | errs | ((data >> 8) & 1u)), (uint8_t)data};
    put_be32(&r[3], ts);
    r[7] = 0x5A;
    push(r, 8);
}

static void dio(uint8_t levels, uint8_t edges, uint32_t ts)
{
    uint8_t r[8] = {0xD1, levels, edges};
    put_be32(&r[3], ts);
    r[7] = 0x1D;
    push(r, 8);
}

// ack is BLE order (bit k = data byte k). The record stores FPGA order
// (bit 7 = data byte 0). The firmware converts it back.
static uint16_t i2c_ack_to_fpga(uint16_t ble)
{
    uint16_t fpga = (uint16_t)(ble & 0x0100u);
    for (unsigned k = 0; k < 8u; k++) {
        if ((ble & (uint16_t)(1u << k)) != 0u) {
            fpga = (uint16_t)(fpga | (uint16_t)(1u << (7u - k)));
        }
    }
    return fpga;
}

static void i2c(uint8_t flags, uint8_t addr, const uint8_t *data, uint8_t len, uint16_t ack, uint32_t ts)
{
    uint8_t r[20] = {0xB2, flags, addr, len};
    uint16_t fpga_ack = i2c_ack_to_fpga(ack);
    for (int i = 0; i < len && i < 8; i++) r[4 + i] = data[i];
    r[12] = (uint8_t)(fpga_ack >> 8);
    r[13] = (uint8_t)fpga_ack;
    put_be32(&r[14], ts);
    r[19] = 0x2B;
    push(r, 20);
}

static void spi(uint8_t flags, const uint8_t *mosi, const uint8_t *miso, uint8_t count, uint32_t ts)
{
    uint8_t r[24] = {0xA6, flags, count};
    for (int i = 0; i < count && i < 8; i++) { r[3 + i] = mosi[i]; r[11 + i] = miso[i]; }
    put_be32(&r[19], ts);
    r[23] = 0x6A;
    push(r, 24);
}

static void begin_file(const char *dir, const char *name, const char *what)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    out = fopen(path, "w");
    if (out == NULL) {
        perror(path);
        exit(1);
    }
    fprintf(out, "# %s\n# Generated by mcu-v5/main/fpga_spi_live/tests/gen_v5_vectors.c (format: v5-vectors/README.md).\n",
            what);
    nd = 0;
}

static void end_file(void)
{
    fclose(out);
    if (nd == 0) {
        fprintf(stderr, "gen: a file has no D lines\n");
        exit(1);
    }
}

static void fresh(void)
{
    fm_init(&F);
    sb_v5_engine_init(&E, RL);
    battery = 57;
    hold = false;
    req_id = 0;
    steps(3);
}

// ---------------------------------------------------------------------------

static void gen_can(const char *dir)
{
    begin_file(dir, "can.txt", "CAN: 11/29-bit IDs, DLC 0..8, RTR, error frame, DLC>8 clamp, dropped flag. Battery 57 %.");
    fresh();
    comment("SET_MODE CAN (500 kbit/s default: CAN_BRP 3)");
    CMD(0x02, 0x03);
    steps(3);
    const uint8_t d8[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    comment("standard ID 0x123 DLC 8; extended ID 0x1ABCDEF0 DLC 0; RTR ID 0x7FF DLC 4");
    can(0x123, false, false, 8, d8, 0, false, 1000);
    can(0x1ABCDEF0 & 0x1FFFFFFF, true, false, 0, NULL, 0, false, 1250);
    can(0x7FF, false, true, 4, NULL, 0, false, 1500);
    flush_all();
    comment("DLC 15 on the wire (data clamped to 8 bytes, TLV 41 keeps 15); error code 3 (form) with the dropped flag");
    can(0x456, false, false, 15, d8, 0, false, 2000);
    can(0x0AA, false, false, 2, d8, 0x03, true, 2400);
    flush_all();
    comment("a burst: 8 DLC-8 frames fill one 244-byte packet (5 + 8 x 29 = 237)");
    for (uint32_t i = 0; i < 10; i++) can(0x200 + i, false, false, 8, d8, 0, false, 3000 + i * 230);
    flush_all();
    end_file();
}

static void gen_uart(const char *dir)
{
    begin_file(dir, "uart.txt", "UART: RX/TX lines, runs, parity error, framing error, break, 9-bit data.");
    fresh();
    comment("SET_MODE UART, SET_BAUD 9600 (ch 0), UART_SRC RS-232 (default)");
    CMD(0x02, 0x04);
    CMD(0x04, 0x00, 0x80, 0x25, 0x00, 0x00);
    steps(3);
    comment("RX \"Hello\" then TX \"OK\" (one byte time at 9600 = 1042 us)");
    const char *h = "Hello";
    for (uint32_t i = 0; i < 5; i++) uart(0, (uint8_t)h[i], 0, 10000 + i * 1042);
    uart(1, 'O', 0, 20000);
    uart(1, 'K', 0, 21042);
    flush_all();
    comment("RX gap > 10 idle byte times splits the run");
    uart(0, 'A', 0, 30000);
    uart(0, 'B', 0, 31042);
    uart(0, 'C', 0, 50000);
    flush_all();
    comment("framing error (0x20), break (0x10 + framing), parity error (0x04): each byte ends its run; header FPGA bit 40");
    uart(0, 'x', 0x20, 60000);
    uart(0, 0x00, 0x30, 61042);
    uart(0, 'y', 0x04, 62084);
    uart(0, 'z', 0, 63126);
    flush_all();
    comment("UART_FORMAT 0x29: 9 data bits, even parity; RX 0x155 0x0AA 0x1FF (TLV 55 = bit-8 mask)");
    CMD(0x08, 0x11, 0x29, 0x00, 0x00, 0x00);
    steps(3);
    uart(0, 0x155, 0, 70000);
    uart(0, 0x0AA, 0, 71146);
    uart(0, 0x1FF, 0, 72292);
    flush_all();
    end_file();
}

static void gen_dio(const char *dir)
{
    begin_file(dir, "dio.txt", "DIO: starting snapshot (edges 00) then edges. levels bit n = IDC(n+1), bit 1 (IDC2) always 0.");
    fresh();
    comment("SET_MODE DIO: the FPGA sends a snapshot at stream start (model: IDC1 + IDC3 high, ts 0)");
    CMD(0x02, 0x02);
    steps(3);
    flush_all();
    comment("IDC4 rises at 1 ms, IDC1 falls at 2.5 ms, IDC5..IDC8 rise together at 4 ms");
    dio(0x0D, 0x08, 1000);
    dio(0x0C, 0x01, 2500);
    dio(0xFC, 0xF0, 4000);
    flush_all();
    end_file();
}

static void gen_i2c(const char *dir)
{
    begin_file(dir, "i2c.txt", "I2C: write, read with NACK, repeated START, split transaction (CONT), address NACK.");
    fresh();
    comment("SET_MODE I2C, I2C_RATE 100000 (for RATE_ERR)");
    CMD(0x02, 0x00);
    CMD(0x08, 0x40, 0xA0, 0x86, 0x01, 0x00);
    steps(3);
    const uint8_t w[3] = {0x10, 0xAB, 0xCD};
    const uint8_t r2[2] = {0x5A, 0xA5};
    comment("write 0x50: 10 AB CD all ACKed, STOP (flags 20)");
    i2c(0x20, 0x50, w, 3, 0x107, 1000);
    comment("repeated START read 0x50 (flags 60 = rSTART + STOP, R/W bit 0x80): 2 bytes, last NACKed by the master");
    i2c(0xE0, 0x50, r2, 2, 0x102, 1400);
    comment("address 0x3C NACKed (ack bit 8 = 0), STOP");
    i2c(0x20, 0x3C, NULL, 0, 0x000, 2000);
    comment("12-byte write split: first record 8 bytes no STOP, second CONT (04) with 4 bytes + STOP (flags 24)");
    const uint8_t big[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    i2c(0x00, 0x68, big, 8, 0x1FF, 3000);
    i2c(0x24, 0x68, big, 4, 0x00F, 3800);
    flush_all();
    end_file();
}

static void gen_spi(const char *dir)
{
    begin_file(dir, "spi.txt", "SPI: transfers, CS-ended flag, split transfer with CONT.");
    fresh();
    comment("SET_MODE SPI, SPI_MODE 0, SPI_RATE 400000 (1 MHz would be over the streaming cutoff)");
    CMD(0x02, 0x01);
    CMD(0x08, 0x30, 0x00, 0x00, 0x00, 0x00);
    CMD(0x08, 0x34, 0x80, 0x1A, 0x06, 0x00);
    steps(3);
    const uint8_t mo[8] = {0x9F, 0, 0, 0, 0x03, 0x00, 0x10, 0x00};
    const uint8_t mi[8] = {0xFF, 0xEF, 0x40, 0x18, 0xFF, 0xDE, 0xAD, 0xBE};
    comment("JEDEC ID read: 4 bytes, CS ended (80)");
    spi(0x80, mo, mi, 4, 1000);
    comment("12-byte read split: 8 bytes (CS still low), then CONT (40) + CS ended with 4 bytes");
    spi(0x00, mo + 4, mi + 4, 4, 2000);
    spi(0x00, mo, mi, 8, 3000);
    spi(0xC0, mo, mi, 4, 3000);
    comment("empty CS pulse (0 bytes)");
    spi(0x80, mo, mi, 0, 4000);
    flush_all();
    end_file();
}

static void gen_errors(const char *dir)
{
    begin_file(dir, "errors.txt", "FPGA-errors byte (header byte 1) bits. Each scenario starts from a fresh boot.");

    fresh();
    comment("--- 01 bad link frame (one frame with a bad CRC; cumulative since boot)");
    CMD(0x02, 0x04);
    steps(3);
    uart(0, 'a', 0, 1000);
    F.corrupt_frames = 1;
    flush_all();
    uart(0, 'b', 0, 2000);
    flush_all();

    fresh();
    comment("--- 02 RATE_ERR (STATUS bit 4, live): I2C faster than I2C_RATE");
    CMD(0x02, 0x00);
    steps(3);
    F.err_flags = 0x10;
    steps(2);
    i2c(0x20, 0x50, (const uint8_t *)"\x01", 1, 0x101, 1000);
    flush_all();
    comment("RATE_ERR clears: bit 02 goes away");
    F.err_flags = 0;
    steps(2);
    i2c(0x20, 0x50, (const uint8_t *)"\x02", 1, 0x101, 2000);
    flush_all();

    fresh();
    comment("--- 04 BUS_STUCK (STATUS bit 7, live): CAN line held low");
    CMD(0x02, 0x03);
    steps(3);
    F.err_flags = 0x80;
    steps(2);
    can(0x100, false, false, 1, (const uint8_t *)"\x55", 0, false, 1000);
    flush_all();

    fresh();
    comment("--- 10 dropped: the FPGA dropped 37 records (ring full); Overflow TLV 03 = 37 and the next record's dropped flag");
    CMD(0x02, 0x04);
    steps(3);
    F.dropped += 37;
    F.dropped_since_frame = true;
    uart(0, 'q', 0x08, 5000);
    flush_all();

    fresh();
    comment("--- 40 capture error: CAN error code 2 (stuff error) in a record");
    CMD(0x02, 0x03);
    steps(3);
    can(0x321, false, false, 0, NULL, 0x02, false, 1000);
    flush_all();

    fresh();
    comment("--- 80 FPGA unavailable: 8 failed frames in a row (records held while BLE was stalled)");
    CMD(0x02, 0x04);
    steps(3);
    uart(0, 'w', 0, 1000);
    hold = true;
    steps(2);
    F.bad_sync_frames = 8;
    steps(8);
    hold = false;
    drain();
    comment("a good frame again: 80 clears, 01 stays (cumulative)");
    uart(0, 'v', 0, 3000);
    flush_all();
    end_file();
}

static void gen_battery(const char *dir)
{
    begin_file(dir, "battery.txt", "Battery byte 0: 0 %, 57 %, 100 %, FF unavailable (same UART byte each time).");
    fresh();
    CMD(0x02, 0x04);
    steps(3);
    const uint8_t levels[4] = {0, 57, 100, 0xFF};
    for (int i = 0; i < 4; i++) {
        battery = levels[i];
        uart(0, 'B', 0, 1000u + (uint32_t)i * 100000u);
        flush_all();
    }
    end_file();
}

static void gen_no_protocol(const char *dir)
{
    begin_file(dir, "no_protocol.txt", "Before any protocol is selected: heartbeats with protocol FF and MCU errors FF.");
    fm_init(&F);
    sb_v5_engine_init(&E, RL);
    battery = 57;
    req_id = 0;
    comment("before the first link frame: FPGA errors 80 (unavailable)");
    heartbeat();
    steps(3);
    comment("link up, nothing selected (PROTO_SEL FF): FPGA errors 00");
    heartbeat();
    heartbeat();
    comment("SET_MODE UART: data packets carry protocol 04 from now on");
    CMD(0x02, 0x04);
    steps(3);
    uart(0, 'S', 0, 1000);
    flush_all();
    end_file();
}

static void gen_download(const char *dir)
{
    begin_file(dir, "download.txt", "Record mode: settings, trigger, arm, status polls, download, recorded packets.");
    fresh();
    comment("SET_MODE CAN, CAN_BRP 1 (1 Mbit/s: over the streaming cutoff, record only)");
    CMD(0x02, 0x03);
    CMD(0x08, 0x20, 0x01, 0x00, 0x00, 0x00);
    steps(3);
    comment("STREAM_ENABLE 1 is refused over the cutoff (03 BAD_ARGUMENT)");
    CMD(0x03, 0x01);
    comment("SET_TRIGGER: TRIG_LEN 1, TRIG = standard ID 0x123 (LE bytes)");
    CMD(0x0A, 0x01, 0x23, 0x01, 0x00, 0x00);
    comment("ARM_RECORD; GET_CAPTURE_STATUS = STATUS u32 (ARMED, protocol 03), REC_BYTES u32, ERR_CNT u32");
    CMD(0x0B);
    CMD(0x0D);
    comment("DOWNLOAD while armed: 05 BUSY");
    CMD(0x0E);
    fm_trigger(&F);
    const uint8_t d[8] = {0xDE, 0xAD, 0xBE, 0xEF, 0, 1, 2, 3};
    for (uint32_t i = 0; i < 12; i++) can(i == 0 ? 0x123 : 0x124 + i, false, false, 8, d, 0, false, 100 + i * 120);
    steps(3);
    comment("recording (state 3), 240 bytes so far");
    CMD(0x0D);
    fm_record_done(&F);
    steps(3);
    comment("DONE (state 4): download; the recorded frames follow as data packets");
    CMD(0x0D);
    CMD(0x0E);
    flush_all();
    comment("download finished: IDLE (REC_BYTES after a download is not specified; the model keeps the last size)");
    CMD(0x0D);
    end_file();
}

int main(int argc, char **argv)
{
    const char *dir = argc > 1 ? argv[1] : ".";
    gen_can(dir);
    gen_uart(dir);
    gen_dio(dir);
    gen_i2c(dir);
    gen_spi(dir);
    gen_errors(dir);
    gen_battery(dir);
    gen_no_protocol(dir);
    gen_download(dir);
    printf("gen_v5_vectors: wrote 9 files to %s\n", dir);
    return 0;
}
