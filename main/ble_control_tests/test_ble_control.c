/* Host unit test for main/signalbench_ble_control_proto.c (BLE control channel, protocol v3
 * command set). Spec of record: docs/BLE_CONTROL_PROTOCOL.md + docs/PROTOCOL_V3_CONTRACT.md
 * section 5. Build + run: make -C main/ble_control_tests
 * Covers every opcode in both builds, bad lengths, bad arguments (incl. the SET_BAUD divisor
 * range), the legacy one-byte write, unknown opcodes, SET_MODE -> probe_mode, SET_SPI_CFG,
 * the 13-byte GET_STATUS, the forwarding filter on seven-byte headers, and the spec bytes. */
#include <stdio.h>
#include <string.h>

#include "signalbench_ble_control_proto.h"

static int fails;
static int checks;
#define CHECK(c) do { checks++; if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

/* ---------------- fake platform ---------------- */
typedef struct {
    uint8_t filter;
    int set_filter_calls;
    uint8_t active;
    int select_calls;
    uint8_t last_select;
    sb_ctl_status_t select_result;
    bool enabled;
    int enable_calls;
    int baud_calls;
    uint8_t last_baud_ch;
    uint32_t last_baud;
    sb_ctl_status_t baud_result;
    uint32_t bauds[4];
    int probe_calls;
    uint8_t last_probe_transport;
    sb_ctl_status_t probe_result;
    int spi_calls;
    uint8_t last_spi_cfg;
    sb_ctl_status_t spi_result;
    sb_ctl_board_status_t status;
    sb_ctl_status_t status_result;
    bool poweroff_busy;
    sb_ctl_poweroff_outcome_t outcome;
} fake_t;

static fake_t F;

static uint8_t f_get_filter(void *c) { (void)c; return F.filter; }
static void f_set_filter(void *c, uint8_t t) { (void)c; F.filter = t; F.set_filter_calls++; }
static uint8_t f_get_active(void *c) { (void)c; return F.active; }
static sb_ctl_status_t f_select(void *c, uint8_t t)
{
    (void)c; F.select_calls++; F.last_select = t;
    if (F.select_result == SB_CTL_ST_OK) { F.active = t; }
    return F.select_result;
}
static bool f_get_en(void *c) { (void)c; return F.enabled; }
static void f_set_en(void *c, bool e) { (void)c; F.enabled = e; F.enable_calls++; }
static sb_ctl_status_t f_set_baud(void *c, uint8_t ch, uint32_t b)
{
    (void)c; F.baud_calls++; F.last_baud_ch = ch; F.last_baud = b; return F.baud_result;
}
static uint32_t f_get_baud(void *c, uint8_t ch) { (void)c; return F.bauds[ch & 3u]; }
static sb_ctl_status_t f_probe(void *c, uint8_t t)
{
    (void)c; F.probe_calls++; F.last_probe_transport = t; return F.probe_result;
}
static sb_ctl_status_t f_spi(void *c, uint8_t cfg)
{
    (void)c; F.spi_calls++; F.last_spi_cfg = cfg; return F.spi_result;
}
static sb_ctl_status_t f_status(void *c, sb_ctl_board_status_t *o) { (void)c; *o = F.status; return F.status_result; }
static sb_ctl_status_t f_poff(void *c, sb_ctl_poweroff_outcome_t *o)
{
    (void)c;
    if (F.poweroff_busy) { return SB_CTL_ST_BUSY; }
    *o = F.outcome;
    return SB_CTL_ST_OK;
}

static sb_ctl_platform_t make_plat(bool records)
{
    sb_ctl_platform_t p = {
        .ctx = NULL, .records_build = records, .baud_runtime_supported = false, .fw_build_id = 0,
        .get_filter = f_get_filter, .set_filter = f_set_filter,
        .get_active_source = f_get_active, .select_source = f_select,
        .get_stream_enabled = f_get_en, .set_stream_enabled = f_set_en,
        .set_probe_mode = f_probe, .set_uart_baud = f_set_baud, .get_uart_baud = f_get_baud,
        .set_spi_cfg = f_spi,
        .get_board_status = f_status, .power_off_check = f_poff,
    };
    return p;
}

static void fake_reset(void)
{
    memset(&F, 0, sizeof(F));
    F.filter = 0xFF;
    F.active = SB_CTL_TRANSPORT_SPI;
    F.enabled = true;
    F.select_result = SB_CTL_ST_OK;
    F.baud_result = SB_CTL_ST_OK;   /* protocol v3: OK once the FPGA echo confirms */
    F.probe_result = SB_CTL_ST_OK;
    F.spi_result = SB_CTL_ST_OK;
    F.bauds[0] = 9600; F.bauds[1] = 9600; F.bauds[2] = 9600; F.bauds[3] = 115200;
    F.status_result = SB_CTL_ST_OK;
}

/* Dispatch `in`, compare the reply with `exp` (exp_len 0 = expect no reply). */
static void expect(const sb_ctl_platform_t *p, const uint8_t *in, size_t in_len,
                   const uint8_t *exp, size_t exp_len, sb_ctl_post_action_t exp_post, int line)
{
    uint8_t out[SB_CTL_MAX_REPLY_LEN];
    sb_ctl_post_action_t post = (sb_ctl_post_action_t)99;
    const size_t n = sb_ctl_dispatch(in, in_len, p, out, sizeof(out), &post);
    checks++;
    if (n != exp_len || (n > 0u && memcmp(out, exp, n) != 0) || post != exp_post) {
        printf("FAIL line %d: got len %u post %d [", line, (unsigned)n, (int)post);
        for (size_t i = 0; i < n; i++) { printf(" %02X", out[i]); }
        printf(" ] want len %u post %d [", (unsigned)exp_len, (int)exp_post);
        for (size_t i = 0; i < exp_len; i++) { printf(" %02X", exp[i]); }
        printf(" ]\n");
        fails++;
    }
}
#define EXPECT(p, in, exp, post) expect((p), (in), sizeof(in), (exp), sizeof(exp), (post), __LINE__)
#define EXPECT_NONE(p, in, len)  expect((p), (in), (len), NULL, 0u, SB_CTL_POST_NONE, __LINE__)

/* ---------------- spec section 5, byte for byte ---------------- */
static void test_spec_examples(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    sb_ctl_platform_t raw = make_plat(false);

    /* GET_STATUS, request 7: 57 %, 3884 mV, -80 mA, running, on battery, no errors */
    fake_reset();
    F.status = (sb_ctl_board_status_t){.battery_pct = 57, .vbat_mv = 3884, .current_ma = -80,
                                       .cfg_gen = 5, .probe_mode_confirmed = 0xFF};
    {
        const uint8_t in[] = {0x06, 0x07};
        const uint8_t exp[] = {0x86, 0x07, 0x00, 0x39, 0x2C, 0x0F, 0xB0, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                               0x05, 0xFF};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
        EXPECT(&raw, in, exp, SB_CTL_POST_NONE);
    }
    /* SET_MODE CAN, request 8 (records build: filter) */
    fake_reset();
    {
        const uint8_t in[] = {0x02, 0x08, 0x03};
        const uint8_t exp[] = {0x82, 0x08, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
        CHECK(F.filter == 0x03);
        CHECK(F.select_calls == 0);   /* never a stream-source switch in the records build */
        CHECK(F.probe_calls == 1 && F.last_probe_transport == 0x03);   /* hook decides: CAN = unchanged */
    }
    /* SET_BAUD ch0 115200, req 9 -> OK once confirmed, args reached the hook */
    fake_reset();
    {
        const uint8_t in[] = {0x04, 0x09, 0x00, 0x00, 0xC2, 0x01, 0x00};
        const uint8_t exp[] = {0x84, 0x09, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
        CHECK(F.baud_calls == 1 && F.last_baud_ch == 0 && F.last_baud == 115200u);
        EXPECT(&raw, in, exp, SB_CTL_POST_NONE);
    }
    /* POWER_OFF, request 10, battery -> turning off */
    fake_reset();
    F.outcome = SB_CTL_POWEROFF_OFF_NOW;
    {
        const uint8_t in[] = {0x07, 0x0A, 0xA5};
        const uint8_t exp[] = {0x87, 0x0A, 0x00, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_POWER_OFF);
    }
    /* Legacy picker byte (UART) */
    fake_reset();
    {
        const uint8_t in[] = {0x04};
        const uint8_t exp[] = {0x82, 0x00, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
        CHECK(F.filter == 0x04 && F.select_calls == 0);
        fake_reset();
        EXPECT(&raw, in, exp, SB_CTL_POST_NONE);
        CHECK(F.select_calls == 1 && F.last_select == 0x04 && F.filter == 0xFF);
    }
    /* SET_SPI_CFG mode 3 MSB-first, req 12 -> OK on echo */
    fake_reset();
    {
        const uint8_t in[] = {0x08, 0x0C, 0x03};
        const uint8_t exp[] = {0x88, 0x0C, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
        CHECK(F.spi_calls == 1 && F.last_spi_cfg == 0x03);
    }
    /* Unknown opcode 0x30 */
    fake_reset();
    {
        const uint8_t in[] = {0x30, 0x0B};
        const uint8_t exp[] = {0xB0, 0x0B, 0x01};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
        EXPECT(&raw, in, exp, SB_CTL_POST_NONE);
    }
}

/* ---------------- each opcode ---------------- */
static void test_get_info(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    sb_ctl_platform_t raw = make_plat(false);
    const uint8_t in[] = {0x01, 0x21};

    fake_reset();
    {   /* records: version 1, payload 1, caps SET_MODE|STREAM|POWER_OFF|GET_STATUS|GET_BAUD|
         * SET_SPI_CFG = 0x7B, mode 0xFF, enabled 1, 4 UART channels, build id 0 */
        const uint8_t exp[] = {0x81, 0x21, 0x00, 0x01, 0x01, 0x7B, 0xFF, 0x01, 0x04, 0x00, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
    }
    F.filter = 0x03; F.enabled = false;
    {
        const uint8_t exp[] = {0x81, 0x21, 0x00, 0x01, 0x01, 0x7B, 0x03, 0x00, 0x04, 0x00, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
    }
    rec.baud_runtime_supported = true;   /* protocol v3 firmware: SET_BAUD 0x04 too -> 0x7F */
    {
        const uint8_t exp[] = {0x81, 0x21, 0x00, 0x01, 0x01, 0x7F, 0x03, 0x00, 0x04, 0x00, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
    }
    fake_reset();
    {   /* raw: payload 0, caps 0x1B (no GET_BAUD), mode = active source (SPI), 0 UART channels */
        const uint8_t exp[] = {0x81, 0x21, 0x00, 0x01, 0x00, 0x1B, 0x01, 0x01, 0x00, 0x00, 0x00};
        EXPECT(&raw, in, exp, SB_CTL_POST_NONE);
    }
    /* capability bit2 and build id follow the platform */
    raw.baud_runtime_supported = true;
    raw.fw_build_id = 0x1234;
    {
        const uint8_t exp[] = {0x81, 0x21, 0x00, 0x01, 0x00, 0x1F, 0x01, 0x01, 0x00, 0x34, 0x12};
        EXPECT(&raw, in, exp, SB_CTL_POST_NONE);
    }
}

static void test_set_mode(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    sb_ctl_platform_t raw = make_plat(false);

    /* records build: every transport sets the filter, after the probe_mode hook */
    fake_reset();
    { const uint8_t in[] = {0x02, 0x01, 0x00}; const uint8_t exp[] = {0x82, 0x01, 0x00};   /* I2C */
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0x00 && F.last_probe_transport == 0x00);
    { const uint8_t in[] = {0x02, 0x02, 0x01}; const uint8_t exp[] = {0x82, 0x02, 0x00};   /* SPI */
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0x01 && F.last_probe_transport == 0x01 && F.set_filter_calls == 2);
    /* probe_mode request failing: the status is returned and the filter is unchanged */
    F.probe_result = SB_CTL_ST_FAILED;
    { const uint8_t in[] = {0x02, 0x08, 0x02}; const uint8_t exp[] = {0x82, 0x08, 0x06};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0x01 && F.set_filter_calls == 2);
    F.probe_result = SB_CTL_ST_OK;
    { const uint8_t in[] = {0x02, 0x03, 0x02}; const uint8_t exp[] = {0x82, 0x03, 0x00};   /* DIO */
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0x02);
    { const uint8_t in[] = {0x02, 0x04, 0x04}; const uint8_t exp[] = {0x82, 0x04, 0x00};   /* UART */
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0x04);
    { const uint8_t in[] = {0x02, 0x05, 0xFF}; const uint8_t exp[] = {0x82, 0x05, 0x00};   /* all */
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0xFF);
    { const uint8_t in[] = {0x02, 0x06, 0x05}; const uint8_t exp[] = {0x82, 0x06, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x02, 0x07, 0xFE}; const uint8_t exp[] = {0x82, 0x07, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0xFF && F.select_calls == 0);
    /* invalid transports never reach the probe_mode hook */
    CHECK(F.probe_calls == 6);
    /* legacy I2C / SPI in the records build: OK now (protocol v3), request id 0 */
    { const uint8_t in[] = {0x00}; const uint8_t exp[] = {0x82, 0x00, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0x00);
    { const uint8_t in[] = {0x01}; const uint8_t exp[] = {0x82, 0x00, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0x01);
    { const uint8_t in[] = {0x03}; const uint8_t exp[] = {0x82, 0x00, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0x03);

    /* raw build */
    fake_reset();
    { const uint8_t in[] = {0x02, 0x11, 0xFF}; const uint8_t exp[] = {0x82, 0x11, 0x03};
      EXPECT(&raw, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.select_calls == 0);
    for (uint8_t t = 0; t < 5u; t++) {
        const uint8_t in[] = {0x02, 0x12, t}; const uint8_t exp[] = {0x82, 0x12, 0x00};
        EXPECT(&raw, in, exp, SB_CTL_POST_NONE);
        CHECK(F.last_select == t && F.active == t);
    }
    CHECK(F.select_calls == 5 && F.set_filter_calls == 0 && F.probe_calls == 0);
    F.select_result = SB_CTL_ST_NOT_SUPPORTED;
    { const uint8_t in[] = {0x02, 0x13, 0x03}; const uint8_t exp[] = {0x82, 0x13, 0x04};
      EXPECT(&raw, in, exp, SB_CTL_POST_NONE); }
    F.select_result = SB_CTL_ST_FAILED;
    { const uint8_t in[] = {0x02, 0x14, 0x03}; const uint8_t exp[] = {0x82, 0x14, 0x06};
      EXPECT(&raw, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x02, 0x15, 0x07}; const uint8_t exp[] = {0x82, 0x15, 0x03};
      EXPECT(&raw, in, exp, SB_CTL_POST_NONE); }
}

static void test_stream_enable(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    fake_reset();
    { const uint8_t in[] = {0x03, 0x20, 0x00}; const uint8_t exp[] = {0x83, 0x20, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(!F.enabled);
    { const uint8_t in[] = {0x03, 0x21, 0x01}; const uint8_t exp[] = {0x83, 0x21, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.enabled);
    { const uint8_t in[] = {0x03, 0x22, 0x02}; const uint8_t exp[] = {0x83, 0x22, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.enabled && F.enable_calls == 2);
}

static void test_set_baud(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    fake_reset();
    /* BAD_ARGUMENT: channel 4, and divisor round(12e6 / baud) outside 16..65535 */
    { const uint8_t in[] = {0x04, 0x30, 0x04, 0x00, 0xC2, 0x01, 0x00}; const uint8_t exp[] = {0x84, 0x30, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* channel 4 */
    { const uint8_t in[] = {0x04, 0x31, 0x00, 0x00, 0x00, 0x00, 0x00}; const uint8_t exp[] = {0x84, 0x31, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* 0 baud */
    { const uint8_t in[] = {0x04, 0x32, 0x00, 0xB7, 0x00, 0x00, 0x00}; const uint8_t exp[] = {0x84, 0x32, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* 183: divisor 65574 */
    { const uint8_t in[] = {0x04, 0x33, 0x00, 0x32, 0xD0, 0x0B, 0x00}; const uint8_t exp[] = {0x84, 0x33, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* 774194: divisor 15 */
    { const uint8_t in[] = {0x04, 0x34, 0x02, 0x40, 0x42, 0x0F, 0x00}; const uint8_t exp[] = {0x84, 0x34, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* 1000000: divisor 12 */
    CHECK(F.baud_calls == 0);   /* invalid arguments never reach the hook */
    CHECK(!sb_ctl_baud_divisor_ok(0u) && !sb_ctl_baud_divisor_ok(183u) && !sb_ctl_baud_divisor_ok(774194u));
    CHECK(sb_ctl_baud_divisor_ok(184u) && sb_ctl_baud_divisor_ok(774193u) && sb_ctl_baud_divisor_ok(750000u));
    CHECK(!sb_ctl_baud_divisor_ok(0xFFFFFFFFu));
    /* edges that are valid */
    { const uint8_t in[] = {0x04, 0x35, 0x03, 0xB8, 0x00, 0x00, 0x00}; const uint8_t exp[] = {0x84, 0x35, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* 184: divisor 65217 */
    CHECK(F.last_baud_ch == 3 && F.last_baud == 184u);
    { const uint8_t in[] = {0x04, 0x36, 0x02, 0x31, 0xD0, 0x0B, 0x00}; const uint8_t exp[] = {0x84, 0x36, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* 774193: divisor 16 */
    CHECK(F.last_baud == 774193u);
    { const uint8_t in[] = {0x04, 0x37, 0x00, 0x2B, 0x01, 0x00, 0x00}; const uint8_t exp[] = {0x84, 0x37, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* 299: fine under v3 */
    CHECK(F.baud_calls == 3);
    /* no echo within 500 ms -> the hook reports FAILED */
    F.baud_result = SB_CTL_ST_FAILED;
    { const uint8_t in[] = {0x04, 0x38, 0x01, 0x80, 0x25, 0x00, 0x00}; const uint8_t exp[] = {0x84, 0x38, 0x06};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.last_baud_ch == 1 && F.last_baud == 9600u);
}

static void test_set_spi_cfg(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    sb_ctl_platform_t raw = make_plat(false);
    fake_reset();
    for (uint8_t c = 0; c < 8u; c++) {
        const uint8_t in[] = {0x08, 0x40, c}; const uint8_t exp[] = {0x88, 0x40, 0x00};
        EXPECT(&rec, in, exp, SB_CTL_POST_NONE);
        CHECK(F.last_spi_cfg == c);
    }
    CHECK(F.spi_calls == 8);
    { const uint8_t in[] = {0x08, 0x41, 0x08}; const uint8_t exp[] = {0x88, 0x41, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* reserved bit 3 */
    { const uint8_t in[] = {0x08, 0x42, 0x80}; const uint8_t exp[] = {0x88, 0x42, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.spi_calls == 8);
    F.spi_result = SB_CTL_ST_FAILED;                                 /* echo timeout */
    { const uint8_t in[] = {0x08, 0x43, 0x01}; const uint8_t exp[] = {0x88, 0x43, 0x06};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x08, 0x44, 0x01}; const uint8_t exp[] = {0x88, 0x44, 0x04};
      EXPECT(&raw, in, exp, SB_CTL_POST_NONE); }                     /* no sniffer in the raw build */
    CHECK(F.spi_calls == 9);
}

static void test_get_baud(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    sb_ctl_platform_t raw = make_plat(false);
    fake_reset();
    { const uint8_t in[] = {0x05, 0x40, 0x03}; const uint8_t exp[] = {0x85, 0x40, 0x00, 0x00, 0xC2, 0x01, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x05, 0x41, 0x00}; const uint8_t exp[] = {0x85, 0x41, 0x00, 0x80, 0x25, 0x00, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x05, 0x42, 0x04}; const uint8_t exp[] = {0x85, 0x42, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x05, 0x43, 0x00}; const uint8_t exp[] = {0x85, 0x43, 0x04};
      EXPECT(&raw, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x05, 0x44, 0x09}; const uint8_t exp[] = {0x85, 0x44, 0x03};
      EXPECT(&raw, in, exp, SB_CTL_POST_NONE); }                     /* validated before NOT_SUPPORTED */
}

static void test_get_status(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    fake_reset();
    F.status = (sb_ctl_board_status_t){
        .battery_pct = SB_CTL_BATTERY_UNKNOWN, .vbat_mv = SB_CTL_VBAT_UNKNOWN,
        .current_ma = SB_CTL_CURRENT_UNKNOWN, .power_state = 1, .usb_present = 1,
        .charging = 1, .charge_full = 0, .fpga_errors = 0x80, .mcu_errors = 0x30,
    };
    { const uint8_t in[] = {0x06, 0x50};
      const uint8_t exp[] = {0x86, 0x50, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0x7F, 0x01, 0x01, 0x01, 0x00, 0x80, 0x30,
                             0x00, 0x00};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    F.status = (sb_ctl_board_status_t){.battery_pct = 100, .vbat_mv = 4180, .current_ma = 250, .usb_present = 1,
                                       .charge_full = 1, .cfg_gen = 0xC8, .probe_mode_confirmed = 0x03};
    { const uint8_t in[] = {0x06, 0x51};
      const uint8_t exp[] = {0x86, 0x51, 0x00, 0x64, 0x54, 0x10, 0xFA, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00,
                             0xC8, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    F.status_result = SB_CTL_ST_FAILED;
    { const uint8_t in[] = {0x06, 0x52}; const uint8_t exp[] = {0x86, 0x52, 0x06};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
}

static void test_power_off(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    fake_reset();
    { const uint8_t in[] = {0x07, 0x60, 0x00}; const uint8_t exp[] = {0x87, 0x60, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* wrong confirm */
    { const uint8_t in[] = {0x07, 0x61, 0x5A}; const uint8_t exp[] = {0x87, 0x61, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    F.outcome = SB_CTL_POWEROFF_LOOKS_OFF;
    { const uint8_t in[] = {0x07, 0x62, 0xA5}; const uint8_t exp[] = {0x87, 0x62, 0x00, 0x01};
      EXPECT(&rec, in, exp, SB_CTL_POST_POWER_OFF); }
    F.outcome = SB_CTL_POWEROFF_ALREADY_OFF;
    { const uint8_t in[] = {0x07, 0x63, 0xA5}; const uint8_t exp[] = {0x87, 0x63, 0x00, 0x02};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* nothing to do afterwards */
    F.poweroff_busy = true;
    { const uint8_t in[] = {0x07, 0x64, 0xA5}; const uint8_t exp[] = {0x87, 0x64, 0x05};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }

    CHECK(sb_ctl_poweroff_outcome(true, true) == SB_CTL_POWEROFF_ALREADY_OFF);
    CHECK(sb_ctl_poweroff_outcome(true, false) == SB_CTL_POWEROFF_ALREADY_OFF);
    CHECK(sb_ctl_poweroff_outcome(false, true) == SB_CTL_POWEROFF_LOOKS_OFF);
    CHECK(sb_ctl_poweroff_outcome(false, false) == SB_CTL_POWEROFF_OFF_NOW);
}

/* ---------------- lengths, legacy, unknown, reserved id ---------------- */
static void test_bad_lengths(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    static const struct { uint8_t op; uint8_t nargs; } ops[] = {
        {0x01, 0}, {0x02, 1}, {0x03, 1}, {0x04, 5}, {0x05, 1}, {0x06, 0}, {0x07, 1}, {0x08, 1},
    };
    fake_reset();
    for (size_t i = 0; i < sizeof(ops) / sizeof(ops[0]); i++) {
        uint8_t in[SB_CTL_MAX_WRITE_LEN + 4];
        memset(in, 0xA5, sizeof(in));   /* valid-looking args, so only the length is wrong */
        in[0] = ops[i].op;
        in[1] = 0x70;
        const uint8_t exp[] = {(uint8_t)(ops[i].op | 0x80u), 0x70, 0x02};
        if (ops[i].nargs > 0u) {
            expect(&rec, in, 2u + ops[i].nargs - 1u, exp, sizeof(exp), SB_CTL_POST_NONE, __LINE__);  /* one short */
        }
        expect(&rec, in, 2u + ops[i].nargs + 1u, exp, sizeof(exp), SB_CTL_POST_NONE, __LINE__);      /* one long */
        expect(&rec, in, SB_CTL_MAX_WRITE_LEN, exp, sizeof(exp), SB_CTL_POST_NONE, __LINE__);         /* 20 */
        expect(&rec, in, SB_CTL_MAX_WRITE_LEN + 1u, exp, sizeof(exp), SB_CTL_POST_NONE, __LINE__);    /* 21 */
    }
    /* nothing was executed */
    CHECK(F.set_filter_calls == 0 && F.enable_calls == 0 && F.baud_calls == 0 && F.select_calls == 0 &&
          F.spi_calls == 0 && F.probe_calls == 0);
}

static void test_legacy_and_ignored(void)
{
    sb_ctl_platform_t raw = make_plat(false);
    fake_reset();
    for (uint8_t t = 0; t < 5u; t++) {
        const uint8_t in[] = {t};
        const uint8_t exp[] = {0x82, 0x00, 0x00};
        EXPECT(&raw, in, exp, SB_CTL_POST_NONE);
        CHECK(F.last_select == t);
    }
    CHECK(F.select_calls == 5);
    /* any other one-byte write: no reply, nothing done */
    for (unsigned v = 5u; v <= 0xFFu; v++) {
        const uint8_t in[] = {(uint8_t)v};
        EXPECT_NONE(&raw, in, 1u);
    }
    CHECK(F.select_calls == 5);
    {
        const uint8_t in[] = {0x00};
        EXPECT_NONE(&raw, in, 0u);   /* empty write */
        EXPECT_NONE(&raw, NULL, 3u); /* NULL buffer */
    }
}

static void test_unknown_and_reserved(void)
{
    sb_ctl_platform_t rec = make_plat(true);
    fake_reset();
    { const uint8_t in[] = {0x00, 0x05}; const uint8_t exp[] = {0x80, 0x05, 0x01};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x09, 0x06, 0x01, 0x02}; const uint8_t exp[] = {0x89, 0x06, 0x01};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }                     /* unknown wins over length */
    { const uint8_t in[] = {0xFF, 0x07}; const uint8_t exp[] = {0xFF, 0x07, 0x01};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    /* request_id 0 is reserved for legacy replies */
    { const uint8_t in[] = {0x06, 0x00}; const uint8_t exp[] = {0x86, 0x00, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t in[] = {0x02, 0x00, 0x03}; const uint8_t exp[] = {0x82, 0x00, 0x03};
      EXPECT(&rec, in, exp, SB_CTL_POST_NONE); }
    CHECK(F.filter == 0xFF);
}

static void test_robustness(void)
{
    uint8_t out[SB_CTL_MAX_REPLY_LEN];
    sb_ctl_post_action_t post;
    const uint8_t in[] = {0x06, 0x01};
    sb_ctl_platform_t p = make_plat(true);

    fake_reset();
    CHECK(sb_ctl_dispatch(in, sizeof(in), &p, out, SB_CTL_MAX_REPLY_LEN - 1u, &post) == 0u);
    CHECK(sb_ctl_dispatch(in, sizeof(in), &p, NULL, sizeof(out), &post) == 0u);
    CHECK(sb_ctl_dispatch(in, sizeof(in), &p, out, sizeof(out), NULL) == 0u);
    /* incomplete platform -> FAILED, not a crash */
    p.get_board_status = NULL;
    { const uint8_t exp[] = {0x86, 0x01, 0x06}; EXPECT(&p, in, exp, SB_CTL_POST_NONE); }
    { const uint8_t exp[] = {0x86, 0x01, 0x06}; EXPECT((const sb_ctl_platform_t *)NULL, in, exp, SB_CTL_POST_NONE); }
    p = make_plat(true);
    p.set_spi_cfg = NULL;                                            /* v3 hooks are required too */
    { const uint8_t exp[] = {0x86, 0x01, 0x06}; EXPECT(&p, in, exp, SB_CTL_POST_NONE); }
    p = make_plat(true);
    p.set_probe_mode = NULL;
    { const uint8_t exp[] = {0x86, 0x01, 0x06}; EXPECT(&p, in, exp, SB_CTL_POST_NONE); }
    /* encoder: status != OK drops the data; capacity checked */
    const uint8_t d[] = {1, 2, 3};
    CHECK(sb_ctl_encode_reply(out, sizeof(out), 0x05, 9, SB_CTL_ST_BUSY, d, 3) == 3u && out[2] == 0x05);
    CHECK(sb_ctl_encode_reply(out, 5, 0x05, 9, SB_CTL_ST_OK, d, 3) == 0u);
    CHECK(sb_ctl_encode_reply(out, 6, 0x05, 9, SB_CTL_ST_OK, d, 3) == 6u && out[5] == 3);
    CHECK(sb_ctl_encode_reply(out, 6, 0x05, 9, SB_CTL_ST_OK, NULL, 3) == 0u);
}

/* ---------------- SET_MODE forwarding filter (records build send path) ---------------- */
/* Seven-byte v3 header: seq lo, seq hi, battery, FPGA err, MCU err, protocol, len. */
static void test_filter(void)
{
    uint8_t can[] = {0x01, 0x00, 0x39, 0x00, 0x00, 0x03, 0x02, 0x40, 0x00};
    uint8_t uart[] = {0x02, 0x00, 0x39, 0x00, 0x00, 0x04, 0x02, 0x50, 0x00};
    uint8_t sys[] = {0x03, 0x00, 0x39, 0x00, 0x00, 0x10, 0x02, 0xB0, 0x00};
    uint8_t odd[] = {0x04, 0x00, 0x39, 0x00, 0x00, 0x02, 0x02, 0x03};

    CHECK(sb_ctl_filter_pass(0xFF, can, sizeof(can)));
    CHECK(sb_ctl_filter_pass(0xFF, uart, sizeof(uart)));
    CHECK(sb_ctl_filter_pass(0x03, can, sizeof(can)));
    CHECK(!sb_ctl_filter_pass(0x03, uart, sizeof(uart)));
    CHECK(!sb_ctl_filter_pass(0x04, can, sizeof(can)));
    CHECK(sb_ctl_filter_pass(0x04, uart, sizeof(uart)));
    CHECK(!sb_ctl_filter_pass(0x02, can, sizeof(can)));
    CHECK(sb_ctl_filter_pass(0x02, sys, sizeof(sys)));    /* System frames never filtered */
    CHECK(!sb_ctl_filter_pass(0x02, odd, sizeof(odd)));    /* not a transport TLV: pass */
    CHECK(!sb_ctl_filter_pass(0x02, can, 7u));             /* header only, len 2: malformed */
    CHECK(!sb_ctl_filter_pass(0x03, can, 6u));             /* shorter than the header */
    CHECK(!sb_ctl_filter_pass(0x02, NULL, 8u));

    /* Bare-transport form used by the records path before encoding (review S3): it must
     * agree with the frame form for every filter x transport pair. */
    for (unsigned f = 0u; f <= 0xFFu; f++) {
        for (unsigned t = 0u; t <= 0xFFu; t++) {
            uint8_t fr[] = {0x00, 0x00, 0x39, 0x00, 0x00, (uint8_t)t, 0x01, 0x00};
            const bool want = (f == 0xFFu) || (t >= 5u) || (t == f);
            if (sb_ctl_transport_forwarded((uint8_t)f, (uint8_t)t) != want ||
                sb_ctl_filter_pass((uint8_t)f, fr, sizeof(fr)) != want) {
                printf("FAIL filter f=%02X t=%02X\n", f, t);
                fails++;
            }
            checks++;
        }
    }
    CHECK(sb_ctl_transport_forwarded(0x03, 0x03) && !sb_ctl_transport_forwarded(0x03, 0x04));
    CHECK(!sb_ctl_transport_forwarded(0x04, 0x02) && sb_ctl_transport_forwarded(0x04, 0x10));
}

int main(void)
{
    test_spec_examples();
    test_get_info();
    test_set_mode();
    test_stream_enable();
    test_set_baud();
    test_set_spi_cfg();
    test_get_baud();
    test_get_status();
    test_power_off();
    test_bad_lengths();
    test_legacy_and_ignored();
    test_unknown_and_reserved();
    test_robustness();
    test_filter();

    if (checks == 0) {
        printf("FAIL: no checks ran\n");
        return 1;
    }
    printf("%s: %d checks, %d failures\n", fails ? "FAILED" : "PASSED", checks, fails);
    return fails ? 1 : 0;
}
