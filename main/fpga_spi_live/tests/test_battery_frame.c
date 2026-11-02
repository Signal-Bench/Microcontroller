// Host test for the test-only battery/link-statistics frame
// (signalbench_battery_frame.c, protocol 0x10, TLVs B0/B2). Expected bytes
// written by hand from CONTRACT.md sections 2 and 7.2. Moved here from the
// pre-V5 test_link_records.c unchanged.
#include "signalbench_battery_frame.h"
#include "test_util.h"

#define check_bytes CHECK_BYTES

static void test_battery_frame(void)
{
    const sbb_battery_report_t r = {
        .uptime_ms = 0x00012345u, .vbat_mv = 3712u, .current_ma = -250, .soc_pct = 57u,
        .rm_mah = 640u, .fcc_mah = 1150u, .gauge_flags = 0x0189u, .state = SBB_BATT_STATE_NORMAL,
    };
    static const uint8_t exp[] = {
        0x39, 0x00, 0x00, 0x10, 0x10,   // battery, FPGA errors, MCU errors, protocol, TLV bytes
        0x45, 0x23, 0x01, 0x00,                           // uptime_ms
        0x80, 0x0E,                                       // 3712 mV
        0x06, 0xFF,                                       // -250 mA
        0x39,                                             // 57 %
        0x80, 0x02,                                       // 640 mAh
        0x7E, 0x04,                                       // 1150 mAh
        0x89, 0x01,                                       // flags
        0x00,                                             // state normal
    };
    uint8_t out[64];
    size_t len = sb_battery_encode_frame(out, sizeof(out), 2, &r);
    check_bytes("battery frame", out, len, exp, sizeof(exp));
    CHECK(SB_BATTERY_FRAME_LEN == 21);

    // Final SOCF frame with an unreadable gauge field set.
    sbb_battery_report_t f = r;
    f.state = SBB_BATT_STATE_SOCF_SHUTDOWN;
    f.current_ma = SBB_REPORT_NA_I16;
    len = sb_battery_encode_frame(out, sizeof(out), 0xFFFF, &f);
    CHECK(len == 21 && out[0] == 57 && out[3] == 0x10 && out[4] == 16 && out[11] == 0xFF && out[12] == 0x7F && out[20] == 0x02);
    CHECK(sb_battery_encode_frame(out, 20, 0, &r) == 0);

    // 0xB0 + 0xB2 Link Stats (section 7.2): six u32 LE, 0xFFFFFFFF = no such counter.
    const sb_link_stats_t ls = {
        .spi_transactions = 0x01020304u, .link_frames_ok = 0x00010000u, .link_errors = 7u,
        .fpga_records_dropped = 0u, .ble_frames_sent = 0x0000ABCDu, .ble_failures_or_drops = SB_LINK_STATS_NA,
    };
    static const uint8_t exp_ls[] = {
        0x39, 0x00, 0x00, 0x10, 0x28,   // battery, FPGA errors, MCU errors, protocol, TLV bytes
        0x45, 0x23, 0x01, 0x00, 0x80, 0x0E, 0x06, 0xFF, 0x39, 0x80, 0x02, 0x7E, 0x04, 0x89, 0x01, 0x02,
        0x04, 0x03, 0x02, 0x01,                           // spi_transactions
        0x00, 0x00, 0x01, 0x00,                           // link_frames_ok
        0x07, 0x00, 0x00, 0x00,                           // link_errors
        0x00, 0x00, 0x00, 0x00,                           // fpga_records_dropped
        0xCD, 0xAB, 0x00, 0x00,                           // ble_frames_sent
        0xFF, 0xFF, 0xFF, 0xFF,                           // ble_failures_or_drops: n/a
    };
    sbb_battery_report_t s2 = r;
    s2.state = SBB_BATT_STATE_SOCF_SHUTDOWN;              // the final frame carries 0xB2 too
    len = sb_battery_encode_frame_ex(out, sizeof(out), 3, &s2, &ls);
    check_bytes("battery + link stats", out, len, exp_ls, sizeof(exp_ls));
    CHECK(SB_BATTERY_LINK_FRAME_LEN == 45);
    CHECK(sb_battery_encode_frame_ex(out, 44, 3, &s2, &ls) == 0);
    CHECK(sb_battery_encode_frame_ex(out, 21, 3, &s2, NULL) == 21);
}


int main(void)
{
    test_battery_frame();
    return test_summary("test_battery_frame");
}
