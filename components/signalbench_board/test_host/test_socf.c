/* Host unit test for src/sbb_policy.c (SOCF shutdown decision + battery report build).
 * Build+run: gcc -std=c11 -Wall -Wextra -Werror -I../src -I../include test_socf.c ../src/sbb_policy.c -o /tmp/test_socf && /tmp/test_socf
 * Rule under test: validation/battery_can_chain/CONTRACT.md section 2 "SOCF shutdown" -
 * battery only (USB absent), Flags[SOCF] on 2 consecutive VALID gauge reads -> shut down;
 * USB present -> never kill, log only. */
#include <stdio.h>
#include <string.h>
#include "sbb_policy.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

#define SOCF 0x0002U
#define SOC1 0x0004U
#define DSG  0x0001U

static void test_two_consecutive_on_battery(void)
{
    sbb_socf_state_t st;
    sbb_socf_init(&st);
    CHECK(sbb_socf_update(&st, true, DSG, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF | SOC1 | DSG, false) == SBB_SOCF_NONE);    /* 1st */
    CHECK(sbb_socf_update(&st, true, SOCF | SOC1 | DSG, false) == SBB_SOCF_SHUTDOWN); /* 2nd */
    /* once per episode: kill_power() returned (rail fed elsewhere) -> no retry storm */
    CHECK(sbb_socf_update(&st, true, SOCF | SOC1, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF | SOC1, false) == SBB_SOCF_NONE);
    /* SOCF clears (charged a bit), then a new episode needs 2 reads again */
    CHECK(sbb_socf_update(&st, true, SOC1, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_SHUTDOWN);
}

static void test_single_or_interrupted_reads(void)
{
    sbb_socf_state_t st;
    sbb_socf_init(&st);
    /* SOCF, clear, SOCF: never two consecutive */
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, 0U, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_NONE);
    /* an invalid read in between breaks "consecutive valid reads" */
    CHECK(sbb_socf_update(&st, false, 0xFFFFU, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_SHUTDOWN);
    /* invalid reads alone never shut down, whatever flags garbage they carry */
    sbb_socf_init(&st);
    for (int i = 0; i < 10; i++) {
        CHECK(sbb_socf_update(&st, false, SOCF, false) == SBB_SOCF_NONE);
    }
    CHECK(sbb_socf_update(&st, false, SOCF, false) == SBB_SOCF_NONE);
    /* NULL safe */
    CHECK(sbb_socf_update(NULL, true, SOCF, false) == SBB_SOCF_NONE);
}

static void test_usb_present_never_kills(void)
{
    sbb_socf_state_t st;
    sbb_socf_init(&st);
    CHECK(sbb_socf_update(&st, true, SOCF, true) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, true) == SBB_SOCF_LOG_USB);   /* log once */
    for (int i = 0; i < 5; i++) {
        CHECK(sbb_socf_update(&st, true, SOCF, true) == SBB_SOCF_NONE);
    }
    /* USB unplugged while SOCF still set: shut down on the next valid read */
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_SHUTDOWN);
    /* USB back after the attempt (kill_power looked off): no kill, log once more is fine */
    CHECK(sbb_socf_update(&st, true, SOCF, true) == SBB_SOCF_NONE);

    /* first SOCF read on USB, second on battery = 2 consecutive valid reads -> shut down */
    sbb_socf_init(&st);
    CHECK(sbb_socf_update(&st, true, SOCF, true) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_SHUTDOWN);
}

static void test_report_build(void)
{
    sbb_battery_inputs_t in;
    sbb_battery_report_t r;

    memset(&in, 0, sizeof(in));
    in.uptime_ms = 12345U;
    in.gauge_valid = true;
    in.voltage_mv = 3700U;
    in.current_ma = -120;
    in.soc_pct = 64U;
    in.remaining_mah = 700U;
    in.full_charge_mah = 1100U;
    in.flags = DSG;
    sbb_battery_report_build(&in, &r);
    CHECK(r.uptime_ms == 12345U && r.vbat_mv == 3700U && r.current_ma == -120 && r.soc_pct == 64U);
    CHECK(r.rm_mah == 700U && r.fcc_mah == 1100U && r.gauge_flags == DSG);
    CHECK(r.state == SBB_BATT_STATE_NORMAL);

    in.flags = SOC1 | DSG;
    sbb_battery_report_build(&in, &r);
    CHECK(r.state == SBB_BATT_STATE_SOC1_LOW);
    in.flags = SOCF | SOC1;
    sbb_battery_report_build(&in, &r);
    CHECK(r.state == SBB_BATT_STATE_SOC1_LOW);           /* SOCF but not (yet) shutting down */
    in.usb_present = true;
    sbb_battery_report_build(&in, &r);
    CHECK(r.state == SBB_BATT_STATE_ON_USB);
    in.shutting_down = true;
    sbb_battery_report_build(&in, &r);
    CHECK(r.state == SBB_BATT_STATE_SOCF_SHUTDOWN);       /* highest priority */

    /* gauge invalid: sentinels; state 0xFF on battery, 3 on USB */
    memset(&in, 0, sizeof(in));
    in.voltage_mv = 1234U;  /* stale values must not leak */
    sbb_battery_report_build(&in, &r);
    CHECK(r.vbat_mv == 0xFFFFU && r.current_ma == 0x7FFF && r.soc_pct == 0xFFU);
    CHECK(r.rm_mah == 0xFFFFU && r.fcc_mah == 0xFFFFU && r.gauge_flags == 0xFFFFU);
    CHECK(r.state == SBB_BATT_STATE_GAUGE_INVALID);
    in.usb_present = true;
    sbb_battery_report_build(&in, &r);
    CHECK(r.state == SBB_BATT_STATE_ON_USB);

    /* a garbage SOC read never collides with the NA sentinel */
    memset(&in, 0, sizeof(in));
    in.gauge_valid = true;
    in.soc_pct = 300U;
    sbb_battery_report_build(&in, &r);
    CHECK(r.soc_pct == 0xFEU);
}

int main(void)
{
    test_two_consecutive_on_battery();
    test_single_or_interrupted_reads();
    test_usb_present_never_kills();
    test_report_build();
    if (fails != 0) {
        printf("%d FAILURE(S)\n", fails);
        return 1;
    }
    printf("PASS: SOCF decision (2 consecutive valid reads, battery only, once per episode, USB log-only) "
           "and battery report build\n");
    return 0;
}
