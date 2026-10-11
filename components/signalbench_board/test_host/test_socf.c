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
    /* USB unplugged while SOCF still set: 2 fresh battery reads, then shut down */
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_SHUTDOWN);
    /* USB back after the attempt (kill_power looked off): no kill */
    CHECK(sbb_socf_update(&st, true, SOCF, true) == SBB_SOCF_NONE);

    /* a SOCF read on USB does not count towards the battery pair */
    sbb_socf_init(&st);
    CHECK(sbb_socf_update(&st, true, SOCF, true) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_SHUTDOWN);
}

/* Review F3 repro (scratchpad/review/socf_rearm.c): SHUTDOWN issued, kill_power() returned
 * because USB was plugged; USB in for a while (SOCF still set), then unplugged: the board
 * runs down on battery again and must shut down again. */
static void test_rearm_after_usb_visit(void)
{
    sbb_socf_state_t st;
    int shutdowns = 0;
    sbb_socf_init(&st);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_NONE);
    CHECK(sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_SHUTDOWN);
    for (int i = 0; i < 3; i++) {
        CHECK(sbb_socf_update(&st, true, SOCF, true) != SBB_SOCF_SHUTDOWN);
    }
    for (int i = 0; i < 1000; i++) {
        if (sbb_socf_update(&st, true, SOCF, false) == SBB_SOCF_SHUTDOWN) {
            shutdowns++;
            CHECK(i == 1);                                /* on the 2nd battery read */
        }
    }
    CHECK(shutdowns == 1);                                /* and only once (no retry storm) */
}

/* Review F2: plausibility gate in front of the decision. */
#define BAT_DET   0x0008U
#define CFGUPMODE 0x0010U
#define ITPOR     0x0020U
static sbb_gauge_sample_t good_sample(uint16_t flags)
{
    sbb_gauge_sample_t g = { .io_ok = true, .flags = (uint16_t)(flags | BAT_DET), .voltage_mv = 3350U,
                             .soc_pct = 2U, .ms_since_gauge_boot = 60000U };
    return g;
}

static sbb_socf_action_t step(sbb_socf_state_t *st, const sbb_gauge_sample_t *g, bool usb)
{
    return sbb_socf_update(st, sbb_gauge_read_plausible(g), g->flags, usb);
}

static void test_plausibility_gate(void)
{
    sbb_gauge_sample_t g = good_sample(SOCF | SOC1 | DSG);
    sbb_socf_state_t st;

    CHECK(sbb_gauge_read_plausible(&g));
    CHECK(!sbb_gauge_read_plausible(NULL));

    /* garbage all-ones read, twice: never valid, never shuts down */
    sbb_gauge_sample_t ff = { .io_ok = true, .flags = 0xFFFFU, .voltage_mv = 0xFFFFU,
                              .soc_pct = 0xFFFFU, .ms_since_gauge_boot = 60000U };
    CHECK(!sbb_gauge_read_plausible(&ff));
    ff.voltage_mv = 3300U;
    ff.soc_pct = 1U;                                      /* even with sane V/SOC: CFGUPMODE/ITPOR set */
    CHECK(!sbb_gauge_read_plausible(&ff));
    sbb_socf_init(&st);
    CHECK(step(&st, &ff, false) == SBB_SOCF_NONE);
    CHECK(step(&st, &ff, false) == SBB_SOCF_NONE);

    /* SOCF during the 10 s init window after gauge boot / SOFT_RESET: ignored */
    sbb_socf_init(&st);
    g = good_sample(SOCF);
    g.ms_since_gauge_boot = 2000U;
    CHECK(step(&st, &g, false) == SBB_SOCF_NONE);
    g.ms_since_gauge_boot = 9999U;
    CHECK(step(&st, &g, false) == SBB_SOCF_NONE);
    g.ms_since_gauge_boot = 10000U;                        /* settled: counting starts here */
    CHECK(step(&st, &g, false) == SBB_SOCF_NONE);
    g.ms_since_gauge_boot = 12000U;
    CHECK(step(&st, &g, false) == SBB_SOCF_SHUTDOWN);

    /* BAT_DET clear: not valid */
    sbb_socf_init(&st);
    g = good_sample(SOCF);
    g.flags = (uint16_t)(g.flags & ~BAT_DET);
    CHECK(!sbb_gauge_read_plausible(&g));
    CHECK(step(&st, &g, false) == SBB_SOCF_NONE);
    CHECK(step(&st, &g, false) == SBB_SOCF_NONE);

    /* CFGUPMODE / ITPOR / I2C error / VBAT out of range / SOC > 100 */
    g = good_sample(SOCF | CFGUPMODE);
    CHECK(!sbb_gauge_read_plausible(&g));
    g = good_sample(SOCF | ITPOR);
    CHECK(!sbb_gauge_read_plausible(&g));
    g = good_sample(SOCF);
    g.io_ok = false;
    CHECK(!sbb_gauge_read_plausible(&g));
    g = good_sample(SOCF);
    g.voltage_mv = 2499U;
    CHECK(!sbb_gauge_read_plausible(&g));
    g.voltage_mv = 2500U;
    CHECK(sbb_gauge_read_plausible(&g));
    g.voltage_mv = 4501U;
    CHECK(!sbb_gauge_read_plausible(&g));
    g.voltage_mv = 4500U;
    CHECK(sbb_gauge_read_plausible(&g));
    g.soc_pct = 101U;
    CHECK(!sbb_gauge_read_plausible(&g));
    g.soc_pct = 100U;
    CHECK(sbb_gauge_read_plausible(&g));

    /* a garbage read between two good SOCF reads breaks the pair */
    sbb_socf_init(&st);
    g = good_sample(SOCF);
    ff.voltage_mv = 0xFFFFU;
    CHECK(step(&st, &g, false) == SBB_SOCF_NONE);
    CHECK(step(&st, &ff, false) == SBB_SOCF_NONE);
    CHECK(step(&st, &g, false) == SBB_SOCF_NONE);
    CHECK(step(&st, &g, false) == SBB_SOCF_SHUTDOWN);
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
    test_rearm_after_usb_visit();
    test_plausibility_gate();
    test_report_build();
    if (fails != 0) {
        printf("%d FAILURE(S)\n", fails);
        return 1;
    }
    printf("PASS: SOCF decision (2 consecutive valid battery reads, re-armed after USB, USB log-only), "
           "plausibility gate (0xFFFF, init window, BAT_DET, CFGUPMODE/ITPOR, VBAT/SOC range) "
           "and battery report build\n");
    return 0;
}
