/*
 * sbb_policy.h - pure decision logic (no ESP-IDF), host-tested by test_host/test_socf.c.
 *
 *   sbb_socf_update()     SOCF shutdown decision, CONTRACT.md section 2 "SOCF shutdown":
 *                         battery only (USB absent), Flags[SOCF] on 2 consecutive VALID
 *                         gauge reads -> shut down. USB present -> never kill, log only.
 *   sbb_battery_report_build()  snapshot fields -> sbb_battery_report_t (NA sentinels,
 *                         state byte priority).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "sbb_report.h"

#define SBB_SOCF_CONSECUTIVE_READS 2U

/* Plausibility gate for a gauge read used by the SOCF decision (review F2).
 * The gauge needs up to ~10 s after a reset / SOFT_RESET before its flags and SOC are
 * meaningful (INITCOMP, SLUUAS7B p.10 / p.19); this firmware does not poll CONTROL_STATUS,
 * so the gate is time-based from the end of sbb_gauge_boot() (which ends any CONFIG UPDATE
 * with SOFT_RESET). */
#define SBB_GAUGE_SETTLE_MS        10000U
#define SBB_GAUGE_VBAT_MIN_MV      2500U
#define SBB_GAUGE_VBAT_MAX_MV      4500U
#define SBB_GAUGE_SOC_MAX_PCT      100U

typedef struct {
    bool     io_ok;               /* the I2C poll succeeded */
    uint16_t flags;               /* Flags() */
    uint16_t voltage_mv;          /* Voltage() */
    uint16_t soc_pct;             /* StateOfCharge() */
    uint32_t ms_since_gauge_boot; /* time since sbb_gauge_boot() returned */
} sbb_gauge_sample_t;

/* True only if: io_ok, Flags[BAT_DET]=1, Flags[CFGUPMODE]=0, Flags[ITPOR]=0,
 * >= SBB_GAUGE_SETTLE_MS since gauge boot, VBAT in [2500, 4500] mV, SOC <= 100 %.
 * A floating / all-ones read (flags 0xFFFF) fails on CFGUPMODE and ITPOR. */
bool sbb_gauge_read_plausible(const sbb_gauge_sample_t *s);

typedef enum {
    SBB_SOCF_NONE = 0,      /* nothing to do */
    SBB_SOCF_LOG_USB,       /* SOCF confirmed but USB present: log once, never kill */
    SBB_SOCF_SHUTDOWN,      /* SOCF confirmed on battery: final frame, flush, kill_power() */
} sbb_socf_action_t;

typedef struct {
    uint8_t count;          /* consecutive valid battery reads with SOCF set (saturates at 2) */
    uint8_t usb_count;      /* consecutive valid USB-present reads with SOCF set (for LOG_USB) */
    bool usb_logged;        /* LOG_USB already returned this SOCF episode */
    bool shutdown_issued;   /* SHUTDOWN already returned this SOCF episode */
} sbb_socf_state_t;

void sbb_socf_init(sbb_socf_state_t *st);

/*
 * Feed one gauge read.
 *   read_valid:  the poll succeeded and the gauge was not found reset (ITPOR) - a failed
 *                read breaks "consecutive" and resets the count.
 *   flags:       Flags() of this read (ignored if !read_valid).
 *   usb_present: USB known present (expander valid AND /PGOOD asserted).
 * read_valid must come from sbb_gauge_read_plausible().
 * Only reads taken ON BATTERY count towards the 2 consecutive reads: a valid read with USB
 * present resets the count and re-arms SHUTDOWN (review F3), so SOCF after a USB visit
 * needs 2 fresh battery reads and then shuts down again.
 * An episode ends when a valid read shows SOCF clear. SHUTDOWN is returned at most once per
 * stretch on battery (a kill_power() that returns because the rail is held from elsewhere is
 * not retried every poll); LOG_USB at most once per episode, after 2 consecutive SOCF reads
 * on USB.
 */
sbb_socf_action_t sbb_socf_update(sbb_socf_state_t *st, bool read_valid, uint16_t flags,
                                  bool usb_present);

typedef struct {
    uint32_t uptime_ms;
    bool     gauge_valid;
    uint16_t voltage_mv;
    int16_t  current_ma;
    uint16_t soc_pct;
    uint16_t remaining_mah;
    uint16_t full_charge_mah;
    uint16_t flags;
    bool     usb_present;
    bool     shutting_down;
} sbb_battery_inputs_t;

/*
 * State priority: SOCF_SHUTDOWN (shutting_down) > ON_USB > GAUGE_INVALID > SOC1_LOW
 * (Flags SOC1 or SOCF) > NORMAL. Gauge fields are NA sentinels when !gauge_valid.
 */
void sbb_battery_report_build(const sbb_battery_inputs_t *in, sbb_battery_report_t *out);
