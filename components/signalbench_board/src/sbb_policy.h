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

typedef enum {
    SBB_SOCF_NONE = 0,      /* nothing to do */
    SBB_SOCF_LOG_USB,       /* SOCF confirmed but USB present: log once, never kill */
    SBB_SOCF_SHUTDOWN,      /* SOCF confirmed on battery: final frame, flush, kill_power() */
} sbb_socf_action_t;

typedef struct {
    uint8_t count;          /* consecutive valid reads with SOCF set (saturates at 2) */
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
 * An episode ends when a valid read shows SOCF clear; SHUTDOWN and LOG_USB are each
 * returned at most once per episode (a kill_power() that returns - USB arrived, rail fed
 * from elsewhere - is not retried every poll).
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
