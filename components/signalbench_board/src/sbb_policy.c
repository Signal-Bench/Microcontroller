/*
 * sbb_policy.c - pure decision logic, see sbb_policy.h. No ESP-IDF includes.
 */
#include "sbb_policy.h"

#include <stddef.h>
#include <string.h>

/* BQ27411-G1 Flags() bits, SLUUAS7B Table 4-4 p.22 (duplicated from sbb.h, which pulls in
 * ESP-IDF headers; a build-time check in sbb_main.c keeps them equal). */
#define POLICY_FLAG_SOC1 (1U << 2)
#define POLICY_FLAG_SOCF (1U << 1)
#define POLICY_FLAG_BAT_DET   (1U << 3)
#define POLICY_FLAG_CFGUPMODE (1U << 4)
#define POLICY_FLAG_ITPOR     (1U << 5)

bool sbb_gauge_read_plausible(const sbb_gauge_sample_t *s)
{
    return (s != NULL) && s->io_ok &&
           ((s->flags & POLICY_FLAG_BAT_DET) != 0U) &&
           ((s->flags & (POLICY_FLAG_CFGUPMODE | POLICY_FLAG_ITPOR)) == 0U) &&
           (s->ms_since_gauge_boot >= SBB_GAUGE_SETTLE_MS) &&
           (s->voltage_mv >= SBB_GAUGE_VBAT_MIN_MV) && (s->voltage_mv <= SBB_GAUGE_VBAT_MAX_MV) &&
           (s->soc_pct <= SBB_GAUGE_SOC_MAX_PCT);
}

void sbb_socf_init(sbb_socf_state_t *st)
{
    if (st != NULL) {
        memset(st, 0, sizeof(*st));
    }
}

sbb_socf_action_t sbb_socf_update(sbb_socf_state_t *st, bool read_valid, uint16_t flags,
                                  bool usb_present)
{
    sbb_socf_action_t action = SBB_SOCF_NONE;

    if (st == NULL) {
        return SBB_SOCF_NONE;
    }

    if (!read_valid) {
        /* Not a valid read: breaks the consecutive run. The episode (and its once-only
         * latches) only ends on a valid read that shows SOCF clear. */
        st->count = 0U;
        st->usb_count = 0U;
    } else if ((flags & POLICY_FLAG_SOCF) == 0U) {
        st->count = 0U;
        st->usb_count = 0U;
        st->usb_logged = false;
        st->shutdown_issued = false;
    } else if (usb_present) {
        /* On USB: never kill. Battery reads must start counting again after it, and a
         * shutdown already issued is re-armed for the next stretch on battery. */
        st->count = 0U;
        st->shutdown_issued = false;
        if (st->usb_count < SBB_SOCF_CONSECUTIVE_READS) {
            st->usb_count++;
        }
        if ((st->usb_count >= SBB_SOCF_CONSECUTIVE_READS) && !st->usb_logged) {
            st->usb_logged = true;
            action = SBB_SOCF_LOG_USB;
        }
    } else {
        st->usb_count = 0U;
        if (st->count < SBB_SOCF_CONSECUTIVE_READS) {
            st->count++;
        }
        if ((st->count >= SBB_SOCF_CONSECUTIVE_READS) && !st->shutdown_issued) {
            st->shutdown_issued = true;
            action = SBB_SOCF_SHUTDOWN;
        }
    }
    return action;
}

void sbb_battery_report_build(const sbb_battery_inputs_t *in, sbb_battery_report_t *out)
{
    if ((in == NULL) || (out == NULL)) {
        return;
    }
    out->uptime_ms = in->uptime_ms;
    if (in->gauge_valid) {
        out->vbat_mv = in->voltage_mv;
        out->current_ma = in->current_ma;
        out->soc_pct = (in->soc_pct >= SBB_REPORT_NA_U8) ? (uint8_t)(SBB_REPORT_NA_U8 - 1U)
                                                          : (uint8_t)in->soc_pct;
        out->rm_mah = in->remaining_mah;
        out->fcc_mah = in->full_charge_mah;
        out->gauge_flags = in->flags;
    } else {
        out->vbat_mv = SBB_REPORT_NA_U16;
        out->current_ma = SBB_REPORT_NA_I16;
        out->soc_pct = SBB_REPORT_NA_U8;
        out->rm_mah = SBB_REPORT_NA_U16;
        out->fcc_mah = SBB_REPORT_NA_U16;
        out->gauge_flags = SBB_REPORT_NA_U16;
    }

    if (in->shutting_down) {
        out->state = SBB_BATT_STATE_SOCF_SHUTDOWN;
    } else if (in->usb_present) {
        out->state = SBB_BATT_STATE_ON_USB;
    } else if (!in->gauge_valid) {
        out->state = SBB_BATT_STATE_GAUGE_INVALID;
    } else if ((in->flags & (POLICY_FLAG_SOC1 | POLICY_FLAG_SOCF)) != 0U) {
        out->state = SBB_BATT_STATE_SOC1_LOW;
    } else {
        out->state = SBB_BATT_STATE_NORMAL;
    }
}
