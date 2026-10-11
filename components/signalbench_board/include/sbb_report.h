/*
 * sbb_report.h - battery status report handed to the application's transport
 *                (BLE "Battery SB frame", TLV 0xB0). Pure types, no ESP-IDF includes,
 *                so the frame encoder in main/ can be host-tested against it.
 *
 * Field meaning: validation/battery_can_chain/CONTRACT.md section 2 "Battery SB frame".
 * Fields the gauge could not read carry SBB_REPORT_NA_U16 / _I16 / _U8.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SBB_REPORT_NA_U16 0xFFFFU
#define SBB_REPORT_NA_I16 ((int16_t)0x7FFF)
#define SBB_REPORT_NA_U8  0xFFU

/* Battery frame "state" byte (CONTRACT.md section 2). */
#define SBB_BATT_STATE_NORMAL       0x00U
#define SBB_BATT_STATE_SOC1_LOW     0x01U
#define SBB_BATT_STATE_SOCF_SHUTDOWN 0x02U  /* SOCF -> shutting down now (final frame) */
#define SBB_BATT_STATE_ON_USB       0x03U
#define SBB_BATT_STATE_GAUGE_INVALID 0xFFU

typedef struct {
    uint32_t uptime_ms;
    uint16_t vbat_mv;
    int16_t  current_ma;   /* + = charging */
    uint8_t  soc_pct;
    uint16_t rm_mah;
    uint16_t fcc_mah;
    uint16_t gauge_flags;
    uint8_t  state;        /* SBB_BATT_STATE_* */
} sbb_battery_report_t;

/*
 * Transport hooks, registered by the application with sbb_set_report_sink().
 * All are called from sbb_task only (priority 2), never from an ISR.
 *   send:             non-blocking; return true only if the transport accepted the report.
 *   flushed:          optional; true when the transport has nothing left queued. Used to
 *                     wait (<= 1 s) for the final SOCF frame before power-off.
 *   prepare_shutdown: optional; called once before the final SOCF frame so the application
 *                     can stop competing traffic (e.g. pause the CAN stream).
 *   resume:           optional; called if the power-off did not happen (USB appeared, rail
 *                     held from elsewhere) to undo prepare_shutdown(). A Battery report with
 *                     the true state follows, so state 2 is not the last word.
 */
typedef struct {
    bool (*send)(const sbb_battery_report_t *report);
    bool (*flushed)(void);
    void (*prepare_shutdown)(void);
    void (*resume)(void);
} sbb_report_sink_t;

#ifdef __cplusplus
}
#endif
