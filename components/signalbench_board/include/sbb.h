/*
 * sbb.h - SignalBench board support (Charles): power button, charger status,
 *         status LEDs and BQ27411-G1 fuel gauge for the ESP32-H2 SignalBench board.
 *
 * Ownership: this component owns I2C0 (GPIO0/GPIO1), GPIO2 (gauge PROG, input
 * only), GPIO13 (LTC2954 PB_INT) and GPIO14 (LTC2954 KILL). It does NOT touch the
 * FPGA link, the LCD, BLE, or GPIO9 (BOOT button, polled by the application).
 *
 * Integration: call sbb_init() once, first thing in app_main(). It never aborts:
 * device errors are reported on the console ("SBB EVT I2C_ERR ...") and the
 * component degrades gracefully (e.g. gauge missing -> LEDs/button still work).
 *
 * Console contract (stable, a test procedure parses it): see README.md.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "driver/i2c_master.h"
#include "sbb_report.h"

#ifdef __cplusplus
extern "C" {
#endif

/* BQ27411-G1 Flags() bits, SLUUAS7B Table 4-4 p.22 (word = high byte << 8 | low byte). */
#define SBB_GAUGE_FLAG_OT        (1U << 15) /* over-temp  (gauge DIE temperature, no cell thermistor) */
#define SBB_GAUGE_FLAG_UT        (1U << 14) /* under-temp (gauge DIE temperature, no cell thermistor) */
#define SBB_GAUGE_FLAG_FC        (1U << 9)  /* full charge detected */
#define SBB_GAUGE_FLAG_CHG       (1U << 8)  /* fast charging allowed */
#define SBB_GAUGE_FLAG_OCVTAKEN  (1U << 7)
#define SBB_GAUGE_FLAG_ITPOR     (1U << 5)  /* gauge RAM config reset to OTP defaults */
#define SBB_GAUGE_FLAG_CFGUPMODE (1U << 4)
#define SBB_GAUGE_FLAG_BAT_DET   (1U << 3)
#define SBB_GAUGE_FLAG_SOC1      (1U << 2)  /* SOC <= SOC1 Set Threshold (low battery) */
#define SBB_GAUGE_FLAG_SOCF      (1U << 1)  /* SOC <= SOCF Set Threshold (final warning) */
#define SBB_GAUGE_FLAG_DSG       (1U << 0)

typedef enum {
    SBB_MODE_RUN = 0,      /* normal operation */
    SBB_MODE_CHGDISP = 1,  /* "looks off" while USB holds the rail up: ring off, amber = charge state */
} sbb_mode_t;

typedef enum {
    SBB_GAUGE_CFG_PENDING = 0, /* boot sequence not finished yet */
    SBB_GAUGE_CFG_WRITTEN,     /* full Typical config downloaded this boot */
    SBB_GAUGE_CFG_KEPT,        /* gauge RAM config still valid (ITPOR=0, DesignCapacity matches) */
    SBB_GAUGE_CFG_FAILED,      /* gauge missing / wrong device / sealed / I/O error */
} sbb_gauge_cfg_t;

/* Latest board snapshot. All fields are copied atomically by sbb_get_snapshot(). */
typedef struct {
    uint32_t seq;                 /* increments on every update */
    uint32_t uptime_s;            /* esp_timer uptime at last update */

    /* BQ27411-G1 (values from the last successful poll) */
    bool     gauge_valid;         /* last gauge poll succeeded */
    uint16_t voltage_mv;          /* Voltage() */
    int16_t  current_ma;          /* AverageCurrent(), + = charging */
    int16_t  power_mw;            /* AveragePower(),   + = charging */
    uint16_t soc_pct;             /* StateOfCharge() */
    uint16_t remaining_mah;       /* RemainingCapacity() */
    uint16_t full_charge_mah;     /* FullChargeCapacity() */
    uint8_t  soh_pct;             /* StateOfHealth() low byte */
    uint8_t  soh_status;          /* StateOfHealth() high byte */
    int16_t  temp_die_dc;         /* Temperature(), gauge die, 0.1 degC (NOT the cell) */
    uint16_t flags;               /* Flags(), see SBB_GAUGE_FLAG_* */

    /* Boot-time gauge identification */
    sbb_gauge_cfg_t gauge_cfg;
    uint16_t device_type;         /* expect 0x0421 */
    uint16_t chem_id;             /* expect 0x0128 (-G1A) */
    uint8_t  dm_code;             /* expect 0x80   (-G1A) */
    uint16_t design_capacity_mah; /* DesignCapacity() read back after config */

    /* TCA9534 / BQ24232 */
    bool     exp_valid;           /* expander reachable and configured */
    bool     charging;            /* BQ24232 /CHG asserted (debounced) */
    bool     usb_present;         /* BQ24232 /PGOOD asserted (debounced) */
    bool     charger_fault;       /* /CHG flashing ~2 Hz = safety-timer fault */
    bool     charge_full;         /* USB in, charge terminated (CHG_DONE edge or VBAT >= 4.05 V) */

    sbb_mode_t mode;
} sbb_snapshot_t;

/**
 * Bring up board support. Safe to call once at the very start of app_main();
 * a second call returns ESP_OK without doing anything.
 * Never aborts. Returns the first error seen (informational only) or ESP_OK.
 */
esp_err_t sbb_init(void);

/** Copy the latest snapshot. ESP_ERR_INVALID_ARG on NULL, ESP_ERR_INVALID_STATE before sbb_init(). */
esp_err_t sbb_get_snapshot(sbb_snapshot_t *out);

/** I2C0 bus handle (GPIO0 SCL / GPIO1 SDA, 100 kHz) for future users, NULL if bus init failed. */
i2c_master_bus_handle_t sbb_i2c_bus(void);

/**
 * Bus mutex. Any other user of sbb_i2c_bus() MUST hold it around its transactions so
 * multi-packet sequences to the gauge are never interleaved. Do not hold it longer than
 * a few ms. Note: the BQ27411 requires >= 66 us bus-free time between packets
 * addressed to it - foreign traffic between gauge packets is harmless.
 */
esp_err_t sbb_i2c_lock(TickType_t timeout_ticks);
void sbb_i2c_unlock(void);

/**
 * Register the transport for battery reports (BLE Battery SB frame). Copied; may be called
 * at any time, NULL clears it. Without a sink the SOCF policy still runs (EVT line, then
 * kill_power() without a final frame).
 *   - every CONFIG_SBB_BATT_REPORT_PERIOD_MS: sink->send() with the latest snapshot
 *   - SOCF shutdown: prepare_shutdown(), send() state 2, wait <= 1 s for flushed(), kill.
 */
void sbb_set_report_sink(const sbb_report_sink_t *sink);

/* Outcome of a remote (BLE POWER_OFF) power-off request, as predicted when it is made. */
typedef enum {
    SBB_POWEROFF_OUTCOME_OFF_NOW = 0,     /* RUN on battery: blink 3x, then KILL */
    SBB_POWEROFF_OUTCOME_LOOKS_OFF = 1,   /* RUN, USB holds the rail: blink 3x, then CHGDISP */
    SBB_POWEROFF_OUTCOME_ALREADY_OFF = 2, /* already CHGDISP: no-op */
} sbb_poweroff_outcome_t;

/**
 * Request the power-button short-press power-off from another task (not an ISR).
 * Never blocks: it only sets a flag that sbb_task picks up on its next top-level loop pass
 * (<= 50 ms, or after a running gauge sequence finishes; never in the middle of one).
 * sbb_task then runs exactly the RUN-mode tap path (EVT "BTN REMOTE_OFF", then "POWEROFF",
 * ring blinks 3 times, CHGDISP on USB / KILL on battery), independent of
 * CONFIG_SBB_POWEROFF_ON_SHORT_PRESS. In CHGDISP it is a no-op.
 * outcome (may be NULL) receives the prediction from the current snapshot.
 * Returns ESP_OK (accepted, or no-op when already looking off),
 *         ESP_ERR_NOT_FINISHED if a remote request is pending or running, or sbb_task is in
 *         any power-off path (tap, hold, SOCF, USB-out kill) (busy),
 *         ESP_ERR_INVALID_STATE before sbb_init().
 */
esp_err_t sbb_request_power_off(sbb_poweroff_outcome_t *outcome);

/** True while a remote power-off request is pending or running, or sbb_task is in any power-off path. */
bool sbb_power_off_pending(void);

#ifdef __cplusplus
}
#endif
