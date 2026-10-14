/*
 * sbb_internal.h - private interfaces between the signalbench_board modules.
 *
 * Module map:
 *   sbb_main.c  - sbb_init(), sbb_task, policies (button / LEDs / charge), console output
 *   sbb_i2c.c   - I2C0 bus, bus mutex, single-attempt transfers, bus recovery
 *   sbb_exp.c   - TCA9534 @0x20 driver (LEDs, CHG_SENSE, USB_PRESENT)
 *   sbb_gauge.c - BQ27411-G1 @0x55 driver (identification, config download, polling)
 *   sbb_dm.c    - pure data-memory block patch/checksum logic (host-testable)
 *
 * Concurrency: everything except sbb_init() and sbb_get_snapshot() runs in sbb_task.
 * The only ISR (PB_INT) just notifies sbb_task.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/i2c_master.h"
#include "sbb.h"

/* ---------------- board pins (SignalBench netlist) ---------------- */
#define SBB_PIN_I2C_SCL     0   /* GPIO0, 5.1k external pull-up */
#define SBB_PIN_I2C_SDA     1   /* GPIO1, 5.1k external pull-up */
#define SBB_PIN_GAUGE_PROG  2   /* GPIO2, BQ27411 PROG (net BAT_LOW, carries nothing): input, no pulls */
#define SBB_PIN_PB_INT      13  /* GPIO13, LTC2954-1 INT, open-drain active-low, 10k pull-up */
#define SBB_PIN_PWR_KILL    14  /* GPIO14, LTC2954-1 KILL, 100k pull-up, low >= 30 us = power off */

/* ---------------- I2C (sbb_i2c.c) ---------------- */
#define SBB_I2C_SCL_HZ          100000U
/* BQ27411 clock stretch <= 4 ms (SLUSBN7D 8.5.4.4 p.12) -> 10 ms SCL timeout */
#define SBB_I2C_SCL_WAIT_US     10000U
#define SBB_I2C_XFER_TIMEOUT_MS 50
#define SBB_I2C_LOCK_TIMEOUT_MS 100U

typedef enum { SBB_DEV_GAUGE = 0, SBB_DEV_EXP = 1 } sbb_dev_id_t;

esp_err_t sbb_i2c_init(void);
esp_err_t sbb_i2c_add_device(uint16_t addr7, i2c_master_dev_handle_t *out);
/* One attempt, bus mutex held internally. rlen == 0 -> write only. */
esp_err_t sbb_i2c_xfer(i2c_master_dev_handle_t dev, const uint8_t *w, size_t wlen,
                       uint8_t *r, size_t rlen);
/* Address-only probe (quiet on NACK): ESP_OK if the device ACKs. */
esp_err_t sbb_i2c_probe(uint16_t addr7);
/* Clear a stuck bus (9 SCL pulses + STOP inside the IDF driver). */
void sbb_i2c_recover(void);

/* ---------------- TCA9534 (sbb_exp.c) ---------------- */
typedef struct {
    bool chg_active;   /* P2 CHG_SENSE  (polarity-inverted: 1 = /CHG low = charging) */
    bool usb_present;  /* P3 USB_PRESENT (polarity-inverted: 1 = /PGOOD low = valid input) */
} sbb_exp_inputs_t;

esp_err_t sbb_exp_init(void);                       /* full init sequence + read-back verify */
esp_err_t sbb_exp_read_inputs(sbb_exp_inputs_t *in);
esp_err_t sbb_exp_set_leds(bool led_g_on, bool led_a_on);
esp_err_t sbb_exp_verify(void);                     /* read back regs; re-init on mismatch */
bool sbb_exp_ready(void);

/* ---------------- BQ27411-G1 (sbb_gauge.c) ---------------- */
typedef struct {
    uint16_t voltage_mv;
    int16_t  current_ma;
    int16_t  power_mw;
    uint16_t soc_pct;
    uint16_t remaining_mah;
    uint16_t full_charge_mah;
    uint8_t  soh_pct;
    uint8_t  soh_status;
    uint16_t temp_raw_dk;   /* 0.1 K */
    uint16_t flags;
} sbb_gauge_data_t;

typedef struct {
    sbb_gauge_cfg_t cfg;
    uint16_t device_type;
    uint16_t chem_id;
    uint8_t  dm_code;
    uint16_t design_capacity_mah;
    const char *why;        /* config decision: por | marker | force | drift | none */
} sbb_gauge_boot_t;

/* Impedance Track learning state, for the console LEARN lines. */
#define SBB_GAUGE_RA_POINTS 15U
typedef struct {
    uint16_t ctrl_status;   /* CONTROL_STATUS: bit9 QMAX_UP, bit8 RES_UP, bit2 RUP_DIS, bit1 VOK */
    uint8_t  update_status; /* State Update Status: bit0 = Qmax learned */
    int16_t  qmax_raw;      /* Qmax Cell 0, 16384 = 100 % of Design Capacity */
    int16_t  ra[SBB_GAUGE_RA_POINTS]; /* R_a RAM, 2^-10 ohm */
} sbb_gauge_learn_t;

/* Blocking (seconds) - paces itself with sbb_sleep_service(), so LEDs/button stay live. */
void sbb_gauge_boot(sbb_gauge_boot_t *out);
esp_err_t sbb_gauge_poll(sbb_gauge_data_t *out);
bool sbb_gauge_present(void);
/* Blocking ~1-2 s (paced): CONTROL_STATUS + DM blocks 82/0 and 89/0. Read-only. */
esp_err_t sbb_gauge_learn_read(sbb_gauge_learn_t *out);

/* ---------------- services provided by sbb_main.c ---------------- */
/* Sleep for ms while servicing expander polling, LEDs, button and status output.
 * Only valid from sbb_task. Never touches the gauge (no re-entrancy). */
void sbb_sleep_service(uint32_t ms);
/* Rate-limited "SBB EVT I2C_ERR dev=<..> err=<..>" console event. */
void sbb_report_i2c_err(sbb_dev_id_t dev, esp_err_t err);
/* Console event line, printed with printf so it survives esp_log_level_set("*", NONE). */
void sbb_evt(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
uint32_t sbb_now_ms(void);
