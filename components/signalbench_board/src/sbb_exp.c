/*
 * sbb_exp.c - TCA9534 (U18) I/O expander @ 0x20.
 *
 * Register map: TI SCPS197D Table 3 p.19 (command byte) and Tables 4-7 p.20:
 *   0x00 Input Port (R), 0x01 Output Port (R/W, POR 0xFF),
 *   0x02 Polarity Inversion (R/W, POR 0x00), 0x03 Configuration (R/W, POR 0xFF, 1 = input).
 * Polarity inversion applies to pins configured as inputs only (Table 6 text p.20).
 * Address 0x20 = 0100 A2 A1 A0 with A2..A0 = 000 per the SignalBench netlist [HARDWARE-VERIFY].
 *
 * Port map (SignalBench netlist):
 *   P0 LED_G_DRV  out, 1 = LED on   (swap with P1 via CONFIG_SBB_LED_SWAP)
 *   P1 LED_A_DRV  out, 1 = LED on
 *   P2 CHG_SENSE  in,  BQ24232 /CHG (open-drain, 1k pull-up), active-low -> inverted
 *   P3 USB_PRESENT in, BQ24232 /PGOOD (open-drain, 10k pull-up), active-low -> inverted
 *   P4..P7 unconnected -> outputs driven low (never floating)
 *
 * The TCA9534 only resets on power loss (SCPS197D 8.1 Overview p.15: no reset pin, POR
 * only), so it is fully
 * initialised on EVERY MCU boot, in this order (Config last so the 0xFF output latch
 * never reaches the LED pins):
 *   Output <- 0x00, Polarity <- 0x0C, Config <- 0x0C
 * The expander has no INT line on this board: inputs are polled by sbb_task.
 *
 * Shared state: s_out_shadow / s_ready are only touched from sbb_task (and sbb_init
 * before the task exists) - no locking needed.
 */
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "sbb_internal.h"

static const char *TAG = "SBB";

#define EXP_ADDR            0x20U
#define EXP_REG_INPUT       0x00U
#define EXP_REG_OUTPUT      0x01U
#define EXP_REG_POLARITY    0x02U
#define EXP_REG_CONFIG      0x03U

#define EXP_BIT_P0          (1U << 0)
#define EXP_BIT_P1          (1U << 1)
#define EXP_BIT_CHG_SENSE   (1U << 2)
#define EXP_BIT_USB_PRESENT (1U << 3)

#if CONFIG_SBB_LED_SWAP
#define EXP_BIT_LED_G       EXP_BIT_P1
#define EXP_BIT_LED_A       EXP_BIT_P0
#else
#define EXP_BIT_LED_G       EXP_BIT_P0
#define EXP_BIT_LED_A       EXP_BIT_P1
#endif

#define EXP_INPUT_MASK      ((uint8_t)(EXP_BIT_CHG_SENSE | EXP_BIT_USB_PRESENT)) /* 0x0C */
#define EXP_POLARITY_VALUE  EXP_INPUT_MASK  /* invert both active-low inputs */
#define EXP_CONFIG_VALUE    EXP_INPUT_MASK  /* P2,P3 inputs; P0,P1,P4..P7 outputs */
#define EXP_OUTPUT_ALLOWED  ((uint8_t)(EXP_BIT_P0 | EXP_BIT_P1)) /* P4..P7 always 0 */

#define EXP_RETRIES         3U

static i2c_master_dev_handle_t s_dev;
static uint8_t s_out_shadow;   /* last value written to the Output Port */
static bool s_ready;

static esp_err_t exp_xfer_retry(const uint8_t *w, size_t wlen, uint8_t *r, size_t rlen)
{
    esp_err_t err = ESP_FAIL;

    for (uint32_t attempt = 0U; attempt < EXP_RETRIES; attempt++) {
        err = sbb_i2c_xfer(s_dev, w, wlen, r, rlen);
        if (err == ESP_OK) {
            return ESP_OK;
        }
        /* Backoff 1, 2 ticks; then recover the bus before the final attempt. */
        if (attempt == (EXP_RETRIES - 2U)) {
            sbb_i2c_recover();
        }
        vTaskDelay((TickType_t)(attempt + 1U));
    }
    return err;
}

static esp_err_t exp_write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return exp_xfer_retry(buf, sizeof(buf), NULL, 0U);
}

static esp_err_t exp_read_reg(uint8_t reg, uint8_t *val)
{
    return exp_xfer_retry(&reg, 1U, val, 1U);
}

esp_err_t sbb_exp_init(void)
{
    esp_err_t err;
    uint8_t rb_out = 0U;
    uint8_t rb_pol = 0U;
    uint8_t rb_cfg = 0U;

    s_ready = false;
    if (s_dev == NULL) {
        err = sbb_i2c_add_device(EXP_ADDR, &s_dev);
        if (err != ESP_OK) {
            return err;
        }
    }

    /* Order matters, see file header. LEDs start OFF; caller sets them afterwards. */
    s_out_shadow = 0x00U;
    err = exp_write_reg(EXP_REG_OUTPUT, s_out_shadow);
    if (err == ESP_OK) {
        err = exp_write_reg(EXP_REG_POLARITY, EXP_POLARITY_VALUE);
    }
    if (err == ESP_OK) {
        err = exp_write_reg(EXP_REG_CONFIG, EXP_CONFIG_VALUE);
    }
    /* Read-back verification: never assume a write landed. */
    if (err == ESP_OK) {
        err = exp_read_reg(EXP_REG_OUTPUT, &rb_out);
    }
    if (err == ESP_OK) {
        err = exp_read_reg(EXP_REG_POLARITY, &rb_pol);
    }
    if (err == ESP_OK) {
        err = exp_read_reg(EXP_REG_CONFIG, &rb_cfg);
    }
    if ((err == ESP_OK) &&
        ((rb_out != s_out_shadow) || (rb_pol != EXP_POLARITY_VALUE) || (rb_cfg != EXP_CONFIG_VALUE))) {
        ESP_LOGW(TAG, "TCA9534 read-back mismatch out=0x%02X pol=0x%02X cfg=0x%02X",
                 rb_out, rb_pol, rb_cfg);
        err = ESP_ERR_INVALID_RESPONSE;
    }
    s_ready = (err == ESP_OK);
    return err;
}

bool sbb_exp_ready(void)
{
    return s_ready;
}

esp_err_t sbb_exp_read_inputs(sbb_exp_inputs_t *in)
{
    uint8_t v = 0U;
    esp_err_t err;

    if (in == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    err = exp_read_reg(EXP_REG_INPUT, &v);
    if (err == ESP_OK) {
        /* Polarity register inverts P2/P3, so 1 = asserted (pin low). */
        in->chg_active = ((v & EXP_BIT_CHG_SENSE) != 0U);
        in->usb_present = ((v & EXP_BIT_USB_PRESENT) != 0U);
    }
    return err;
}

esp_err_t sbb_exp_set_leds(bool led_g_on, bool led_a_on)
{
    uint8_t out = 0x00U;
    esp_err_t err;

    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (led_g_on) {
        out |= (uint8_t)EXP_BIT_LED_G;
    }
    if (led_a_on) {
        out |= (uint8_t)EXP_BIT_LED_A;
    }
    out &= EXP_OUTPUT_ALLOWED;
    if (out == s_out_shadow) {
        return ESP_OK;
    }
    err = exp_write_reg(EXP_REG_OUTPUT, out);
    if (err == ESP_OK) {
        s_out_shadow = out;
    }
    return err;
}

esp_err_t sbb_exp_verify(void)
{
    uint8_t rb_out = 0U;
    uint8_t rb_pol = 0U;
    uint8_t rb_cfg = 0U;
    esp_err_t err;

    if (!s_ready) {
        return sbb_exp_init();
    }
    err = exp_read_reg(EXP_REG_CONFIG, &rb_cfg);
    if (err == ESP_OK) {
        err = exp_read_reg(EXP_REG_POLARITY, &rb_pol);
    }
    if (err == ESP_OK) {
        err = exp_read_reg(EXP_REG_OUTPUT, &rb_out);
    }
    if (err != ESP_OK) {
        s_ready = false;
        return err;
    }
    if ((rb_cfg != EXP_CONFIG_VALUE) || (rb_pol != EXP_POLARITY_VALUE) || (rb_out != s_out_shadow)) {
        /* Expander brown-out / upset (POR state 0xFF would light both LEDs). Re-init.
         * The caller re-applies the LED pattern on its next update. */
        ESP_LOGW(TAG, "TCA9534 state lost (cfg=0x%02X pol=0x%02X out=0x%02X), re-initialising",
                 rb_cfg, rb_pol, rb_out);
        return sbb_exp_init();
    }
    return ESP_OK;
}
