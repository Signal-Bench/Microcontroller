/*
 * sbb_i2c.c - I2C0 bus ownership for the SignalBench board.
 *
 * Bus: I2C_NUM_0, SCL=GPIO0, SDA=GPIO1, external 5.1k pull-ups (internal pull-ups off),
 * 100 kHz (BQ27411 allows multi-byte writes only at <= 100 kHz, SLUSBN7D 8.5.4.3 p.11).
 *
 * Shared resource: the bus. Protection: s_bus_mutex (static, priority-inheriting
 * FreeRTOS mutex), taken around every transaction here and exposed to future users
 * via sbb_i2c_lock()/sbb_i2c_unlock(). The IDF driver also serialises internally.
 *
 * Memory: the IDF bus/device objects are heap-allocated once in sbb_init() (init only).
 */
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

#include "sbb_internal.h"

static const char *TAG = "SBB";

static StaticSemaphore_t s_bus_mutex_buf;
static SemaphoreHandle_t s_bus_mutex;
static i2c_master_bus_handle_t s_bus;

esp_err_t sbb_i2c_init(void)
{
    esp_err_t err;

    if (s_bus_mutex == NULL) {
        s_bus_mutex = xSemaphoreCreateMutexStatic(&s_bus_mutex_buf);
        if (s_bus_mutex == NULL) {
            return ESP_ERR_NO_MEM; /* cannot happen with static storage; defensive */
        }
    }
    if (s_bus != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.i2c_port = I2C_NUM_0;
    cfg.sda_io_num = (gpio_num_t)SBB_PIN_I2C_SDA;
    cfg.scl_io_num = (gpio_num_t)SBB_PIN_I2C_SCL;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7U;           /* IDF-recommended typical value */
    cfg.intr_priority = 0;                /* driver default (1..3) */
    cfg.trans_queue_depth = 0U;           /* synchronous transactions only */
    cfg.flags.enable_internal_pullup = 0; /* board has 5.1k external pull-ups */

    err = i2c_new_master_bus(&cfg, &s_bus);
    if (err != ESP_OK) {
        s_bus = NULL;
        ESP_LOGE(TAG, "i2c_new_master_bus failed: %s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t sbb_i2c_add_device(uint16_t addr7, i2c_master_dev_handle_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *out = NULL;
    if (s_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    i2c_device_config_t dcfg;
    memset(&dcfg, 0, sizeof(dcfg));
    dcfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dcfg.device_address = addr7;
    dcfg.scl_speed_hz = SBB_I2C_SCL_HZ;
    dcfg.scl_wait_us = SBB_I2C_SCL_WAIT_US;
    return i2c_master_bus_add_device(s_bus, &dcfg, out);
}

esp_err_t sbb_i2c_xfer(i2c_master_dev_handle_t dev, const uint8_t *w, size_t wlen,
                       uint8_t *r, size_t rlen)
{
    esp_err_t err;

    if ((dev == NULL) || (w == NULL) || (wlen == 0U) || ((rlen != 0U) && (r == NULL))) {
        return ESP_ERR_INVALID_ARG;
    }
    err = sbb_i2c_lock(pdMS_TO_TICKS(SBB_I2C_LOCK_TIMEOUT_MS));
    if (err != ESP_OK) {
        return err;
    }
    if (rlen == 0U) {
        err = i2c_master_transmit(dev, w, wlen, SBB_I2C_XFER_TIMEOUT_MS);
    } else {
        err = i2c_master_transmit_receive(dev, w, wlen, r, rlen, SBB_I2C_XFER_TIMEOUT_MS);
    }
    sbb_i2c_unlock();
    return err;
}

esp_err_t sbb_i2c_probe(uint16_t addr7)
{
    esp_err_t err;

    if (s_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    err = sbb_i2c_lock(pdMS_TO_TICKS(SBB_I2C_LOCK_TIMEOUT_MS));
    if (err != ESP_OK) {
        return err;
    }
    /* Address-only probe: NACK -> ESP_ERR_NOT_FOUND without driver error logging. */
    err = i2c_master_probe(s_bus, addr7, SBB_I2C_XFER_TIMEOUT_MS);
    sbb_i2c_unlock();
    return err;
}

void sbb_i2c_recover(void)
{
    if (s_bus == NULL) {
        return;
    }
    if (sbb_i2c_lock(pdMS_TO_TICKS(SBB_I2C_LOCK_TIMEOUT_MS)) != ESP_OK) {
        return;
    }
    /* i2c_master_bus_reset(): FSM reset + bus clear (SCL pulses + STOP). */
    esp_err_t err = i2c_master_bus_reset(s_bus);
    sbb_i2c_unlock();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "i2c bus reset failed: %s", esp_err_to_name(err));
    }
}

i2c_master_bus_handle_t sbb_i2c_bus(void)
{
    return s_bus;
}

esp_err_t sbb_i2c_lock(TickType_t timeout_ticks)
{
    if (s_bus_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return (xSemaphoreTake(s_bus_mutex, timeout_ticks) == pdTRUE) ? ESP_OK : ESP_ERR_TIMEOUT;
}

void sbb_i2c_unlock(void)
{
    if (s_bus_mutex != NULL) {
        (void)xSemaphoreGive(s_bus_mutex);
    }
}
