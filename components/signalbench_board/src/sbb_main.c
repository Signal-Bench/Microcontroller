/*
 * sbb_main.c - SignalBench board support: init, sbb_task, policies, console contract.
 *
 * Architecture
 *   sbb_init() (app_main context, fast, never aborts):
 *     1. GPIO14 (LTC2954 KILL) and GPIO2 (gauge PROG) -> input, no pulls (safe state).
 *     2. I2C0 bus, then TCA9534 init immediately (its port pins float until configured)
 *        and LED_G on.
 *     3. GPIO13 (PB_INT) falling-edge input, sbb_task (static), GPIO ISR -> task notify.
 *   sbb_task (prio 2, static stack):
 *     - gauge state machine: detect/boot (config download) -> poll; re-detect every
 *       CONFIG_SBB_GAUGE_RETRY_MS while absent (gauge is powered from the cell).
 *     - sbb_sleep_service(): 50 ms ticks; expander poll at 10 Hz, register verify at 1 Hz,
 *       LED patterns, button policy, status line. Runs during long gauge sequences too.
 *
 * Shared resources
 *   s_snap        : task writes, any task reads via sbb_get_snapshot(); s_snap_mux
 *                   critical section (copy of ~60 bytes).
 *   s_btn_pending : task-local; the ISR only does vTaskNotifyGiveFromISR().
 *   I2C bus       : sbb_i2c.c mutex.
 *
 * Timing: ISR WCET is a single FreeRTOS notify (~2 us). No blocking in ISR.
 * Memory: static task stack (CONFIG_SBB_TASK_STACK_SIZE) + TCB in .bss; heap use only
 *         inside the IDF I2C/GPIO drivers during sbb_init().
 */
#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_uart.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "sbb_internal.h"

static const char *TAG = "SBB";

#define SBB_TASK_PRIO            2U      /* below the application's 3..5 and Bluedroid */
#define SBB_TICK_MS              50U
#define SBB_EXP_POLL_MS          100U    /* >= 5 Hz required (no expander INT line) */
#define SBB_EXP_VERIFY_MS        1000U
#define SBB_USB_DEBOUNCE_SAMPLES 2U      /* 200 ms */
/* /CHG debounce must exceed the 2 Hz fault flash half-period (250 ms)
 * [SLUS821J §8.4.1.6 Table 4 p.26: safety timers expired -> "Flashing at 2Hz"] */
#define SBB_CHG_STABLE_MS        600U
#define SBB_CHG_FAULT_EDGES      6U      /* 3 full flash cycles ... */
#define SBB_CHG_FAULT_WINDOW_MS  2500U   /* ... within 2.5 s (expected 1.25 s at 2 Hz) */
#define SBB_CHG_FAULT_CLEAR_MS   1500U   /* steady this long -> fault over */
#define SBB_PB_LOCKOUT_MS        300U
/* LTC2954 ignores PB/KILL for t_KILL,ON_BLANK = 400..650 ms after turn-on
 * [LTC2954 DS Electrical Characteristics p.3, Note 3]; ignore PB_INT edges shortly after
 * boot so a long turn-on press is not taken as an off request. [HARDWARE-VERIFY] */
#define SBB_PB_IGNORE_AFTER_BOOT_MS 1000U
#define SBB_POWEROFF_BLINK_MS    100U    /* 3 x (100 on + 100 off) = 600 ms */
#define SBB_POWEROFF_GIVEUP_MS   3000U
#define SBB_GAUGE_CFG_RETRY_MS   60000U  /* retry a failed config of a present 0x0421 gauge */
#define SBB_STACK_LOG_MS         60000U
#define SBB_LINE_MAX             192U

/* ---------------- state ---------------- */
static bool s_inited;
static TaskHandle_t s_task;
static StaticTask_t s_task_tcb;
static StackType_t s_task_stack[CONFIG_SBB_TASK_STACK_SIZE / sizeof(StackType_t)];

static portMUX_TYPE s_snap_mux = portMUX_INITIALIZER_UNLOCKED;
static sbb_snapshot_t s_snap;   /* published copy (shared) */
static sbb_snapshot_t s_work;   /* task-owned working copy */

static bool s_dev_err[2];       /* I2C error state per device, for once-per-change events */

/* task-local */
static bool s_btn_pending;
static uint32_t s_last_press_ms;
static bool s_press_seen;
static uint32_t s_t_exp_poll, s_t_exp_verify, s_t_status, s_t_stack;
static bool s_exp_first = true;
static uint32_t s_usb_cnt;
static bool s_chg_raw;
static uint32_t s_chg_last_change_ms;
static uint32_t s_chg_edges[SBB_CHG_FAULT_EDGES];
static uint32_t s_chg_edge_count;
static uint32_t s_chg_edge_idx;

/* ---------------- helpers ---------------- */
uint32_t sbb_now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

void sbb_evt(const char *fmt, ...)
{
    char buf[SBB_LINE_MAX];
    va_list ap;

    va_start(ap, fmt);
    (void)vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    /* printf, not ESP_LOG: must survive esp_log_level_set("*", ESP_LOG_NONE). One call per
     * line so the stdio lock keeps it whole. */
    printf("SBB EVT %s\n", buf);
}

static const char *dev_name(sbb_dev_id_t dev)
{
    return (dev == SBB_DEV_GAUGE) ? "GAUGE" : "EXP";
}

void sbb_report_i2c_err(sbb_dev_id_t dev, esp_err_t err)
{
    const uint32_t i = (dev == SBB_DEV_GAUGE) ? 0U : 1U;
    if (!s_dev_err[i]) {           /* once per ok -> error state change */
        s_dev_err[i] = true;
        sbb_evt("I2C_ERR dev=%s err=%s", dev_name(dev), esp_err_to_name(err));
    }
}

static void report_i2c_ok(sbb_dev_id_t dev)
{
    const uint32_t i = (dev == SBB_DEV_GAUGE) ? 0U : 1U;
    if (s_dev_err[i]) {
        s_dev_err[i] = false;
        ESP_LOGI(TAG, "%s I2C recovered", dev_name(dev));
    }
}

static void publish(void)
{
    s_work.uptime_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
    taskENTER_CRITICAL(&s_snap_mux);
    s_work.seq = s_snap.seq + 1U;
    s_snap = s_work;
    taskEXIT_CRITICAL(&s_snap_mux);
}

static void console_flush(void)
{
    (void)fflush(stdout);
#if CONFIG_ESP_CONSOLE_UART
    esp_rom_output_tx_wait_idle((uint8_t)CONFIG_ESP_CONSOLE_UART_NUM);
#endif
}

static bool usb_known_present(void)
{
    return s_work.exp_valid && s_work.usb_present;
}

/* ---------------- power-off ---------------- */
static void enter_chgdisp(void)
{
    s_work.mode = SBB_MODE_CHGDISP;
    sbb_evt("CHGDISP");
}

static void do_poweroff(void)
{
    sbb_exp_inputs_t in;

    sbb_evt("POWEROFF");
    console_flush();

    for (uint32_t i = 0U; i < 3U; i++) {
        (void)sbb_exp_set_leds(true, false);
        vTaskDelay(pdMS_TO_TICKS(SBB_POWEROFF_BLINK_MS));
        (void)sbb_exp_set_leds(false, false);
        vTaskDelay(pdMS_TO_TICKS(SBB_POWEROFF_BLINK_MS));
    }
    (void)sbb_exp_set_leds(false, false);

    /* Last-moment re-check: USB plugged during the blink -> charge display instead. */
    if ((sbb_exp_read_inputs(&in) == ESP_OK) && in.usb_present) {
        s_work.usb_present = true;
        enter_chgdisp();
        return;
    }
    console_flush();

    /* [SAFETY-CRITICAL] Latch level 0 BEFORE enabling the driver so the pin never
     * drives high. KILL low >= 30 us releases EN (LTC2954 t_KILL(PW), p.3). */
    (void)gpio_set_level((gpio_num_t)SBB_PIN_PWR_KILL, 0);
    (void)gpio_set_direction((gpio_num_t)SBB_PIN_PWR_KILL, GPIO_MODE_OUTPUT);
    vTaskDelay(pdMS_TO_TICKS(SBB_POWEROFF_GIVEUP_MS));

    /* Still alive: rail fed from elsewhere (bench supply / debugger) or LTC2954 fault.
     * Release KILL (100k pull-up) and resume normal operation. */
    (void)gpio_set_direction((gpio_num_t)SBB_PIN_PWR_KILL, GPIO_MODE_INPUT);
    ESP_LOGE(TAG, "power-off did not take effect within %u ms; KILL released, resuming",
             (unsigned)SBB_POWEROFF_GIVEUP_MS);
    s_work.mode = SBB_MODE_RUN;
}

static void handle_button(uint32_t now)
{
    if (now < SBB_PB_IGNORE_AFTER_BOOT_MS) {
        return;
    }
    if (s_press_seen && ((now - s_last_press_ms) < SBB_PB_LOCKOUT_MS)) {
        return;
    }
    s_press_seen = true;
    s_last_press_ms = now;
    sbb_evt("BTN press");

    if (usb_known_present()) {
        enter_chgdisp();      /* never kill while charging */
        return;
    }
#if CONFIG_SBB_POWEROFF_ON_SHORT_PRESS
    do_poweroff();
#else
    ESP_LOGI(TAG, "power-off on short press disabled (CONFIG_SBB_POWEROFF_ON_SHORT_PRESS)");
#endif
}

/* ---------------- expander / charger ---------------- */
static bool chg_fault_active(uint32_t now)
{
    if (s_chg_edge_count < SBB_CHG_FAULT_EDGES) {
        return false;
    }
    /* s_chg_edge_idx points at the oldest stored edge */
    const uint32_t oldest = s_chg_edges[s_chg_edge_idx];
    return ((now - oldest) <= SBB_CHG_FAULT_WINDOW_MS) &&
           ((now - s_chg_last_change_ms) < SBB_CHG_FAULT_CLEAR_MS);
}

static void on_usb_change(bool present)
{
    s_work.usb_present = present;
    if (present) {
        sbb_evt("USB_IN");
    } else {
        sbb_evt("USB_OUT");
        if (s_work.mode == SBB_MODE_CHGDISP) {
#if CONFIG_SBB_CHGDISP_POWEROFF_ON_USB_OUT
            do_poweroff();
#else
            s_work.mode = SBB_MODE_RUN;
#endif
        }
    }
}

static void poll_expander(uint32_t now)
{
    sbb_exp_inputs_t in;
    esp_err_t err;

    if (!sbb_exp_ready()) {
        err = sbb_exp_init();
        if (err != ESP_OK) {
            s_work.exp_valid = false;
            sbb_report_i2c_err(SBB_DEV_EXP, err);
            return;
        }
    }
    err = sbb_exp_read_inputs(&in);
    if (err != ESP_OK) {
        s_work.exp_valid = false;
        sbb_report_i2c_err(SBB_DEV_EXP, err);
        return;
    }
    report_i2c_ok(SBB_DEV_EXP);
    s_work.exp_valid = true;

    if (s_exp_first) {
        /* Initial state is reported as transitions from an idle board. */
        s_exp_first = false;
        s_chg_raw = in.chg_active;
        s_chg_last_change_ms = now;
        s_work.charging = in.chg_active;
        if (in.usb_present) {
            on_usb_change(true);
        }
        if (in.chg_active) {
            sbb_evt("CHG_START");
        }
        return;
    }

    /* USB_PRESENT (/PGOOD): 2-sample debounce */
    if (in.usb_present != s_work.usb_present) {
        if (++s_usb_cnt >= SBB_USB_DEBOUNCE_SAMPLES) {
            s_usb_cnt = 0U;
            on_usb_change(in.usb_present);
        }
    } else {
        s_usb_cnt = 0U;
    }

    /* CHG_SENSE (/CHG): edge log for the 2 Hz fault detector */
    if (in.chg_active != s_chg_raw) {
        s_chg_raw = in.chg_active;
        s_chg_last_change_ms = now;
        s_chg_edges[s_chg_edge_idx] = now;
        s_chg_edge_idx = (s_chg_edge_idx + 1U) % SBB_CHG_FAULT_EDGES;
        if (s_chg_edge_count < SBB_CHG_FAULT_EDGES) {
            s_chg_edge_count++;
        }
    }
    const bool fault = chg_fault_active(now);
    if (fault && !s_work.charger_fault) {
        sbb_evt("CHG_FAULT");
    }
    s_work.charger_fault = fault;

    /* Debounced charging state (ignored while flashing) */
    if (!fault && (s_chg_raw != s_work.charging) &&
        ((now - s_chg_last_change_ms) >= SBB_CHG_STABLE_MS)) {
        s_work.charging = s_chg_raw;
        if (s_work.charging) {
            sbb_evt("CHG_START");
        } else if (s_work.usb_present) {
            sbb_evt("CHG_DONE");   /* /CHG released with input still valid = termination */
        } else {
            /* input removed: reported as USB_OUT, not CHG_DONE */
        }
    }
}

static void update_leds(uint32_t now)
{
    bool g;
    bool a;

    if (!s_work.exp_valid) {
        return;
    }
    /* LED_G: power/run - solid in RUN, 1 Hz blink in charge-display mode */
    g = (s_work.mode == SBB_MODE_CHGDISP) ? (((now / 500U) & 1U) == 0U) : true;
    /* LED_A priority: charger fault 4 Hz > charging solid > low battery (SOC1) 1 Hz > off */
    if (s_work.charger_fault) {
        a = (((now / 125U) & 1U) == 0U);
    } else if (s_work.charging) {
        a = true;
    } else if (s_work.gauge_valid && ((s_work.flags & SBB_GAUGE_FLAG_SOC1) != 0U)) {
        a = (((now / 500U) & 1U) == 0U);
    } else {
        a = false;
    }
    esp_err_t err = sbb_exp_set_leds(g, a);
    if (err != ESP_OK) {
        sbb_report_i2c_err(SBB_DEV_EXP, err);
    }
}

/* ---------------- console status line (EXACT format, parsed by a test procedure) ---- */
static void print_status(void)
{
    char line[SBB_LINE_MAX];
    const char *mode = (s_work.mode == SBB_MODE_CHGDISP) ? "CHGDISP" : "RUN";
    const unsigned long t = (unsigned long)(esp_timer_get_time() / 1000000LL);
    const int chg = s_work.charging ? 1 : 0;
    const int usb = s_work.usb_present ? 1 : 0;

    if (s_work.gauge_valid) {
        const int32_t dc = s_work.temp_die_dc;
        const int32_t mag = (dc < 0) ? -dc : dc;
        (void)snprintf(line, sizeof(line),
                       "SBB t=%lu VBAT=%umV I=%dmA SOC=%u%% RM=%umAh FCC=%umAh TDIE=%s%ld.%ldC "
                       "CHG=%d USB=%d FLAGS=0x%04X MODE=%s",
                       t, (unsigned)s_work.voltage_mv, (int)s_work.current_ma, (unsigned)s_work.soc_pct,
                       (unsigned)s_work.remaining_mah, (unsigned)s_work.full_charge_mah,
                       (dc < 0) ? "-" : "", (long)(mag / 10), (long)(mag % 10),
                       chg, usb, (unsigned)s_work.flags, mode);
    } else {
        /* Gauge absent (no cell -> gauge unpowered): NA instead of stale numbers. */
        (void)snprintf(line, sizeof(line),
                       "SBB t=%lu VBAT=NAmV I=NAmA SOC=NA%% RM=NAmAh FCC=NAmAh TDIE=NAC "
                       "CHG=%d USB=%d FLAGS=0xNA MODE=%s",
                       t, chg, usb, mode);
    }
    printf("%s\n", line);
}

/* ---------------- service loop ---------------- */
static void service(void)
{
    const uint32_t now = sbb_now_ms();

    if (s_btn_pending) {
        s_btn_pending = false;
        handle_button(now);
    }
    if ((now - s_t_exp_poll) >= SBB_EXP_POLL_MS) {
        s_t_exp_poll = now;
        poll_expander(now);
    }
    if ((now - s_t_exp_verify) >= SBB_EXP_VERIFY_MS) {
        s_t_exp_verify = now;
        if (sbb_exp_ready()) {
            esp_err_t err = sbb_exp_verify();
            if (err != ESP_OK) {
                s_work.exp_valid = false;
                sbb_report_i2c_err(SBB_DEV_EXP, err);
            }
        }
    }
    update_leds(now);
    if ((now - s_t_status) >= (uint32_t)CONFIG_SBB_STATUS_PERIOD_MS) {
        s_t_status = now;
        print_status();
    }
    publish();
}

void sbb_sleep_service(uint32_t ms)
{
    if ((s_task == NULL) || (xTaskGetCurrentTaskHandle() != s_task)) {
        TickType_t t = pdMS_TO_TICKS(ms);
        vTaskDelay((t == 0U) ? 1U : t);
        return;
    }
    const uint32_t start = sbb_now_ms();
    uint32_t el = 0U;
    do {
        const uint32_t rem = (ms > el) ? (ms - el) : 0U;
        TickType_t t = pdMS_TO_TICKS((rem < SBB_TICK_MS) ? rem : SBB_TICK_MS);
        if (t == 0U) {
            t = 1U;
        }
        if (ulTaskNotifyTake(pdTRUE, t) > 0U) {
            s_btn_pending = true;
        }
        service();
        el = sbb_now_ms() - start;
    } while (el < ms);
}

/* ---------------- gauge state machine ---------------- */
static void gauge_store(const sbb_gauge_data_t *d)
{
    s_work.gauge_valid = true;
    s_work.voltage_mv = d->voltage_mv;
    s_work.current_ma = d->current_ma;
    s_work.power_mw = d->power_mw;
    s_work.soc_pct = d->soc_pct;
    s_work.remaining_mah = d->remaining_mah;
    s_work.full_charge_mah = d->full_charge_mah;
    s_work.soh_pct = d->soh_pct;
    s_work.soh_status = d->soh_status;
    s_work.flags = d->flags;
    /* 0.1 K -> 0.1 degC, rounded: T = raw/10 - 273.15 */
    const int32_t centi = ((int32_t)d->temp_raw_dk * 10) - 27315;
    s_work.temp_die_dc = (int16_t)((centi >= 0) ? ((centi + 5) / 10) : ((centi - 5) / 10));
}

static const char *cfg_name(sbb_gauge_cfg_t c)
{
    switch (c) {
    case SBB_GAUGE_CFG_WRITTEN: return "WRITTEN";
    case SBB_GAUGE_CFG_KEPT:    return "KEPT";
    case SBB_GAUGE_CFG_FAILED:  return "FAILED";
    case SBB_GAUGE_CFG_PENDING: /* fall through */
    default:                    return "FAILED";
    }
}

static void sbb_task(void *arg)
{
    enum { G_DETECT, G_RUN } gstate = G_DETECT;
    bool first_boot = true;
    uint32_t t_detect = 0U;
    uint32_t t_poll = 0U;
    uint32_t t_cfg_retry = 0U;
    bool cfg_retry_armed = false;
    (void)arg;

    s_t_exp_poll = s_t_exp_verify = s_t_status = s_t_stack = sbb_now_ms();

    for (;;) {
        const uint32_t now = sbb_now_ms();

        if ((gstate == G_DETECT) && (first_boot || ((now - t_detect) >= (uint32_t)CONFIG_SBB_GAUGE_RETRY_MS))) {
            sbb_gauge_boot_t b;
            sbb_gauge_boot(&b);       /* seconds; services LEDs/button meanwhile */
            t_detect = sbb_now_ms();
            if (sbb_gauge_present()) {
                report_i2c_ok(SBB_DEV_GAUGE);
                s_work.gauge_cfg = b.cfg;
                s_work.device_type = b.device_type;
                s_work.chem_id = b.chem_id;
                s_work.dm_code = b.dm_code;
                s_work.design_capacity_mah = b.design_capacity_mah;
                sbb_evt("BOOT gauge_cfg=%s devtype=0x%04X chem=0x%04X dm=0x%02X dcap=%u",
                        cfg_name(b.cfg), (unsigned)b.device_type, (unsigned)b.chem_id,
                        (unsigned)b.dm_code, (unsigned)b.design_capacity_mah);
                gstate = G_RUN;
                t_poll = sbb_now_ms() - (uint32_t)CONFIG_SBB_GAUGE_POLL_MS; /* poll now */
                cfg_retry_armed = ((b.cfg == SBB_GAUGE_CFG_FAILED) && (b.device_type == 0x0421U));
                t_cfg_retry = sbb_now_ms();
            } else {
                s_work.gauge_valid = false;
                s_work.gauge_cfg = SBB_GAUGE_CFG_FAILED;
                if (first_boot) {
                    sbb_evt("BOOT gauge_cfg=FAILED devtype=0x0000 chem=0x0000 dm=0x00 dcap=0");
                }
            }
            first_boot = false;
        }

        if ((gstate == G_RUN) && ((sbb_now_ms() - t_poll) >= (uint32_t)CONFIG_SBB_GAUGE_POLL_MS)) {
            sbb_gauge_data_t d;
            t_poll = sbb_now_ms();
            esp_err_t err = sbb_gauge_poll(&d);
            /* Only when the last config succeeded: SOFT_RESET clears ITPOR [TRM §2.4.3 p.10, Table 4-2
             * SOFT_RESET], so ITPOR=1 here means a NEW gauge reset. After a FAILED config ITPOR stays 1
             * and the 60 s cfg_retry path owns retries - don't re-trigger on every poll. */
            if ((err == ESP_OK) && (s_work.gauge_cfg != SBB_GAUGE_CFG_FAILED) &&
                ((d.flags & SBB_GAUGE_FLAG_ITPOR) != 0U) && ((d.flags & SBB_GAUGE_FLAG_CFGUPMODE) == 0U)) {
                /* Gauge reset itself between polls (cell blip, gauge watchdog, charger-fed brown-out
                 * with no cell): its RAM config is back to OTP defaults. Don't print numbers from an
                 * unconfigured gauge - re-identify and reconfigure now (re-emits BOOT). (review F1) */
                report_i2c_ok(SBB_DEV_GAUGE);
                sbb_evt("GAUGE_RESET flags=0x%04X - reconfiguring", (unsigned)d.flags);
                s_work.gauge_valid = false;
                gstate = G_DETECT;
                first_boot = true;
            } else if (err == ESP_OK) {
                report_i2c_ok(SBB_DEV_GAUGE);
                gauge_store(&d);
            } else {
                /* Cell removed / gauge brown-out: NA on the console, re-detect later
                 * (a re-powered gauge reports ITPOR=1 and gets reconfigured). */
                sbb_report_i2c_err(SBB_DEV_GAUGE, err);
                s_work.gauge_valid = false;
                gstate = G_DETECT;
                t_detect = sbb_now_ms();
            }
        }

        if ((gstate == G_RUN) && cfg_retry_armed &&
            ((sbb_now_ms() - t_cfg_retry) >= SBB_GAUGE_CFG_RETRY_MS)) {
            gstate = G_DETECT;          /* re-run identification + config */
            first_boot = true;          /* immediate */
            cfg_retry_armed = false;
        }

        sbb_sleep_service(SBB_TICK_MS);

#if CONFIG_SBB_STACK_DEBUG
        if ((sbb_now_ms() - s_t_stack) >= SBB_STACK_LOG_MS) {
            s_t_stack = sbb_now_ms();
            ESP_LOGI(TAG, "sbb_task stack high-water mark: %u bytes free",
                     (unsigned)uxTaskGetStackHighWaterMark(NULL));
        }
#endif
    }
}

/* ---------------- ISR ---------------- */
static void IRAM_ATTR sbb_pb_isr(void *arg)
{
    BaseType_t hpw = pdFALSE;
    (void)arg;
    if (s_task != NULL) {
        vTaskNotifyGiveFromISR(s_task, &hpw);
    }
    if (hpw == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

/* ---------------- public API ---------------- */
esp_err_t sbb_init(void)
{
    esp_err_t first_err = ESP_OK;
    esp_err_t err;

    if (s_inited) {
        return ESP_OK;
    }
    s_inited = true;

    memset(&s_work, 0, sizeof(s_work));
    s_work.mode = SBB_MODE_RUN;
    s_work.gauge_cfg = SBB_GAUGE_CFG_PENDING;

    /* 1. Safe states. KILL must stay high (100k pull-up) or the LTC2954 cuts power once
     *    its 512 ms blanking ends; PROG must never be driven. */
    const gpio_config_t safe_in = {
        .pin_bit_mask = (1ULL << SBB_PIN_PWR_KILL) | (1ULL << SBB_PIN_GAUGE_PROG),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&safe_in);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "safe GPIO config failed: %s", esp_err_to_name(err));
        first_err = err;
    }

    /* 2. I2C + expander as early as possible (TCA9534 pins float until configured). */
    err = sbb_i2c_init();
    if (err == ESP_OK) {
        err = sbb_exp_init();
        if (err == ESP_OK) {
            s_work.exp_valid = true;
            err = sbb_exp_set_leds(true, false);   /* LED_G = running */
        }
        if (err != ESP_OK) {
            sbb_report_i2c_err(SBB_DEV_EXP, err);
        }
    } else {
        sbb_report_i2c_err(SBB_DEV_EXP, err);
        sbb_report_i2c_err(SBB_DEV_GAUGE, err);
    }
    if ((first_err == ESP_OK) && (err != ESP_OK)) {
        first_err = err;
    }

    /* 3. PB_INT: open-drain active-low with external 10k pull-up -> falling edge. */
    const gpio_config_t pb = {
        .pin_bit_mask = (1ULL << SBB_PIN_PB_INT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    err = gpio_config(&pb);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PB_INT config failed: %s", esp_err_to_name(err));
        if (first_err == ESP_OK) {
            first_err = err;
        }
    }

    publish();

    s_task = xTaskCreateStatic(sbb_task, "sbb_task",
                               (uint32_t)(sizeof(s_task_stack) / sizeof(s_task_stack[0])),
                               NULL, SBB_TASK_PRIO, s_task_stack, &s_task_tcb);
    if (s_task == NULL) {
        ESP_LOGE(TAG, "sbb_task creation failed");
        return (first_err == ESP_OK) ? ESP_FAIL : first_err;
    }

    err = gpio_install_isr_service(0);
    if (err == ESP_ERR_INVALID_STATE) {
        err = ESP_OK; /* already installed by someone else */
    }
    if (err == ESP_OK) {
        err = gpio_isr_handler_add((gpio_num_t)SBB_PIN_PB_INT, sbb_pb_isr, NULL);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PB_INT ISR setup failed: %s (power button inactive)", esp_err_to_name(err));
        if (first_err == ESP_OK) {
            first_err = err;
        }
    }
    ESP_LOGI(TAG, "board support started (first_err=%s)", esp_err_to_name(first_err));
    return first_err;
}

esp_err_t sbb_get_snapshot(sbb_snapshot_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    taskENTER_CRITICAL(&s_snap_mux);
    *out = s_snap;
    taskEXIT_CRITICAL(&s_snap_mux);
    return ESP_OK;
}
