/*
 * sbb_main.c - SignalBench board support: init, sbb_task, policies, console contract.
 *
 * Architecture
 *   sbb_init() (app_main context, fast, never aborts):
 *     1. GPIO14 (LTC2954 KILL) and GPIO2 (gauge PROG) -> input, no pulls (safe state).
 *     2. I2C0 bus, then TCA9534 init immediately (its port pins float until configured).
 *        USB present -> start in CHGDISP ("looks off", ring dark), else RUN with LED_G on.
 *     3. GPIO13 (PB_INT) falling-edge input, sbb_task (static), GPIO ISR -> task notify.
 *   sbb_task (prio 2, static stack):
 *     - gauge state machine: detect/boot (config download) -> poll; re-detect every
 *       CONFIG_SBB_GAUGE_RETRY_MS while absent (gauge is powered from the cell).
 *     - sbb_sleep_service(): 50 ms ticks; expander poll at 10 Hz, register verify at 1 Hz,
 *       LED patterns, button policy (tap / 2 s hold, classified on release), status line. Runs during long gauge sequences too.
 *
 * Shared resources
 *   s_snap        : task writes, any task reads via sbb_get_snapshot(); s_snap_mux
 *                   critical section (copy of ~60 bytes).
 *   s_btn_pending : task-local; the ISR only does vTaskNotifyGiveFromISR().
 *   s_remote_off  : remote (BLE) power-off request state; any task sets PENDING via
 *                   sbb_request_power_off(), sbb_task runs it from its top-level loop only
 *                   (never nested inside a gauge sequence). s_snap_mux critical section.
 *   s_powering_off: sbb_task is inside a power-off path (tap, hold, SOCF, USB-out kill);
 *                   sbb_power_off_pending() reports it so BLE POWER_OFF answers BUSY.
 *                   s_snap_mux critical section.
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
#include "sbb_policy.h"

/* sbb_policy.c carries its own copy of these bits (it must build without ESP-IDF). */
_Static_assert(SBB_GAUGE_FLAG_SOCF == (1U << 1), "SOCF bit must match sbb_policy.c");
_Static_assert(SBB_GAUGE_FLAG_SOC1 == (1U << 2), "SOC1 bit must match sbb_policy.c");
_Static_assert(SBB_GAUGE_FLAG_BAT_DET == (1U << 3), "BAT_DET bit must match sbb_policy.c");
_Static_assert(SBB_GAUGE_FLAG_CFGUPMODE == (1U << 4), "CFGUPMODE bit must match sbb_policy.c");
_Static_assert(SBB_GAUGE_FLAG_ITPOR == (1U << 5), "ITPOR bit must match sbb_policy.c");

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
/* PB_INT tracks PB while the LTC2954 is ON and is released at the forced-off point,
 * t_PD,MIN + t_PDT = 64 ms + 3.01 s (C55 = 470 nF) [LTC2954 DS p.6 INT pin, p.9 C_PDT eqn].
 * A hold this long is the user's hard-off request; on USB it can only be honoured in
 * firmware because Q8 keeps the rail up while USB5V is present. */
#define SBB_PB_HOLD_OFF_MS       2000U
/* Charge-complete evidence from the gauge when no CHG_DONE edge was seen (boot with USB in).
 * BQ24232 VO(REG) 4.2 V, recharge at VRCH ~ VO(REG) - 100 mV, so a terminated cell rests
 * above ~4.1 V. Below the clear level the cell cannot be full. */
#define SBB_FULL_SET_MV          4050U
#define SBB_FULL_CLEAR_MV        3900U
#define SBB_FULL_EVIDENCE_MS     10000U  /* USB and /CHG-high stable this long */
/* A /CHG release is only a termination if the cell looks terminated: in CV near VO(REG) and
 * tapered (ITERM 19-28 mA, R7 = 3.65 kOhm). Pulling the cell mid-charge also releases /CHG
 * with USB still in - that must not read as full (bench 2026-10-10). */
#define SBB_FULL_EDGE_MIN_MV     4100U
#define SBB_FULL_EDGE_MAX_MA     100
#define SBB_KILL_CONFIRM_MS      1000U   /* USB absent this long before KILL */
#define SBB_GAUGE_CFG_RETRY_MS   60000U  /* retry a failed config of a present 0x0421 gauge */
/* CONTROL_STATUS learning bits [SLUUAS7B Table 4-3 p.19] */
#define SBB_CTRL_QMAX_UP         (1U << 9)
#define SBB_CTRL_RES_UP          (1U << 8)
#define SBB_CTRL_RUP_DIS         (1U << 2)
#define SBB_CTRL_VOK             (1U << 1)
#define SBB_STACK_LOG_MS         60000U
#define SBB_LINE_MAX             192U
/* SOCF shutdown (CONTRACT.md section 2): final frame + BLE flush must finish within 1 s. */
#define SBB_SOCF_FLUSH_BUDGET_MS 1000U
#define SBB_SOCF_FLUSH_POLL_MS   20U
/* After the transport reports its host queue empty, the last packets can still sit in the
 * BLE controller until the next connection event(s): connection interval <= 40 ms is
 * requested by main.c, so allow ~3 intervals. [HARDWARE-VERIFY] */
#define SBB_SOCF_CTRL_GRACE_MS   120U
/* A periodic report the transport refused is retried each 50 ms tick for at most this long,
 * then dropped (a report older than this is stale). */
#define SBB_BATT_RETRY_MS        1000U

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
static bool s_mode_decided;     /* boot mode (RUN vs CHGDISP) chosen from the first USB read */
static bool s_pb_active;        /* press in progress (PB_INT edge seen, not yet released) */
static uint32_t s_pb_start_ms;
static bool s_pb_hold_done;
static uint32_t s_usb_since;    /* when USB was last seen arriving */
static bool s_full_inhibit;     /* gauge not believed for charge-full until USB out */
static sbb_socf_state_t s_socf; /* SOCF decision state (sbb_policy.c) */
static uint32_t s_gauge_boot_ms;  /* when sbb_gauge_boot() last returned (settle gate) */
static uint32_t s_t_batt;       /* last periodic battery report */
static bool s_batt_pending;     /* periodic report refused by the transport, retrying */
static uint32_t s_batt_pending_since;

/* Report sink: written by sbb_set_report_sink() (any task), read by sbb_task; copied under
 * s_snap_mux so the three pointers are always a consistent set. */
static sbb_report_sink_t s_sink;

/* Remote power-off (sbb_request_power_off). Guarded by s_snap_mux. No task notify is used to
 * wake sbb_task: its notification means "button edge", so the 50 ms service tick polls this. */
typedef enum {
    SBB_REMOTE_OFF_IDLE = 0,
    SBB_REMOTE_OFF_PENDING,
    SBB_REMOTE_OFF_RUNNING,
} sbb_remote_off_state_t;
static sbb_remote_off_state_t s_remote_off = SBB_REMOTE_OFF_IDLE;
static bool s_powering_off;

static void set_powering_off(bool on)
{
    taskENTER_CRITICAL(&s_snap_mux);
    s_powering_off = on;
    taskEXIT_CRITICAL(&s_snap_mux);
}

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

/* ---------------- LED patterns ---------------- */
static bool blink(uint32_t now, uint32_t half_period_ms)
{
    return ((now / half_period_ms) & 1U) == 0U;
}

/* LED_A: charger fault 4 Hz > [USB] charging 1 Hz > [USB] charge complete solid >
 *        [battery] low battery (SOC1) 2 Hz > off.
 * Low battery is deliberately faster than charging (1 Hz) and slower than a fault (4 Hz). */
static bool amber_on(uint32_t now)
{
    if (s_work.charger_fault) {
        return blink(now, 125U);
    }
    if (s_work.usb_present) {
        if (s_work.charging) {
            return blink(now, 500U);
        }
        return s_work.charge_full;
    }
    if (s_work.gauge_valid && ((s_work.flags & SBB_GAUGE_FLAG_SOC1) != 0U)) {
        return blink(now, 250U);
    }
    return false;
}

/* ---------------- power-off ---------------- */
/* CHGDISP = "looks off" while USB holds the rail up (Q8): ring off, amber shows charge state.
 * KILL is NOT asserted here, so the LTC2954 stays ON and the next press still reaches PB_INT. */
static void enter_chgdisp(void)
{
    s_work.mode = SBB_MODE_CHGDISP;
    sbb_evt("CHGDISP");
}

/* Presses that queued while the task was blocked (blink / kill wait) belong to that action:
 * drop them so an impatient second tap does not undo it. (review M5) */
static void drain_presses(void)
{
    (void)ulTaskNotifyTake(pdTRUE, 0);
    s_btn_pending = false;
    s_pb_active = false;
}

static void blink_ring3(void)
{
    for (uint32_t i = 0U; i < 3U; i++) {
        (void)sbb_exp_set_leds(true, amber_on(sbb_now_ms()));
        vTaskDelay(pdMS_TO_TICKS(SBB_POWEROFF_BLINK_MS));
        (void)sbb_exp_set_leds(false, amber_on(sbb_now_ms()));
        vTaskDelay(pdMS_TO_TICKS(SBB_POWEROFF_BLINK_MS));
    }
}

static void note_usb_present(void)
{
    if (!s_work.usb_present) {
        s_work.usb_present = true;
        s_usb_since = sbb_now_ms();
        sbb_evt("USB_IN");
    }
}

/* /PGOOD also releases on input OVP or VIN < VBAT + VIN(DT) while USB5V may still hold Q8 on
 * [SLUS821J Table 3], so KILL needs USB absent for SBB_KILL_CONFIRM_MS, not one sample.
 * Read errors count as absent (expander dead: keep the old battery behaviour). (review M1) */
static bool usb_seen_during_confirm(void)
{
    sbb_exp_inputs_t in;

    for (uint32_t i = 0U; i < (SBB_KILL_CONFIRM_MS / SBB_EXP_POLL_MS); i++) {
        if ((sbb_exp_read_inputs(&in) == ESP_OK) && in.usb_present) {
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(SBB_EXP_POLL_MS));
    }
    return false;
}

static void kill_power(void)
{
    sbb_exp_inputs_t in;

    (void)sbb_exp_set_leds(false, false);

    /* USB present (or back) -> the rail stays up anyway: look off instead. */
    if (usb_seen_during_confirm()) {
        note_usb_present();
        enter_chgdisp();
        drain_presses();
        return;
    }
    console_flush();

    /* [SAFETY-CRITICAL] Latch level 0 BEFORE enabling the driver so the pin never
     * drives high. KILL low >= 30 us releases EN (LTC2954 t_KILL(PW), p.3). */
    (void)gpio_set_level((gpio_num_t)SBB_PIN_PWR_KILL, 0);
    (void)gpio_set_direction((gpio_num_t)SBB_PIN_PWR_KILL, GPIO_MODE_OUTPUT);
    vTaskDelay(pdMS_TO_TICKS(SBB_POWEROFF_GIVEUP_MS));

    /* Still alive: rail fed from elsewhere (USB via Q8, bench supply, debugger) or LTC2954
     * fault. Release KILL (100k pull-up). The LTC2954 is now off, so if USB is what kept us
     * alive, look off - same state as a USB cold start - rather than RUN with every press
     * invisible. (review M1) */
    (void)gpio_set_direction((gpio_num_t)SBB_PIN_PWR_KILL, GPIO_MODE_INPUT);
    ESP_LOGE(TAG, "power-off did not take effect within %u ms; KILL released",
             (unsigned)SBB_POWEROFF_GIVEUP_MS);
    if ((sbb_exp_read_inputs(&in) == ESP_OK) && in.usb_present) {
        note_usb_present();
        enter_chgdisp();
    } else {
        s_work.mode = SBB_MODE_RUN;
    }
    drain_presses();
}

/* Not guarded by CONFIG_SBB_POWEROFF_ON_SHORT_PRESS any more: the remote power-off
 * (sbb_request_power_off) uses it in every configuration. */
static void do_poweroff(void)
{
    sbb_evt("POWEROFF");
    console_flush();
    blink_ring3();
    kill_power();
}

/* The RUN-mode short-press power-off, shared by a button tap and the remote request so the
 * two can never drift apart. Runs on sbb_task only (blinks and kill_power() block it). */
static void short_press_poweroff(void)
{
    set_powering_off(true);
    if (usb_known_present()) {
        sbb_evt("POWEROFF");          /* same feedback as a real power-off ... */
        blink_ring3();
        enter_chgdisp();              /* ... but USB holds the rail up: look off instead */
        drain_presses();
    } else {
        do_poweroff();
    }
    set_powering_off(false);          /* reached on USB, or if KILL did not take effect */
}

/* ---------------- button: classified on release (review H1) ----------------
 * PB_INT falls 32 ms into every press and tracks PB until release or the LTC2954 forced-off
 * point (~3.1 s) [LTC2954 DS p.6 INT pin]. Acting on the edge would turn every hold into a
 * tap first, so the edge only starts a press; the level is polled every service tick.
 *   released before SBB_PB_HOLD_OFF_MS -> tap
 *   still low at SBB_PB_HOLD_OFF_MS     -> hold (hard off), ring never lit */
static void on_tap(void)
{
    if (s_work.mode == SBB_MODE_CHGDISP) {
        s_work.mode = SBB_MODE_RUN;   /* looks-off -> on: ring solid */
        sbb_evt("WAKE");
        return;
    }
#if CONFIG_SBB_POWEROFF_ON_SHORT_PRESS
    short_press_poweroff();
#else
    ESP_LOGI(TAG, "power-off on short press disabled (CONFIG_SBB_POWEROFF_ON_SHORT_PRESS)");
#endif
}

static void on_hold(void)
{
    if (s_work.mode == SBB_MODE_CHGDISP) {
        return;                       /* already looks off */
    }
    sbb_evt("HOLD_OFF");
    if (usb_known_present()) {
        enter_chgdisp();              /* Q8 keeps the rail up: look off, no blink */
        return;
    }
    set_powering_off(true);
    kill_power();                     /* battery: off now (the LTC2954 would at ~3.1 s) */
    set_powering_off(false);
}

/* Remote power-off request (BLE POWER_OFF): the tap path, picked up on the service tick. */
static void remote_off_service(void)
{
    bool run;

    taskENTER_CRITICAL(&s_snap_mux);
    run = (s_remote_off == SBB_REMOTE_OFF_PENDING);
    if (run) {
        s_remote_off = SBB_REMOTE_OFF_RUNNING;
    }
    taskEXIT_CRITICAL(&s_snap_mux);
    if (!run) {
        return;
    }
    sbb_evt("BTN REMOTE_OFF");
    if (s_work.mode != SBB_MODE_CHGDISP) {   /* CHGDISP: already looks off, no-op */
        short_press_poweroff();
    }
    /* Reached on USB (now CHGDISP), or on battery if KILL did not take effect. Publish the new
     * mode in the same critical section that clears the request, so a POWER_OFF arriving right
     * after sees CHGDISP ("already looks off") rather than a stale RUN. */
    taskENTER_CRITICAL(&s_snap_mux);
    s_snap.mode = s_work.mode;
    s_remote_off = SBB_REMOTE_OFF_IDLE;
    taskEXIT_CRITICAL(&s_snap_mux);
}

static void press_begin(uint32_t now)
{
    if ((now < SBB_PB_IGNORE_AFTER_BOOT_MS) || s_pb_active) {
        return;
    }
    if (s_press_seen && ((now - s_last_press_ms) < SBB_PB_LOCKOUT_MS)) {
        return;
    }
    s_press_seen = true;
    s_last_press_ms = now;
    s_pb_active = true;
    s_pb_start_ms = now;
    s_pb_hold_done = false;
    sbb_evt("BTN press");
}

static void press_track(uint32_t now)
{
    if (!s_pb_active) {
        return;
    }
    if (gpio_get_level((gpio_num_t)SBB_PIN_PB_INT) == 0) {
        if (!s_pb_hold_done && ((now - s_pb_start_ms) >= SBB_PB_HOLD_OFF_MS)) {
            s_pb_hold_done = true;
            on_hold();
        }
        return;
    }
    s_pb_active = false;              /* released */
    if (!s_pb_hold_done) {
        on_tap();
    }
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
        s_usb_since = sbb_now_ms();
        sbb_evt("USB_IN");
    } else {
        sbb_evt("USB_OUT");
        s_work.charge_full = false;
        s_full_inhibit = false;
        if (s_work.mode == SBB_MODE_CHGDISP) {
#if CONFIG_SBB_CHGDISP_POWEROFF_ON_USB_OUT
            /* Already looked off: finish quietly, no second blink. If the LTC2954 was never
             * turned on (USB-only cold start) the rail drops by itself and KILL is moot. */
            sbb_evt("POWEROFF");
            set_powering_off(true);
            kill_power();
            set_powering_off(false);
#else
            s_work.mode = SBB_MODE_RUN;
#endif
        }
    }
}

/* Charge-complete latch (amber solid). One setter, so CHG_DONE prints once per latch. */
static void set_charge_full(void)
{
    if (!s_work.charge_full && !s_full_inhibit) {
        s_work.charge_full = true;
        sbb_evt("CHG_DONE");
    }
}

/* Set by the /CHG release (termination), or by gauge evidence when there was no edge to see
 * (reset with USB long in). Every input connect starts a new charge cycle with /CHG low
 * [SLUS821J 8.4.1.6], so the gauge is only believed once USB and /CHG-high have both been
 * stable for SBB_FULL_EVIDENCE_MS (review M2). /CHG does not re-assert on a top-up recharge
 * [SLUS821J Table 4], so only a sag, a fault or USB out clears it. A "full" cell reading
 * below 3.9 V on USB is the no-cell phantom sawtooth: stop believing the gauge until USB out
 * (review M3). */
static void update_charge_full(uint32_t now)
{
    if (!s_work.usb_present || s_work.charging || s_work.charger_fault) {
        s_work.charge_full = false;
        return;
    }
    if (!s_work.gauge_valid) {
        /* The gauge runs from the cell, so it always answers with a cell fitted. Silent
         * gauge = no cell: never show full. */
        s_work.charge_full = false;
        return;
    }
    if (s_work.charge_full && (s_work.voltage_mv < SBB_FULL_CLEAR_MV)) {
        s_work.charge_full = false;
        s_full_inhibit = true;
        return;
    }
    if (!s_work.charge_full && (s_work.voltage_mv >= SBB_FULL_SET_MV) && !s_chg_raw &&
        ((now - s_chg_last_change_ms) >= SBB_FULL_EVIDENCE_MS) &&
        ((now - s_usb_since) >= SBB_FULL_EVIDENCE_MS)) {
        set_charge_full();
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
        if (!s_mode_decided) {
            /* USB in at boot = the rail came up from USB, not the button: look off. */
            s_mode_decided = true;
            if (in.usb_present) {
                s_work.mode = SBB_MODE_CHGDISP;
            }
        } else if ((s_work.mode == SBB_MODE_CHGDISP) && !in.usb_present) {
            /* sbb_init saw USB but it is gone now and we are still alive: the button turned
             * us on. Never sit looking off on battery. (review M4) */
            s_work.mode = SBB_MODE_RUN;
        }
        if (in.usb_present) {
            on_usb_change(true);
        }
        if (s_work.mode == SBB_MODE_CHGDISP) {
            sbb_evt("CHGDISP");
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
            /* /CHG released with input still valid: termination, or the cell was removed */
            if (s_work.gauge_valid && (s_work.voltage_mv >= SBB_FULL_EDGE_MIN_MV) &&
                (s_work.current_ma <= SBB_FULL_EDGE_MAX_MA)) {
                set_charge_full();
            }
        } else {
            /* input removed: reported as USB_OUT, not CHG_DONE */
        }
    }
    update_charge_full(now);
}

static void update_leds(uint32_t now)
{
    if (!s_work.exp_valid) {
        return;
    }
    /* LED_G (button ring): solid in RUN, off while looking off (CHGDISP) */
    const bool g = (s_work.mode == SBB_MODE_RUN);
    esp_err_t err = sbb_exp_set_leds(g, amber_on(now));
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

/* ---------------- battery report (BLE Battery SB frame) ---------------- */
static sbb_report_sink_t sink_get(void)
{
    sbb_report_sink_t sink;
    taskENTER_CRITICAL(&s_snap_mux);
    sink = s_sink;
    taskEXIT_CRITICAL(&s_snap_mux);
    return sink;
}

static void build_report(bool shutting_down, sbb_battery_report_t *r)
{
    const sbb_battery_inputs_t in = {
        .uptime_ms = sbb_now_ms(),
        .gauge_valid = s_work.gauge_valid,
        .voltage_mv = s_work.voltage_mv,
        .current_ma = s_work.current_ma,
        .soc_pct = s_work.soc_pct,
        .remaining_mah = s_work.remaining_mah,
        .full_charge_mah = s_work.full_charge_mah,
        .flags = s_work.flags,
        .usb_present = usb_known_present(),
        .shutting_down = shutting_down,
    };
    sbb_battery_report_build(&in, r);
}

/* Periodic report. Non-blocking: one send attempt per service tick. */
static void battery_report_service(uint32_t now)
{
    const sbb_report_sink_t sink = sink_get();
    sbb_battery_report_t r;

    if ((now - s_t_batt) >= (uint32_t)CONFIG_SBB_BATT_REPORT_PERIOD_MS) {
        s_t_batt = now;
        s_batt_pending = true;
        s_batt_pending_since = now;
    }
    if (!s_batt_pending) {
        return;
    }
    if ((sink.send == NULL) || ((now - s_batt_pending_since) >= SBB_BATT_RETRY_MS)) {
        s_batt_pending = false;   /* no transport / stale: wait for the next period */
        return;
    }
    build_report(false, &r);
    if (sink.send(&r)) {
        s_batt_pending = false;
    }
}

/* [SAFETY-CRITICAL] SOCF on battery: CONTRACT.md section 2. Console EVT, final Battery
 * frame (state 2), wait <= 1 s for the transport to flush, then kill_power(). kill_power()
 * re-checks USB for 1 s and looks-off instead of killing if USB appears. */
static void socf_shutdown(void)
{
    const sbb_report_sink_t sink = sink_get();
    const uint32_t t0 = sbb_now_ms();
    sbb_battery_report_t r;
    bool sent = false;
    bool flushed = false;

    sbb_evt("SOCF_SHUTDOWN vbat=%u soc=%u", (unsigned)s_work.voltage_mv, (unsigned)s_work.soc_pct);
    console_flush();
    set_powering_off(true);

    if (sink.prepare_shutdown != NULL) {
        sink.prepare_shutdown();
    }
    build_report(true, &r);
    while ((sink.send != NULL) && ((sbb_now_ms() - t0) < SBB_SOCF_FLUSH_BUDGET_MS)) {
        if (sink.send(&r)) {
            sent = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(SBB_SOCF_FLUSH_POLL_MS));
    }
    if (sent) {
        while ((sbb_now_ms() - t0) < SBB_SOCF_FLUSH_BUDGET_MS) {
            if ((sink.flushed == NULL) || sink.flushed()) {
                flushed = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(SBB_SOCF_FLUSH_POLL_MS));
        }
        if (flushed) {
            const uint32_t el = sbb_now_ms() - t0;
            const uint32_t left = (el < SBB_SOCF_FLUSH_BUDGET_MS) ? (SBB_SOCF_FLUSH_BUDGET_MS - el) : 0U;
            const uint32_t grace = (left < SBB_SOCF_CTRL_GRACE_MS) ? left : SBB_SOCF_CTRL_GRACE_MS;
            if (grace > 0U) {
                vTaskDelay(pdMS_TO_TICKS(grace));
            }
        }
    }
    ESP_LOGI(TAG, "SOCF final frame sent=%d flushed=%d after %u ms", sent ? 1 : 0, flushed ? 1 : 0,
             (unsigned)(sbb_now_ms() - t0));
    kill_power();
    set_powering_off(false);

    /* Still running: USB appeared during kill_power()'s confirm window (CHGDISP), or the
     * rail is held from elsewhere. Undo prepare_shutdown() and report the true state so the
     * visualizer does not keep state 2 as the last word (review F1). */
    sbb_evt("SOCF_SHUTDOWN_ABORTED usb=%d", usb_known_present() ? 1 : 0);
    if (sink.resume != NULL) {
        sink.resume();
    }
    build_report(false, &r);
    if ((sink.send == NULL) || !sink.send(&r)) {
        s_batt_pending = true;            /* retried by battery_report_service() */
        s_batt_pending_since = sbb_now_ms();
    }
}

static void socf_step(bool io_ok)
{
    const sbb_gauge_sample_t sample = {
        .io_ok = io_ok,
        .flags = s_work.flags,
        .voltage_mv = s_work.voltage_mv,
        .soc_pct = s_work.soc_pct,
        .ms_since_gauge_boot = sbb_now_ms() - s_gauge_boot_ms,
    };
    const bool read_valid = sbb_gauge_read_plausible(&sample);

    switch (sbb_socf_update(&s_socf, read_valid, s_work.flags, usb_known_present())) {
    case SBB_SOCF_SHUTDOWN:
        socf_shutdown();
        break;
    case SBB_SOCF_LOG_USB:
        sbb_evt("SOCF_USB vbat=%u soc=%u - USB present, not powering off",
                (unsigned)s_work.voltage_mv, (unsigned)s_work.soc_pct);
        break;
    case SBB_SOCF_NONE:  /* fall through */
    default:
        break;
    }
}

/* ---------------- service loop ---------------- */
static void service(void)
{
    const uint32_t now = sbb_now_ms();

    if (s_btn_pending) {
        s_btn_pending = false;
        press_begin(now);
    }
    press_track(now);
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
    battery_report_service(now);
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

/* Two console events: LEARN (Qmax + status bits) and LEARN_RA (the 15-point R_a RAM table),
 * split to stay inside SBB_LINE_MAX. Raw units: qmax 16384 = 100 % of Design Capacity,
 * ra 2^-10 ohm. */
static void gauge_learn_dump(void)
{
    sbb_gauge_learn_t l;
    const esp_err_t err = sbb_gauge_learn_read(&l);

    if (err != ESP_OK) {
        sbb_evt("LEARN read_failed err=%s", esp_err_to_name(err));
        return;
    }
    const uint32_t dcap = (uint32_t)CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH;
    const int32_t qmax_mah = (l.qmax_raw >= 0) ? (int32_t)((((uint32_t)l.qmax_raw * dcap) + 8192U) / 16384U) : -1;
    sbb_evt("LEARN upd=0x%02X qmax=%d qmax_mah=%ld ctrl=0x%04X qmax_up=%u res_up=%u vok=%u rup_dis=%u",
            (unsigned)l.update_status, (int)l.qmax_raw, (long)qmax_mah, (unsigned)l.ctrl_status,
            (unsigned)((l.ctrl_status & SBB_CTRL_QMAX_UP) != 0U), (unsigned)((l.ctrl_status & SBB_CTRL_RES_UP) != 0U),
            (unsigned)((l.ctrl_status & SBB_CTRL_VOK) != 0U), (unsigned)((l.ctrl_status & SBB_CTRL_RUP_DIS) != 0U));
    sbb_evt("LEARN_RA %d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d",
            l.ra[0], l.ra[1], l.ra[2], l.ra[3], l.ra[4], l.ra[5], l.ra[6], l.ra[7],
            l.ra[8], l.ra[9], l.ra[10], l.ra[11], l.ra[12], l.ra[13], l.ra[14]);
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
    uint32_t t_learn = 0U;
    bool cfg_retry_armed = false;
    (void)arg;

    s_t_exp_poll = s_t_exp_verify = s_t_status = s_t_stack = s_t_batt = sbb_now_ms();
    sbb_socf_init(&s_socf);

    for (;;) {
        const uint32_t now = sbb_now_ms();

        if ((gstate == G_DETECT) && (first_boot || ((now - t_detect) >= (uint32_t)CONFIG_SBB_GAUGE_RETRY_MS))) {
            sbb_gauge_boot_t b;
            sbb_gauge_boot(&b);       /* seconds; services LEDs/button meanwhile */
            t_detect = sbb_now_ms();
            s_gauge_boot_ms = t_detect;   /* SOCF settle gate restarts (SOFT_RESET/INITCOMP) */
            if (sbb_gauge_present()) {
                report_i2c_ok(SBB_DEV_GAUGE);
                s_work.gauge_cfg = b.cfg;
                s_work.device_type = b.device_type;
                s_work.chem_id = b.chem_id;
                s_work.dm_code = b.dm_code;
                s_work.design_capacity_mah = b.design_capacity_mah;
                sbb_evt("BOOT gauge_cfg=%s devtype=0x%04X chem=0x%04X dm=0x%02X dcap=%u why=%s",
                        cfg_name(b.cfg), (unsigned)b.device_type, (unsigned)b.chem_id,
                        (unsigned)b.dm_code, (unsigned)b.design_capacity_mah, b.why);
                if ((CONFIG_SBB_GAUGE_LEARN_DUMP_S > 0) && (b.device_type == 0x0421U)) {
                    gauge_learn_dump();
                }
                t_learn = sbb_now_ms();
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
                socf_step(false);
            } else if (err == ESP_OK) {
                report_i2c_ok(SBB_DEV_GAUGE);
                gauge_store(&d);
                socf_step(true);
            } else {
                /* Cell removed / gauge brown-out: NA on the console, re-detect later
                 * (a re-powered gauge reports ITPOR=1 and gets reconfigured). */
                sbb_report_i2c_err(SBB_DEV_GAUGE, err);
                s_work.gauge_valid = false;
                gstate = G_DETECT;
                t_detect = sbb_now_ms();
                socf_step(false);
            }
        }

        if ((CONFIG_SBB_GAUGE_LEARN_DUMP_S > 0) && (gstate == G_RUN) &&
            ((sbb_now_ms() - t_learn) >= ((uint32_t)CONFIG_SBB_GAUGE_LEARN_DUMP_S * 1000U))) {
            t_learn = sbb_now_ms();
            gauge_learn_dump();
        }

        if ((gstate == G_RUN) && cfg_retry_armed &&
            ((sbb_now_ms() - t_cfg_retry) >= SBB_GAUGE_CFG_RETRY_MS)) {
            gstate = G_DETECT;          /* re-run identification + config */
            first_boot = true;          /* immediate */
            cfg_retry_armed = false;
        }

        /* Remote power-off only here, at the top level: service() is also re-entered through
         * sbb_sleep_service() inside gauge sequences (CONFIG UPDATE, DM block writes), and a
         * KILL in the middle of one would leave the gauge in CFGUPDATE. A request made during
         * a gauge sequence waits for it to finish. */
        remote_off_service();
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
            sbb_exp_inputs_t in;
            s_work.exp_valid = true;
            /* USB in at boot = rail up from USB, not the button: start looking off, so the
             * ring never flashes on a USB plug-in. Undecided reads defer to the first poll. */
            if (sbb_exp_read_inputs(&in) == ESP_OK) {
                s_mode_decided = true;
                if (in.usb_present) {
                    s_work.mode = SBB_MODE_CHGDISP;
                }
            }
            err = sbb_exp_set_leds(s_work.mode == SBB_MODE_RUN, false);   /* ring on only in RUN */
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

void sbb_set_report_sink(const sbb_report_sink_t *sink)
{
    sbb_report_sink_t copy = {0};
    if (sink != NULL) {
        copy = *sink;
    }
    taskENTER_CRITICAL(&s_snap_mux);
    s_sink = copy;
    taskEXIT_CRITICAL(&s_snap_mux);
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

esp_err_t sbb_request_power_off(sbb_poweroff_outcome_t *outcome)
{
    esp_err_t err = ESP_OK;
    sbb_poweroff_outcome_t o;

    if (!s_inited || (s_task == NULL)) {
        return ESP_ERR_INVALID_STATE;
    }
    taskENTER_CRITICAL(&s_snap_mux);
    if ((s_remote_off != SBB_REMOTE_OFF_IDLE) || s_powering_off) {
        o = SBB_POWEROFF_OUTCOME_OFF_NOW;
        err = ESP_ERR_NOT_FINISHED;               /* busy: a power-off is pending or running */
    } else if (s_snap.mode == SBB_MODE_CHGDISP) {
        o = SBB_POWEROFF_OUTCOME_ALREADY_OFF;     /* no-op, nothing queued */
    } else {
        o = (s_snap.exp_valid && s_snap.usb_present) ? SBB_POWEROFF_OUTCOME_LOOKS_OFF
                                                     : SBB_POWEROFF_OUTCOME_OFF_NOW;
        s_remote_off = SBB_REMOTE_OFF_PENDING;
    }
    taskEXIT_CRITICAL(&s_snap_mux);
    if (outcome != NULL) {
        *outcome = o;
    }
    return err;
}

bool sbb_power_off_pending(void)
{
    bool pending;

    taskENTER_CRITICAL(&s_snap_mux);
    pending = (s_remote_off != SBB_REMOTE_OFF_IDLE) || s_powering_off;
    taskEXIT_CRITICAL(&s_snap_mux);
    return pending;
}
