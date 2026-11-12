#include "signalbench_fpga_spi_live.h"
#include "signalbench_ble_control.h"

#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#if CONFIG_IDF_TARGET_ESP32H2
#include "hal/usb_serial_jtag_ll.h"
#endif

#include "signalbench_board_pins.h"
#include "signalbench_stream_frame.h"
#include "signalbench_v5_engine.h"
#include "signalbench_wire_format.h"

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ
#define CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ 3000000
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS
#define CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS 10
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES
#define CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES 2048
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_ALLOW_USB_PAD_RECLAIM
#define CONFIG_SIGNALBENCH_FPGA_SPI_ALLOW_USB_PAD_RECLAIM 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX
#define CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX 0
#endif

#ifndef CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_CORE_CLOCK_HZ
#define CONFIG_SIGNALBENCH_FPGA_CORE_CLOCK_HZ 24000000
#endif

// The FPGA logic slave samples SCK/CS/MOSI through 2-flop synchronizers at its
// core clock, so MISO changes up to ~3 core cycles after the SCK falling edge
// (V5_FPGA_SPEC section 2: 24 MHz core from the PLL -> 3 MHz SCK ceiling). Keep the
// same ratio for any core clock: SCK <= core / 8. With a 12 MHz core (board
// oscillator, no PLL) that is 1.5 MHz.
_Static_assert((uint64_t)CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ * 8u <= (uint64_t)CONFIG_SIGNALBENCH_FPGA_CORE_CLOCK_HZ,
               "FPGA SPI SCK exceeds core clock / 8 (CONFIG_SIGNALBENCH_FPGA_CORE_CLOCK_HZ)");

#define TAG "SB_FPGA_SPI"

#define SB_FPGA_SPI_TASK_STACK 4096
#define SB_FPGA_SPI_TASK_PRIO 5
#define SB_FPGA_SPI_STATS_LOG_MS 5000

#define SB_FPGA_SPI_READ_LEN ((size_t)CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES)

// DMA reads: the ESP32-H2 GDMA moves whole 32-bit words, and the buffers come
// from spi_bus_dma_memory_alloc(). Every read is one link v2 transfer: it must
// hold the 15-byte control block and an empty frame (35 bytes), and no more
// than the engine's record queue is sized for.
_Static_assert(CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES % 4 == 0,
               "FPGA SPI read length must be a multiple of 4 bytes for DMA");
_Static_assert(CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES >= 64 &&
               CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES <= SB_V5_MAX_READ,
               "FPGA SPI read length must be 64..SB_V5_MAX_READ bytes");

#define SB_FPGA_SPI_MODE0 0u

#define SB_ESP32H2_USB_D_MINUS_GPIO GPIO_NUM_26
#define SB_ESP32H2_USB_D_PLUS_GPIO GPIO_NUM_27

#define SB_MS_TO_TICKS_CEIL(ms) ((TickType_t)(((ms) + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS))

typedef struct {
    uint32_t transactions;
    uint32_t bytes_clocked;
    uint32_t spi_errors;
    uint32_t tx_refused;      // the BLE output refused a packet (kept, retried)
} sb_fpga_spi_stats_t;

// Command wait (control task): poll period and timeout for sb_fpga_spi_live_command().
#define SB_FPGA_CMD_POLL_MS    5u
#define SB_FPGA_CMD_TIMEOUT_MS 1000u

static bool s_enable = true;
static bool s_task_live;
static atomic_bool s_spi_ready;
static spi_device_handle_t s_fpga_dev;
static SemaphoreHandle_t s_spi_mutex;
static TaskHandle_t s_task_handle;
static sb_stream_output_t s_output;
static sb_fpga_spi_stats_t s_stats;
static bool s_usb_pad_reclaim_warning_logged;
// The link engine (link v2 state, register controller, record parser and
// queue). Shared between the SPI task (build_tx / on_rx / packets) and the
// control task (commands, queries): every access holds s_engine_lock.
static sb_v5_engine_t s_engine;
static SemaphoreHandle_t s_engine_lock;
static bool s_engine_ready;
static uint8_t *s_tx_buf;   // DMA-capable, SB_FPGA_SPI_READ_LEN bytes
static uint8_t *s_rx_buf;

// Error snapshot: the SPI task publishes both bytes under s_pub_lock; senders
// copy them under the same lock. Source counters remain owned by the SPI task.
static portMUX_TYPE s_pub_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_pub_valid;
static uint8_t s_pub_fpga_errors;
static uint8_t s_pub_mcu_errors;
// MCU bit 04 baseline (SPI task only): records discarded before the stream last
// became deliverable (connected, subscribed, usable MTU) are not reported.
static uint32_t s_drop_base;
static bool s_output_was_ready;

static bool raw_console_dump_enabled(void)
{
    return CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX ||
           CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY;
}

static bool raw_console_mirror_enabled(void)
{
    return CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX;
}

static bool is_esp32h2_usb_serial_jtag_pad(gpio_num_t pin)
{
#if CONFIG_IDF_TARGET_ESP32H2
    return pin == SB_ESP32H2_USB_D_MINUS_GPIO || pin == SB_ESP32H2_USB_D_PLUS_GPIO;
#else
    (void)pin;
    return false;
#endif
}

static bool is_fpga_spi_pin(gpio_num_t pin)
{
    return pin == SB_PIN_FPGA_SPI_SCK ||
           pin == SB_PIN_FPGA_SPI_MOSI ||
           pin == SB_PIN_FPGA_SPI_MISO ||
           pin == SB_PIN_FPGA_SPI_CSN;
}

static bool fpga_spi_uses_esp32h2_usb_pads(void)
{
#if CONFIG_IDF_TARGET_ESP32H2
    return is_esp32h2_usb_serial_jtag_pad(SB_PIN_FPGA_SPI_SCK) ||
           is_esp32h2_usb_serial_jtag_pad(SB_PIN_FPGA_SPI_MOSI) ||
           is_esp32h2_usb_serial_jtag_pad(SB_PIN_FPGA_SPI_MISO) ||
           is_esp32h2_usb_serial_jtag_pad(SB_PIN_FPGA_SPI_CSN);
#else
    return false;
#endif
}

static bool fpga_spi_usb_pad_reclaim_blocked(void)
{
#if CONFIG_IDF_TARGET_ESP32H2
    return !CONFIG_SIGNALBENCH_FPGA_SPI_ALLOW_USB_PAD_RECLAIM && fpga_spi_uses_esp32h2_usb_pads();
#else
    return false;
#endif
}

static esp_err_t check_usb_pad_reclaim_policy(void)
{
    if (!fpga_spi_usb_pad_reclaim_blocked()) {
        return ESP_OK;
    }

    if (!s_usb_pad_reclaim_warning_logged) {
        ESP_LOGW(TAG,
                 "FPGA SPI uses ESP32-H2 USB Serial/JTAG pads GPIO26/GPIO27; "
                 "keeping USB COM port alive. Enable CONFIG_SIGNALBENCH_FPGA_SPI_ALLOW_USB_PAD_RECLAIM "
                 "or remap FPGA SPI pins to use live SPI.");
        s_usb_pad_reclaim_warning_logged = true;
    }

    return ESP_ERR_NOT_SUPPORTED;
}

static esp_err_t ensure_spi_mutex(void)
{
    if (s_spi_mutex != NULL) {
        return ESP_OK;
    }

    s_spi_mutex = xSemaphoreCreateMutex();
    if (s_spi_mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

static esp_err_t init_safe_board_gpio(void)
{
    gpio_config_t protected_inputs = {
        .pin_bit_mask = (1ULL << SB_PIN_BQ27411_PROG) | (1ULL << SB_PIN_PWR_KILL),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_RETURN_ON_ERROR(gpio_config(&protected_inputs), TAG, "failed to configure protected board inputs");

    // The LCD (J5) shares SCK with the FPGA link, and on the F1-workaround
    // gateware the FPGA copies MOSI onto RT_MOSI (J5.8). Hold LCD_CS (GPIO3,
    // R15 10k pull-up, active low) actively high so FPGA traffic is never
    // clocked into the LCD. Level first, then direction: no low glitch.
    if (!is_fpga_spi_pin(SB_PIN_LCD_CS)) {
        const gpio_config_t lcd_cs_idle = {
            .pin_bit_mask = (1ULL << SB_PIN_LCD_CS),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_set_level(SB_PIN_LCD_CS, 1), TAG, "failed to preset LCD CS high");
        ESP_RETURN_ON_ERROR(gpio_config(&lcd_cs_idle), TAG, "failed to deselect LCD CS");
    }
    return ESP_OK;
}

// The board's unrouted MCU link pin (GPIO26, USB D-, the old MOSI net) gets a
// pull-down so it never floats. Called after the USB pads were reclaimed.
static esp_err_t park_unused_link_pin(void)
{
#ifdef SB_PIN_UNUSED_LINK
    if (!is_fpga_spi_pin(SB_PIN_UNUSED_LINK)) {
        const gpio_config_t floating_unused = {
            .pin_bit_mask = (1ULL << SB_PIN_UNUSED_LINK),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&floating_unused), TAG, "failed to configure unused link pin pulldown");
    }
#endif
    return ESP_OK;
}

static void release_esp32h2_usb_pads_for_spi(void)
{
#if CONFIG_IDF_TARGET_ESP32H2
    usb_serial_jtag_pull_override_vals_t pulls = {0};

    if (!CONFIG_SIGNALBENCH_FPGA_SPI_ALLOW_USB_PAD_RECLAIM || !fpga_spi_uses_esp32h2_usb_pads()) {
        return;
    }

    usb_serial_jtag_ll_phy_enable_pull_override(&pulls);
    usb_serial_jtag_ll_phy_enable_pad(false);
#endif
}

static esp_err_t prime_spi_idle_levels(void)
{
    gpio_config_t cs_idle = {
        .pin_bit_mask = (1ULL << SB_PIN_FPGA_SPI_CSN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_RETURN_ON_ERROR(gpio_config(&cs_idle), TAG, "failed to configure FPGA CS idle level");
    ESP_RETURN_ON_ERROR(gpio_set_level(SB_PIN_FPGA_SPI_CSN, 1), TAG, "failed to idle FPGA CS high");
    return ESP_OK;
}

esp_err_t sb_fpga_spi_live_init_bus(void)
{
    esp_err_t err;

    if (s_spi_ready) {
        return ESP_OK;
    }

    err = check_usb_pad_reclaim_policy();
    if (err != ESP_OK) {
        return err;
    }

    ESP_RETURN_ON_ERROR(ensure_spi_mutex(), TAG, "failed to create SPI mutex");
    ESP_RETURN_ON_ERROR(init_safe_board_gpio(), TAG, "failed to initialize safe board GPIO states");
    release_esp32h2_usb_pads_for_spi();
    ESP_RETURN_ON_ERROR(park_unused_link_pin(), TAG, "failed to park the unused link pin");
    ESP_RETURN_ON_ERROR(prime_spi_idle_levels(), TAG, "failed to prime SPI idle levels");

    const spi_bus_config_t bus_cfg = {
        .mosi_io_num = SB_PIN_FPGA_SPI_MOSI,
        .miso_io_num = SB_PIN_FPGA_SPI_MISO,
        .sclk_io_num = SB_PIN_FPGA_SPI_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .max_transfer_sz = CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES,
        .flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_SCLK | SPICOMMON_BUSFLAG_MOSI | SPICOMMON_BUSFLAG_MISO,
    };
    // DMA lifts the 64-byte CPU-buffer limit; one framed read can be up to 4 KB.
    err = spi_bus_initialize(SB_FPGA_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "SPI2 bus already initialized, adding FPGA device to existing bus; "
                      "%u-byte reads need it initialized with DMA and max_transfer_sz >= %u",
                 (unsigned)SB_FPGA_SPI_READ_LEN, (unsigned)SB_FPGA_SPI_READ_LEN);
    } else {
        ESP_RETURN_ON_ERROR(err, TAG, "failed to initialize SPI2 bus");
    }

    const spi_device_interface_config_t dev_cfg = {
        .mode = SB_FPGA_SPI_MODE0,
        .clock_speed_hz = CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ,
        .spics_io_num = SB_PIN_FPGA_SPI_CSN,
        .queue_size = 1,
        .cs_ena_pretrans = 2,
        .cs_ena_posttrans = 2,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(SB_FPGA_SPI_HOST, &dev_cfg, &s_fpga_dev),
                        TAG, "failed to add FPGA SPI device");

    s_spi_ready = true;

    int actual_khz = 0;
    if (spi_device_get_actual_freq(s_fpga_dev, &actual_khz) == ESP_OK) {
        ESP_LOGI(TAG, "FPGA SPI live bus ready: SCK=%d MOSI=%d MISO=%d CS=%d mode=0 actual=%d kHz",
                 (int)SB_PIN_FPGA_SPI_SCK,
                 (int)SB_PIN_FPGA_SPI_MOSI,
                 (int)SB_PIN_FPGA_SPI_MISO,
                 (int)SB_PIN_FPGA_SPI_CSN,
                 actual_khz);
    }

    return ESP_OK;
}

// One framed read. CS stays low for the whole transfer.
//
// DMA safety:
//   * Both buffers come from spi_bus_dma_memory_alloc(), which handles the
//     chip's alignment and cache rules. ESP32-H2 has no cache in front of
//     internal SRAM (no SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE), so there is no
//     coherency step to miss — and on chips that have one, that allocator plus
//     the driver's own sync covers it.
//   * SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL makes the driver reject a buffer that
//     breaks those rules (ESP_ERR_INVALID_ARG) instead of silently copying
//     through a bounce buffer, so a mistake is loud.
//   * spi_device_transmit() blocks until the DMA has finished; the CPU only
//     reads rx_buf after it returns, and the task never starts a read while
//     received payload is still pending.
//   * Interrupt-driven, unlike polling_transmit, so a 2 KB read (~8 ms at
//     2 MHz) sleeps the task instead of spinning the CPU.
static esp_err_t fpga_spi_transmit(const uint8_t *tx_buf, uint8_t *rx_buf, size_t len)
{
    spi_transaction_t transaction = {
        .flags = SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL,
        .length = len * 8u,
        .rxlength = 0,   // same as length: full duplex
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };

    return spi_device_transmit(s_fpga_dev, &transaction);
}

static esp_err_t fpga_spi_exchange(const uint8_t *tx_buf, uint8_t *rx_buf, size_t len)
{
    esp_err_t err = sb_fpga_spi_live_init_bus();
    if (err != ESP_OK) {
        return err;
    }
    if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    // No CPU write to rx_buf before the transfer: the DMA owns it until
    // fpga_spi_transmit() returns, and a failed read is never parsed.
    err = fpga_spi_transmit(tx_buf, rx_buf, len);
    xSemaphoreGive(s_spi_mutex);
    return err;
}


static void dump_rx_raw_console(const uint8_t *rx_buf, size_t len)
{
#if CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY
    if (len > 0) {
        (void)fwrite(rx_buf, 1, len, stdout);
        fflush(stdout);
    }
#elif CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX || CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX
    for (size_t i = 0; i < len; i++) {
        printf("%02X%c", rx_buf[i], (i + 1u == len) ? '\n' : ' ');
    }
    fflush(stdout);
#else
    (void)rx_buf;
    (void)len;
#endif
}

static bool alloc_dma_buffers(void)
{
    if (s_tx_buf == NULL) {
        s_tx_buf = spi_bus_dma_memory_alloc(SB_FPGA_SPI_HOST, SB_FPGA_SPI_READ_LEN, 0);
    }
    if (s_rx_buf == NULL) {
        s_rx_buf = spi_bus_dma_memory_alloc(SB_FPGA_SPI_HOST, SB_FPGA_SPI_READ_LEN, 0);
    }
    return s_tx_buf != NULL && s_rx_buf != NULL;
}

static void engine_lock(void)
{
    (void)xSemaphoreTake(s_engine_lock, portMAX_DELAY);
}

static void engine_unlock(void)
{
    (void)xSemaphoreGive(s_engine_lock);
}

// Error snapshot for the BLE header (MCU/app spec M9). FPGA byte: merged bits
// from the engine (link frames, control, drops, resyncs, capture status). MCU
// byte: 01 SPI driver errors, 02 record parser lost alignment, 04 records
// discarded since the stream last became deliverable.
static void publish_error_indicators(void)
{
    uint8_t fpga_errors = SB_FPGA_ERROR_UNKNOWN;
    uint8_t mcu_errors = 0u;
    uint32_t discarded = 0u;

    if (s_engine_ready) {
        engine_lock();
        sb_v5_engine_status(&s_engine, &fpga_errors, &mcu_errors);
        discarded = s_engine.stats.discarded;
        engine_unlock();
    }
    if (s_stats.spi_errors != 0u) mcu_errors |= SB_MCU_ERROR_SPI;
    // Records are only discarded while the output is not ready, so everything
    // discarded before a subscriber could receive data is excluded here.
    const bool output_ready = sb_frame_output_ready(&s_output);
    if (output_ready && !s_output_was_ready) {
        s_drop_base = discarded;
    }
    s_output_was_ready = output_ready;
    if (discarded != s_drop_base) mcu_errors |= SB_MCU_ERROR_DROPPED;

    taskENTER_CRITICAL(&s_pub_lock);
    s_pub_fpga_errors = fpga_errors;
    s_pub_mcu_errors = mcu_errors;
    s_pub_valid = true;
    taskEXIT_CRITICAL(&s_pub_lock);
}

bool sb_fpga_spi_live_get_error_indicators(uint8_t *fpga_errors, uint8_t *mcu_errors)
{
    if (fpga_errors == NULL || mcu_errors == NULL) {
        return false;
    }
    taskENTER_CRITICAL(&s_pub_lock);
    *fpga_errors = s_pub_fpga_errors;
    *mcu_errors = s_pub_mcu_errors;
    const bool valid = s_pub_valid;
    taskEXIT_CRITICAL(&s_pub_lock);
    return valid;
}

static size_t output_max_len(void)
{
    size_t max = SB_WIRE_MAX_FRAME_LEN;
    if (s_output.max_len != NULL) {
        const size_t m = s_output.max_len();
        if (m < max) {
            max = m;
        }
    }
    return max;
}

static size_t engine_queued(void)
{
    engine_lock();
    const size_t n = sb_v5_engine_queued(&s_engine);
    engine_unlock();
    return n;
}

// Hand queued records to BLE. Returns false if the output refused a packet
// (the records stay queued and the next SPI read waits, so the FPGA keeps the
// unacknowledged data). Without a subscriber the queue is discarded.
static bool send_queued(void)
{
    uint8_t pkt[SB_WIRE_MAX_FRAME_LEN];

    // Refresh the snapshot so the first packet after a new subscription does not
    // carry error bits from before it.
    publish_error_indicators();
    for (;;) {
        size_t n = 0;
        engine_lock();
        if (sb_v5_engine_queued(&s_engine) == 0u) {
            engine_unlock();
            return true;
        }
        if (!sb_frame_output_ready(&s_output)) {
            sb_v5_engine_discard(&s_engine);
            engine_unlock();
            return true;
        }
        const size_t len = sb_v5_engine_next_packet(&s_engine, pkt, output_max_len(), &n);
        engine_unlock();
        if (len == 0u) {
            return false;   // MTU too small for one record (counted by the engine)
        }
        if (!s_output.tx(pkt, len)) {
            s_stats.tx_refused++;
            return false;
        }
        engine_lock();
        sb_v5_engine_packet_sent(&s_engine, n);
        engine_unlock();
    }
}

static void log_status_if_due(TickType_t now, TickType_t *last_log)
{
    static uint32_t last_sent;
    const TickType_t elapsed = now - *last_log;

    if (elapsed < SB_MS_TO_TICKS_CEIL(SB_FPGA_SPI_STATS_LOG_MS) || raw_console_dump_enabled()) {
        return;
    }
    engine_lock();
    const sb_v5_engine_stats_t es = s_engine.stats;
    const sb_fpga_link_stats_t ls = s_engine.link.stats;
    const sb_fctl_stats_t cs = s_engine.ctl.stats;
    const uint32_t parser_resyncs = s_engine.parser.stats.resyncs;
    const uint8_t state = s_engine.ctl.state;
    const uint8_t proto = sb_fctl_proto(&s_engine.ctl);
    const uint8_t mode = sb_fctl_mode(&s_engine.ctl);
    engine_unlock();

    const uint32_t ms = (uint32_t)(elapsed * portTICK_PERIOD_MS);
    const uint32_t rps = ms ? (uint32_t)(((uint64_t)(es.records_sent - last_sent) * 1000u) / ms) : 0u;
    last_sent = es.records_sent;
    ESP_LOGI(TAG,
             "V5: proto=%02X mode=%u fpga_state=%u | %u rec/s to BLE, in=%u sent=%u discarded=%u fpga_dropped=%u | "
             "frames ok=%u bad sync/len/crc=%u/%u/%u ctrl_bad=%u ack_rej=%u resync=%u unsync=%u rec_resync=%u | "
             "regs wr=%u ok=%u mism=%u bad_addr=%u rewrites=%u restarts=%u downloads=%u | "
             "reads=%u spi_err=%u ble_refused=%u mtu_small=%u",
             (unsigned)proto, (unsigned)mode, (unsigned)state, (unsigned)rps, (unsigned)es.records_in,
             (unsigned)es.records_sent, (unsigned)es.discarded, (unsigned)es.fpga_dropped_total,
             (unsigned)ls.frames_ok, (unsigned)ls.bad_sync, (unsigned)ls.bad_len, (unsigned)ls.bad_crc,
             (unsigned)ls.ctrl_bad, (unsigned)ls.ack_rejected, (unsigned)ls.resyncs, (unsigned)es.unsyncs,
             (unsigned)parser_resyncs, (unsigned)cs.writes, (unsigned)cs.confirmed, (unsigned)cs.mismatches,
             (unsigned)cs.bad_addr, (unsigned)cs.rewrites, (unsigned)cs.restarts, (unsigned)cs.downloads_done,
             (unsigned)s_stats.transactions, (unsigned)s_stats.spi_errors, (unsigned)s_stats.tx_refused,
             (unsigned)es.mtu_too_small);
    *last_log = now;
}

// One link v2 transfer per iteration:
//   1. Build the control block: ack of everything received so far plus the
//      controller's register operation (setting write, CTRL, or a read).
//   2. Clock SB_FPGA_SPI_READ_LEN bytes (DMA).
//   3. The engine checks the frame, updates the controller (capture state,
//      register reply, restarts) and parses the new records.
//   4. Hand the records to BLE; while it refuses, retry without reading, so
//      the FPGA keeps them (nothing is acked until the next read).
//   5. Read again at once if the frame was full, a resync is pending or the
//      controller still has register work; else wait for the poll period.
static void fpga_v5_task(void *arg)
{
    bool read_again = false;
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_log = last_wake;
    (void)arg;

    while (1) {
        publish_error_indicators();
        if (!s_task_live) {
            s_task_handle = NULL;
            vTaskDelete(NULL);
            return;
        }
        if (!s_enable) {
            vTaskDelay(SB_MS_TO_TICKS_CEIL(20));
            last_wake = xTaskGetTickCount();
            continue;
        }
        if (s_rx_buf == NULL && (sb_fpga_spi_live_init_bus() != ESP_OK || !alloc_dma_buffers())) {
            ESP_LOGW(TAG, "FPGA SPI bus or DMA buffers unavailable, retrying");
            vTaskDelay(SB_MS_TO_TICKS_CEIL(1000));
            last_wake = xTaskGetTickCount();
            continue;
        }

        read_again = false;
        if (engine_queued() == 0u) {
            bool more = false;

            engine_lock();
            sb_v5_engine_build_tx(&s_engine, s_tx_buf);
            engine_unlock();
            const esp_err_t err = fpga_spi_exchange(s_tx_buf, s_rx_buf, SB_FPGA_SPI_READ_LEN);
            if (err != ESP_OK) {
                // The FPGA may or may not have seen the control block: treat
                // it as a failed frame (the controller resends, unknown CTRL
                // outcomes are verified from the next frame).
                s_stats.spi_errors++;
                ESP_LOGW(TAG, "SPI read failed: %s", esp_err_to_name(err));
                memset(s_rx_buf, 0xFF, SB_FPGA_SPI_READ_LEN);
            } else {
                s_stats.transactions++;
                s_stats.bytes_clocked += SB_FPGA_SPI_READ_LEN;
                if (raw_console_dump_enabled() || raw_console_mirror_enabled()) {
                    dump_rx_raw_console(s_rx_buf, SB_FPGA_SPI_READ_LEN);
                }
            }
            engine_lock();
            (void)sb_v5_engine_on_rx(&s_engine, s_rx_buf, &more);
            const bool ctl_work = sb_fctl_busy(&s_engine.ctl) || s_engine.ctl.cmd.kind != SB_FCMD_NONE;
            engine_unlock();
            read_again = (more || ctl_work) && err == ESP_OK;
            if (err != ESP_OK) {
                vTaskDelay(SB_MS_TO_TICKS_CEIL(100));
                last_wake = xTaskGetTickCount();
                continue;
            }
        }

        if (!send_queued()) {
            read_again = false;
        }
        log_status_if_due(xTaskGetTickCount(), &last_log);

        if (read_again && engine_queued() == 0u) {
            taskYIELD();
            last_wake = xTaskGetTickCount();
            continue;
        }
        const TickType_t period = SB_MS_TO_TICKS_CEIL(CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS);
        const TickType_t now = xTaskGetTickCount();
        if ((now - last_wake) >= period) {
            last_wake = now;
        }
        vTaskDelayUntil(&last_wake, period);
    }
}

// ---------------------------------------------------------------------------
// Control side (BLE control task)
// ---------------------------------------------------------------------------

sb_ctl_status_t sb_fpga_spi_live_command(const sb_ctl_cmd_t *cmd, uint8_t *data, size_t *data_len)
{
    if (data_len != NULL) {
        *data_len = 0u;
    }
    if (!s_engine_ready || cmd == NULL) {
        return SB_CTL_ST_FAILED;
    }
    engine_lock();
    const sb_ctl_status_t st = sb_fctl_cmd_begin(&s_engine.ctl, cmd);
    engine_unlock();
    if (st != SB_CTL_ST_OK) {
        return st;
    }
    const TickType_t started = xTaskGetTickCount();
    for (;;) {
        engine_lock();
        int r = sb_fctl_cmd_finish(&s_engine.ctl, data, data_len);
        if (r == SB_FCTL_PENDING &&
            (TickType_t)(xTaskGetTickCount() - started) >= SB_MS_TO_TICKS_CEIL(SB_FPGA_CMD_TIMEOUT_MS)) {
            // The wanted state stays and is still applied when the FPGA answers.
            sb_fctl_cmd_cancel(&s_engine.ctl);
            r = SB_CTL_ST_FAILED;
        }
        engine_unlock();
        if (r != SB_FCTL_PENDING) {
            return (sb_ctl_status_t)r;
        }
        vTaskDelay(SB_MS_TO_TICKS_CEIL(SB_FPGA_CMD_POLL_MS));
    }
}

uint8_t sb_fpga_spi_live_protocol(void)
{
    if (!s_engine_ready) {
        return SB_BUS_NONE;
    }
    engine_lock();
    const uint8_t p = sb_fctl_proto(&s_engine.ctl);
    engine_unlock();
    return p;
}

bool sb_fpga_spi_live_stream_enabled(void)
{
    if (!s_engine_ready) {
        return true;
    }
    engine_lock();
    const bool en = sb_fctl_stream_enabled(&s_engine.ctl);
    engine_unlock();
    return en;
}

uint32_t sb_fpga_spi_live_uart_baud(void)
{
    if (!s_engine_ready) {
        return SB_FDEF_UART_BAUD;
    }
    engine_lock();
    const uint32_t b = sb_v5_engine_uart_baud(&s_engine);
    engine_unlock();
    return b;
}

uint8_t sb_fpga_spi_live_uart_src(void)
{
    if (!s_engine_ready) {
        return SB_USRC_RS232;
    }
    engine_lock();
    const uint32_t v = sb_fctl_want(&s_engine.ctl, SB_FREG_UART_SRC);
    engine_unlock();
    return (uint8_t)v;
}

// ---------------------------------------------------------------------------
// Stream driver
// ---------------------------------------------------------------------------

static void live_start(const sb_stream_output_t *output)
{
    esp_err_t err;

    if (output != NULL) {
        s_output = *output;
    } else {
        s_output.tx = NULL;
        s_output.is_ready = NULL;
        s_output.max_len = NULL;
    }

    if (s_task_handle != NULL) {
        s_task_live = true;
        return;
    }

    if (s_engine_lock == NULL) {
        s_engine_lock = xSemaphoreCreateMutex();
        if (s_engine_lock == NULL) {
            ESP_LOGE(TAG, "failed to create the engine lock");
            return;
        }
    }
    if (!s_engine_ready) {
        // Once per boot: the wanted settings survive stream restarts and BLE reconnects.
        sb_v5_engine_init(&s_engine, SB_FPGA_SPI_READ_LEN);
        s_engine_ready = true;
    }
    memset(&s_stats, 0, sizeof(s_stats));
    s_task_live = true;

    err = sb_fpga_spi_live_init_bus();
    if (err == ESP_ERR_NOT_SUPPORTED) {
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "live SPI bus init will be retried by stream task: %s", esp_err_to_name(err));
    }

    if (xTaskCreate(fpga_v5_task, "fpga_spi_live_task", SB_FPGA_SPI_TASK_STACK, NULL,
                    SB_FPGA_SPI_TASK_PRIO, &s_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create fpga_spi_live_task");
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }

    if (!raw_console_dump_enabled()) {
        ESP_LOGI(TAG, "FPGA link v2 started: %u-byte DMA reads at %u Hz, every %u ms or back to back when full",
                 (unsigned)CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES,
                 (unsigned)CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ,
                 (unsigned)CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS);
    }
}

static void live_stop(void)
{
    s_task_live = false;
    if (!raw_console_dump_enabled()) {
        ESP_LOGI(TAG, "FPGA SPI live stream stop requested");
    }
}

static void live_set_enable(bool enable)
{
    s_enable = enable;
    if (!raw_console_dump_enabled()) {
        ESP_LOGI(TAG, "FPGA SPI live stream %s", enable ? "enabled" : "disabled");
    }
}

const sb_stream_driver_t *sb_fpga_spi_live_stream_driver(void)
{
    static const sb_stream_driver_t driver = {
        .start = live_start,
        .stop = live_stop,
        .set_enable = live_set_enable,
    };

    return &driver;
}
