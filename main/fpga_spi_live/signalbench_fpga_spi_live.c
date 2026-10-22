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
#include "signalbench_fpga_spi_frame.h"
#include "signalbench_fpga_spi_control.h"
#include "signalbench_fpga_link.h"
#include "signalbench_link_records.h"
#include "signalbench_wire_format.h"

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ
#define CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ 2000000
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS
#define CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS 10
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES
#define CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES 2048
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CHECK_COUNTER
#define CONFIG_SIGNALBENCH_FPGA_SPI_CHECK_COUNTER 0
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

#ifndef CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
#define CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_CORE_CLOCK_HZ
#define CONFIG_SIGNALBENCH_FPGA_CORE_CLOCK_HZ 24000000
#endif

// The FPGA logic slave samples SCK/CS/MOSI through 2-flop synchronizers at its
// core clock, so MISO changes up to ~3 core cycles after the SCK falling edge
// (spi_frame_stream/README.md: 24 MHz core -> 3 MHz SCK ceiling). Keep the
// same ratio for any core clock: SCK <= core / 8. With a 12 MHz core (board
// oscillator, no PLL) that is 1.5 MHz.
_Static_assert((uint64_t)CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ * 8u <= (uint64_t)CONFIG_SIGNALBENCH_FPGA_CORE_CLOCK_HZ,
               "FPGA SPI SCK exceeds core clock / 8 (CONFIG_SIGNALBENCH_FPGA_CORE_CLOCK_HZ)");

#define TAG "SB_FPGA_SPI"

#define SB_FPGA_SPI_HOST SPI2_HOST
#define SB_FPGA_SPI_TASK_STACK 4096
#define SB_FPGA_SPI_TASK_PRIO 5
#define SB_FPGA_SPI_STATS_LOG_MS 5000

#define SB_FPGA_SPI_READ_LEN ((size_t)CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES)

// DMA reads: the ESP32-H2 GDMA moves whole 32-bit words, and the buffers come
// from spi_bus_dma_memory_alloc(). Every read is one framed transfer, so it
// must also hold at least an empty frame and no more than the FPGA's largest.
_Static_assert(CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES % 4 == 0,
               "FPGA SPI read length must be a multiple of 4 bytes for DMA");
_Static_assert(CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES >= 32 &&
               CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES <= SB_FPGA_LINK_MAX_READ,
               "FPGA SPI read length must be 32..4096 bytes");

#define SB_FPGA_SPI_MODE0 0u

#define SB_ESP32H2_USB_D_MINUS_GPIO GPIO_NUM_26
#define SB_ESP32H2_USB_D_PLUS_GPIO GPIO_NUM_27

#define SB_MS_TO_TICKS_CEIL(ms) ((TickType_t)(((ms) + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS))

typedef struct {
    uint32_t transactions;
    uint32_t bytes_clocked;
    uint32_t frames_sent;
    uint32_t spi_errors;
    uint32_t tx_failures;
    uint32_t skipped_reads;
} sb_fpga_spi_stats_t;

// Payload received from the FPGA but not yet handed to the output. It points
// into s_rx_buf, so no new SPI read may start while it is pending — which is
// also what keeps the CPU from touching a buffer the DMA is writing.
typedef struct {
    const uint8_t *data;
    size_t len;
    size_t sent;
    bool output_was_ready;
} sb_fpga_spi_pending_t;

static bool s_enable = true;
static bool s_task_live;
static atomic_bool s_spi_ready;
static spi_device_handle_t s_fpga_dev;
static SemaphoreHandle_t s_spi_mutex;
static TaskHandle_t s_task_handle;
static sb_stream_output_t s_output;
static sb_fpga_spi_stats_t s_stats;
static uint16_t s_frame_sequence;
static bool s_usb_pad_reclaim_warning_logged;
static sb_fpga_link_t s_link;
static uint8_t *s_tx_buf;   // DMA-capable, SB_FPGA_SPI_READ_LEN bytes
static uint8_t *s_rx_buf;

// Error snapshot: the SPI task publishes both bytes under s_pub_lock; senders
// copy them under the same lock. Source counters remain owned by the SPI task.
static portMUX_TYPE s_pub_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_pub_valid;
static uint8_t s_pub_fpga_errors;
static uint8_t s_pub_mcu_errors;
// MCU bit 04 baseline (SPI task only): discards counted before the stream last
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
    if (!is_fpga_spi_pin(SB_PIN_UNUSED_GPIO22)) {
        gpio_config_t floating_unused = {
            .pin_bit_mask = (1ULL << SB_PIN_UNUSED_GPIO22),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };

        ESP_RETURN_ON_ERROR(gpio_config(&floating_unused), TAG, "failed to configure GPIO22 pulldown");
    }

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

esp_err_t sb_fpga_spi_live_send_mode(sb_bus_type_t type)
{
    if (!sb_bus_type_is_valid(type)) {
        return ESP_ERR_INVALID_ARG;
    }
    // Initialization belongs to the capture task. Do not race its bus/DMA
    // setup or reclaim USB pads from a second task if initialization failed.
    if (!s_spi_ready || s_spi_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    // A separate CS-low, 8-clock transaction carries the same raw enum byte
    // as data header byte 3. Never splice it into the 0x5C read/ACK block:
    // that block has its own CRC and is consumed by the framed reader.
    // No partial MISO frame is parsed or acknowledged.
    return sb_fpga_spi_send_mode(s_fpga_dev, s_spi_mutex, type);
}

#if !CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
static void log_rx_status_if_due(TickType_t now, TickType_t *last_stats_log)
{
    static uint32_t last_samples;
    const TickType_t elapsed = now - *last_stats_log;
    const sb_fpga_link_stats_t *ls = &s_link.stats;

    if (elapsed < SB_MS_TO_TICKS_CEIL(SB_FPGA_SPI_STATS_LOG_MS)) {
        return;
    }

    // Payload rate over the interval: 16 bits per new sample.
    const uint32_t ms = (uint32_t)(elapsed * portTICK_PERIOD_MS);
    const uint32_t kbps = ms ? (uint32_t)(((uint64_t)(ls->samples_new - last_samples) * 16u) / ms) : 0u;
    last_samples = ls->samples_new;

    ESP_LOGI(TAG,
             "FPGA link: %u kbps, samples=%u dup=%u | frames ok=%u bad sync/len/crc=%u/%u/%u | "
             "fpga_dropped=%u missing=%u unexplained=%u | ctrl_bad=%u ack_rej=%u resync=%u | "
             "reads=%u spi_err=%u | BLE frames=%u ready=%u tx_fail=%u skipped=%u",
             (unsigned)kbps, (unsigned)ls->samples_new, (unsigned)ls->samples_dup,
             (unsigned)ls->frames_ok, (unsigned)ls->bad_sync, (unsigned)ls->bad_len, (unsigned)ls->bad_crc,
             (unsigned)ls->fpga_dropped, (unsigned)ls->counter_missing, (unsigned)ls->unexplained,
             (unsigned)ls->ctrl_bad, (unsigned)ls->ack_rejected, (unsigned)ls->resyncs,
             (unsigned)s_stats.transactions, (unsigned)s_stats.spi_errors,
             (unsigned)s_stats.frames_sent, sb_frame_output_ready(&s_output) ? 1u : 0u,
             (unsigned)s_stats.tx_failures, (unsigned)s_stats.skipped_reads);
    *last_stats_log = now;
}

// Hand pending payload to the output in even-length chunks. Returns false if
// the output rejected a chunk; the rest stays pending and is retried with the
// same sequence number, exactly as the raw reader did.
static bool send_pending(sb_fpga_spi_pending_t *pending)
{
    while (pending->sent < pending->len) {
        const size_t left = pending->len - pending->sent;
        const size_t chunk = left > SB_FPGA_SPI_CHUNK_LEN ? SB_FPGA_SPI_CHUNK_LEN : left;

        if (!sb_fpga_spi_send_frame(&pending->data[pending->sent], chunk, &s_frame_sequence,
                                    &s_output, &s_stats.frames_sent)) {
            return false;
        }
        pending->sent += chunk;
    }
    return true;
}

#endif // !CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS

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

// ESP-side record losses (records decoded but never offered to BLE); 0 in raw mode.
static uint32_t esp_side_record_drops(void);
// Link errors not covered by sb_fpga_link_stats_t (record parser); 0 in raw mode.
static uint32_t record_layer_errors(void);
static void publish_error_indicators(void)
{
    const sb_fpga_link_stats_t *ls = &s_link.stats;

    uint8_t fpga_errors = 0u;
    uint8_t mcu_errors = 0u;
    if (ls->bad_sync != 0u) fpga_errors |= SB_FPGA_ERROR_SYNC;
    if (ls->bad_len != 0u) fpga_errors |= SB_FPGA_ERROR_LENGTH;
    if (ls->bad_crc != 0u) fpga_errors |= SB_FPGA_ERROR_CRC;
    if (ls->ctrl_bad != 0u || ls->ack_rejected != 0u) fpga_errors |= SB_FPGA_ERROR_CONTROL;
    if (ls->fpga_dropped != 0u) fpga_errors |= SB_FPGA_ERROR_DROPPED;
    if (ls->resyncs != 0u || ls->unexplained != 0u) fpga_errors |= SB_FPGA_ERROR_LINK_OTHER;
    if (s_stats.spi_errors != 0u) mcu_errors |= SB_MCU_ERROR_SPI;
    if (record_layer_errors() != 0u) mcu_errors |= SB_MCU_ERROR_RECORDS;
    // Records are only discarded while the output is not ready, so everything
    // discarded before a subscriber could receive data is excluded here. The
    // cumulative count stays in the console REC line.
    const bool output_ready = sb_frame_output_ready(&s_output);
    if (output_ready && !s_output_was_ready) {
        s_drop_base = esp_side_record_drops();
    }
    s_output_was_ready = output_ready;
    if (esp_side_record_drops() != s_drop_base) mcu_errors |= SB_MCU_ERROR_DROPPED;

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

// One framed read per iteration:
//   1. Build the control block, acknowledging everything received so far.
//   2. Clock SB_FPGA_SPI_READ_LEN bytes (DMA).
//   3. Check the frame; keep only samples not received before.
//   4. Hand them to the output; while it refuses, retry without reading, so
//      the FPGA keeps them (nothing is acked until the next read).
//   5. If the frame filled the read, the FPGA has more: read again at once.
//      Otherwise wait for the poll period.
#if !CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
static void fpga_spi_live_task(void *arg)
{
    sb_fpga_spi_pending_t pending = {0};
    bool read_again = false;
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_stats_log = last_wake;
    (void)arg;

    while (1) {
        // Every iteration, including the error / disabled paths below.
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
        if (pending.sent >= pending.len) {
            sb_fpga_link_frame_t frame;

            sb_fpga_link_build_ctrl(&s_link, s_tx_buf, SB_FPGA_SPI_READ_LEN);
            const esp_err_t err = fpga_spi_exchange(s_tx_buf, s_rx_buf, SB_FPGA_SPI_READ_LEN);
            if (err != ESP_OK) {
                s_stats.spi_errors++;
                ESP_LOGW(TAG, "SPI read failed: %s", esp_err_to_name(err));
                vTaskDelay(SB_MS_TO_TICKS_CEIL(100));
                last_wake = xTaskGetTickCount();
                continue;
            }
            s_stats.transactions++;
            s_stats.bytes_clocked += SB_FPGA_SPI_READ_LEN;

            if (raw_console_dump_enabled() || raw_console_mirror_enabled()) {
                dump_rx_raw_console(s_rx_buf, SB_FPGA_SPI_READ_LEN);
            }

            // Always parse, even in raw-dump mode: the next read's ack is
            // what lets the FPGA free this data.
            if (sb_fpga_link_process(&s_link, s_rx_buf, SB_FPGA_SPI_READ_LEN, &frame) == SB_FPGA_LINK_OK) {
                read_again = frame.full;
                if (frame.payload_len > 0 && !raw_console_dump_enabled()) {
                    pending.data = frame.payload;
                    pending.len = frame.payload_len;
                    pending.sent = 0;
                    pending.output_was_ready = sb_frame_output_ready(&s_output);
                }
            }
        }

        if (pending.sent < pending.len) {
            if (send_pending(&pending)) {
                if (!pending.output_was_ready) {
                    s_stats.skipped_reads++;
                }
            } else {
                s_stats.tx_failures++;
                read_again = false;
            }
        }

        log_rx_status_if_due(xTaskGetTickCount(), &last_stats_log);

        if (read_again && pending.sent >= pending.len) {
            // The FPGA buffer has more than one read's worth; drain it now.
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

static uint32_t esp_side_record_drops(void) { return 0u; }
static uint32_t record_layer_errors(void) { return 0u; }
#endif // !CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS

#if CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
// ---------------------------------------------------------------------------
// Sniffer-record payload (CONTRACT.md sections 1, 2, 4, 5, 7): the FPGA link
// payload is CAN (20 B), UART (8 B) and edge-counter (12 B) records
// interleaved. Each read's records are demultiplexed into three small queues
// and packed into CAN, UART and DIO SB frames (separate frames, as many groups
// per BLE packet as the MTU allows). Backpressure is unchanged from the raw path: the next SPI read -
// and with it the ack that lets the FPGA free these records - is only issued
// once BLE has accepted every queued record. A refused send is retried with
// the same sequence number on the next poll.
//
// Shared state: everything below is owned by fpga_spi_live_task (one task);
// live_start() initialises it before the task exists.
// ---------------------------------------------------------------------------

#ifndef CONFIG_SIGNALBENCH_FPGA_UART0_BAUD
#define CONFIG_SIGNALBENCH_FPGA_UART0_BAUD 9600
#endif
#ifndef CONFIG_SIGNALBENCH_FPGA_UART1_BAUD
#define CONFIG_SIGNALBENCH_FPGA_UART1_BAUD 9600
#endif
#ifndef CONFIG_SIGNALBENCH_FPGA_UART2_BAUD
#define CONFIG_SIGNALBENCH_FPGA_UART2_BAUD 9600
#endif
#ifndef CONFIG_SIGNALBENCH_FPGA_UART3_BAUD
#define CONFIG_SIGNALBENCH_FPGA_UART3_BAUD 115200
#endif

// Worst case per read: fresh payload (READ - 24 bytes) plus up to 19 bytes of
// a partial record carried over, plus the parser's feed headroom.
#define SB_CAN_QUEUE_CAP  (((size_t)CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES / SB_CAN_REC_LEN) + 2u)
#define SB_UART_QUEUE_CAP (((size_t)CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES / SB_UART_REC_LEN) + 6u)
#define SB_CTR_QUEUE_CAP  (((size_t)CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES / SB_CTR_REC_LEN) + 4u)
_Static_assert(SB_STREAM_MAX_PAYLOAD >= SB_CAN_FRAME_MIN_LEN, "SB frame too small for one CAN record");
_Static_assert(SB_STREAM_MAX_PAYLOAD >= SB_UART_FRAME_MIN_LEN, "SB frame too small for one UART run");
_Static_assert(SB_CAN_FRAME_MIN_LEN >= SB_CTR_FRAME_MIN_LEN, "BLE readiness (MTU >= CAN min) must cover a DIO frame");

typedef struct {
    sb_link_rec_parser_t parser;
    sb_can_record_t can_q[SB_CAN_QUEUE_CAP];
    sb_uart_record_t uart_q[SB_UART_QUEUE_CAP];
    sb_ctr_record_t ctr_q[SB_CTR_QUEUE_CAP];
    size_t can_head, can_count;
    size_t uart_head, uart_count;
    size_t ctr_head, ctr_count;
    uint32_t last_dropped;       // FPGA cumulative dropped samples at the last frame
    uint32_t drop_samples;       // FPGA drops not yet reported by a packet error flag
    uint32_t fpga_dropped_total; // FPGA record drops in this stream session (console diagnostics)
    bool link_dropped;           // drops since the previous CAN packet
    bool dio_link_dropped;       // drops since the previous DIO packet
    uint16_t uart_seq;           // Transport 0x04 sequence space (CAN uses s_frame_sequence)
    uint16_t dio_seq;            // Transport 0x02 sequence space
    uint32_t can_sent;
    uint32_t uart_sent;
    uint32_t ctr_sent;
    uint32_t no_client;          // records decoded while no BLE subscriber: discarded (as raw mode)
    uint32_t overrun;            // queue too small: must stay 0
    uint32_t mtu_too_small;      // a frame could not hold one record
    uint8_t tx[SB_STREAM_MAX_PAYLOAD];
} sb_rec_state_t;

static sb_rec_state_t s_rec;
static const uint32_t s_uart_baud[SB_UART_CHANNELS] = {
    CONFIG_SIGNALBENCH_FPGA_UART0_BAUD, CONFIG_SIGNALBENCH_FPGA_UART1_BAUD, CONFIG_SIGNALBENCH_FPGA_UART2_BAUD,
    CONFIG_SIGNALBENCH_FPGA_UART3_BAUD,
};

static uint32_t esp_side_record_drops(void) { return s_rec.no_client; }
static uint32_t record_layer_errors(void) { return s_rec.parser.stats.resyncs + s_rec.overrun; }

static size_t rec_queued(void)
{
    return s_rec.can_count + s_rec.uart_count + s_rec.ctr_count;
}

static void rec_discard_queued(void)
{
    s_rec.no_client += (uint32_t)rec_queued();
    s_rec.can_count = 0;
    s_rec.uart_count = 0;
    s_rec.ctr_count = 0;
}

static size_t rec_output_max_len(void)
{
    size_t max = SB_STREAM_MAX_PAYLOAD;

    if (s_output.max_len != NULL) {
        const size_t m = s_output.max_len();
        if (m < max) {
            max = m;
        }
    }
    return max;
}

// Pending loss count (reported as header error flags only). With the can_frame_link_board gateware the frame header's
// `dropped` counts whole RECORDS of any type (README "What the ESP must handle"),
// so drop_samples holds a record count despite its name and is kept internally; the wire carries only a loss flag.
static uint16_t rec_overflow_value(void)
{
    const uint32_t r = s_rec.drop_samples;
    return (r > 0xFFFFu) ? 0xFFFFu : (uint16_t)r;
}

static void rec_overflow_reported(uint16_t ovf)
{
    s_rec.drop_samples = ((uint32_t)ovf >= s_rec.drop_samples) ? 0u : (s_rec.drop_samples - ovf);
}

// resynced: the stream position jumped (first sync or FPGA restart / ACK_REJECTED).
// lost: it jumped while we were already synced, so records the FPGA never got an ack for
// are gone - flag it as a link drop (review F5).
static void rec_ingest(const sb_fpga_link_frame_t *frame, bool resynced, bool lost)
{
    sb_link_rec_out_t out = {
        .can = s_rec.can_q, .can_cap = SB_CAN_QUEUE_CAP,
        .uart = s_rec.uart_q, .uart_cap = SB_UART_QUEUE_CAP,
        .ctr = s_rec.ctr_q, .ctr_cap = SB_CTR_QUEUE_CAP,
    };

    if (resynced) {
        // Stream position jumped (first sync, or the FPGA restarted): a held
        // partial record no longer continues, and the drop counter restarts.
        sb_link_rec_parser_reset(&s_rec.parser);
        s_rec.last_dropped = frame->dropped;
        if (lost) {
            s_rec.link_dropped = true;
            s_rec.dio_link_dropped = true;
        }
    } else {
        const uint32_t delta = frame->dropped - s_rec.last_dropped;   // mod 2^32
        s_rec.last_dropped = frame->dropped;
        if (delta != 0u) {
            s_rec.drop_samples += delta;
            s_rec.fpga_dropped_total += delta;
            s_rec.link_dropped = true;
            s_rec.dio_link_dropped = true;
        }
    }
    if ((frame->status & SB_FPGA_LINK_ST_DROPPED) != 0u) {
        s_rec.link_dropped = true;
        s_rec.dio_link_dropped = true;
    }

    const size_t used = sb_link_rec_feed(&s_rec.parser, frame->payload, frame->payload_len, &out);
    s_rec.can_head = 0;
    s_rec.can_count = out.can_n;
    s_rec.uart_head = 0;
    s_rec.uart_count = out.uart_n;
    s_rec.ctr_head = 0;
    s_rec.ctr_count = out.ctr_n;
    if (used < frame->payload_len) {
        // Cannot happen with the queue capacities above; count it if it does.
        s_rec.overrun++;
        sb_link_rec_parser_reset(&s_rec.parser);
    }
    if (rec_queued() > 0 && !sb_frame_output_ready(&s_output)) {
        rec_discard_queued();
        s_stats.skipped_reads++;
    }
}

typedef enum { REC_KIND_CAN, REC_KIND_UART, REC_KIND_CTR } rec_kind_t;

// Returns false if the output refused a frame (records stay queued).
// Order: CAN, then UART, then counter (DIO); retain CAN/UART record metadata.
// Each encoder reports packet loss using the error bytes in the header.
static bool rec_send_queued(void)
{
    // Refresh the snapshot so the first packet after a new subscription does not
    // carry error bits from before it (publish also runs at the top of each loop).
    publish_error_indicators();
    while (rec_queued() > 0) {
        size_t packed = 0;
        size_t len;
        const uint16_t ovf = rec_overflow_value();
        const rec_kind_t kind = (s_rec.can_count > 0) ? REC_KIND_CAN :
                                ((s_rec.uart_count > 0) ? REC_KIND_UART : REC_KIND_CTR);

        const uint8_t protocol = kind == REC_KIND_CAN ? SB_CAN_TRANSPORT :
                                 kind == REC_KIND_UART ? SB_UART_TRANSPORT : SB_DIO_TRANSPORT;
        if (!sb_ble_control_transport_forwarded(protocol)) {
            // Intentional filtering consumes the queue without marking capture loss.
            if (kind == REC_KIND_CAN) s_rec.can_count = 0;
            else if (kind == REC_KIND_UART) s_rec.uart_count = 0;
            else s_rec.ctr_count = 0;
            continue;
        }
        if (!sb_frame_output_ready(&s_output)) {
            // Subscriber went away: discard, exactly like the raw path.
            rec_discard_queued();
            return true;
        }
        switch (kind) {
        case REC_KIND_CAN:
            len = sb_can_encode_frame(s_rec.tx, rec_output_max_len(), s_frame_sequence,
                                      &s_rec.can_q[s_rec.can_head], s_rec.can_count,
                                      ovf, s_rec.link_dropped, &packed);
            break;
        case REC_KIND_UART:
            len = sb_uart_encode_frame(s_rec.tx, rec_output_max_len(), s_rec.uart_seq, s_uart_baud,
                                       &s_rec.uart_q[s_rec.uart_head], s_rec.uart_count, ovf, &packed);
            break;
        case REC_KIND_CTR:
        default:
            len = sb_ctr_encode_frame(s_rec.tx, rec_output_max_len(), s_rec.dio_seq,
                                      &s_rec.ctr_q[s_rec.ctr_head], s_rec.ctr_count,
                                      s_rec.dio_link_dropped, &packed);
            break;
        }
        if (len == 0 || packed == 0) {
            s_rec.mtu_too_small++;
            return false;
        }
        if (!s_output.tx(s_rec.tx, len)) {
            return false;
        }
        s_stats.frames_sent++;
        switch (kind) {
        case REC_KIND_CAN:
            rec_overflow_reported(ovf);
            s_frame_sequence++;
            s_rec.can_head += packed;
            s_rec.can_count -= packed;
            s_rec.can_sent += (uint32_t)packed;
            s_rec.link_dropped = false;
            break;
        case REC_KIND_UART:
            rec_overflow_reported(ovf);
            s_rec.uart_seq++;
            s_rec.uart_head += packed;
            s_rec.uart_count -= packed;
            s_rec.uart_sent += (uint32_t)packed;
            break;
        case REC_KIND_CTR:
        default:
            s_rec.dio_seq++;
            s_rec.ctr_head += packed;
            s_rec.ctr_count -= packed;
            s_rec.ctr_sent += (uint32_t)packed;
            s_rec.dio_link_dropped = false;
            break;
        }
    }
    return true;
}

static void rec_log_status_if_due(TickType_t now, TickType_t *last_stats_log)
{
    static uint32_t last_can, last_uart;
    const TickType_t elapsed = now - *last_stats_log;
    const sb_fpga_link_stats_t *ls = &s_link.stats;
    const sb_link_rec_stats_t *ps = &s_rec.parser.stats;

    if (elapsed < SB_MS_TO_TICKS_CEIL(SB_FPGA_SPI_STATS_LOG_MS)) {
        return;
    }
    const uint32_t ms = (uint32_t)(elapsed * portTICK_PERIOD_MS);
    const uint32_t can_rps = ms ? (uint32_t)(((uint64_t)(s_rec.can_sent - last_can) * 1000u) / ms) : 0u;
    const uint32_t uart_rps = ms ? (uint32_t)(((uint64_t)(s_rec.uart_sent - last_uart) * 1000u) / ms) : 0u;
    last_can = s_rec.can_sent;
    last_uart = s_rec.uart_sent;

    ESP_LOGI(TAG,
             "REC: CAN %u/s UART %u/s to BLE | can=%u/%u uart=%u/%u ctr=%u/%u (decoded/sent) no_client=%u overrun=%u | "
             "resync=%u skipped=%u | fpga_dropped=%u records (total %u) | frames ok=%u bad sync/len/crc=%u/%u/%u "
             "ctrl_bad=%u ack_rej=%u | reads=%u spi_err=%u | BLE frames=%u tx_fail=%u mtu_small=%u",
             (unsigned)can_rps, (unsigned)uart_rps,
             (unsigned)ps->can_records, (unsigned)s_rec.can_sent,
             (unsigned)ps->uart_records, (unsigned)s_rec.uart_sent,
             (unsigned)ps->ctr_records, (unsigned)s_rec.ctr_sent,
             (unsigned)s_rec.no_client, (unsigned)s_rec.overrun,
             (unsigned)ps->resyncs, (unsigned)ps->skipped_bytes,
             (unsigned)ls->fpga_dropped, (unsigned)s_rec.fpga_dropped_total, (unsigned)ls->frames_ok, (unsigned)ls->bad_sync,
             (unsigned)ls->bad_len, (unsigned)ls->bad_crc, (unsigned)ls->ctrl_bad, (unsigned)ls->ack_rejected,
             (unsigned)s_stats.transactions, (unsigned)s_stats.spi_errors,
             (unsigned)s_stats.frames_sent, (unsigned)s_stats.tx_failures, (unsigned)s_rec.mtu_too_small);
    *last_stats_log = now;
}

// Same read/ack/poll structure as fpga_spi_live_task, with sniffer records
// instead of raw SPI chunks.
static void fpga_spi_rec_task(void *arg)
{
    bool read_again = false;
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_stats_log = last_wake;
    (void)arg;

    while (1) {
        // Every iteration, including the error / disabled paths below.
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
        if (rec_queued() == 0) {
            sb_fpga_link_frame_t frame;

            sb_fpga_link_build_ctrl(&s_link, s_tx_buf, SB_FPGA_SPI_READ_LEN);
            const esp_err_t err = fpga_spi_exchange(s_tx_buf, s_rx_buf, SB_FPGA_SPI_READ_LEN);
            if (err != ESP_OK) {
                s_stats.spi_errors++;
                ESP_LOGW(TAG, "SPI read failed: %s", esp_err_to_name(err));
                vTaskDelay(SB_MS_TO_TICKS_CEIL(100));
                last_wake = xTaskGetTickCount();
                continue;
            }
            s_stats.transactions++;
            s_stats.bytes_clocked += SB_FPGA_SPI_READ_LEN;

            if (raw_console_dump_enabled() || raw_console_mirror_enabled()) {
                dump_rx_raw_console(s_rx_buf, SB_FPGA_SPI_READ_LEN);
            }

            const bool was_synced = s_link.synced;
            const uint32_t resyncs_before = s_link.stats.resyncs;
            if (sb_fpga_link_process(&s_link, s_rx_buf, SB_FPGA_SPI_READ_LEN, &frame) == SB_FPGA_LINK_OK) {
                read_again = frame.full;
                if (!raw_console_dump_enabled()) {
                    const bool jumped = s_link.stats.resyncs != resyncs_before;
                    rec_ingest(&frame, !was_synced || jumped, was_synced && jumped);
                }
            }
        }

        if (rec_queued() > 0 && !rec_send_queued()) {
            s_stats.tx_failures++;
            read_again = false;
        }

        rec_log_status_if_due(xTaskGetTickCount(), &last_stats_log);

        if (read_again && rec_queued() == 0) {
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
#endif // CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS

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

    memset(&s_stats, 0, sizeof(s_stats));
#if CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
    // Real sniffer records, not the fake sensor's counter: never counter-check.
    sb_fpga_link_init(&s_link, false);
    memset(&s_rec, 0, sizeof(s_rec));
    sb_link_rec_parser_init(&s_rec.parser);
    TaskFunction_t task_fn = fpga_spi_rec_task;
#else
    sb_fpga_link_init(&s_link, CONFIG_SIGNALBENCH_FPGA_SPI_CHECK_COUNTER);
    TaskFunction_t task_fn = fpga_spi_live_task;
#endif
    s_frame_sequence = 0;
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

    if (xTaskCreate(task_fn, "fpga_spi_live_task", SB_FPGA_SPI_TASK_STACK, NULL,
                    SB_FPGA_SPI_TASK_PRIO, &s_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create fpga_spi_live_task");
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }

    if (!raw_console_dump_enabled()) {
        ESP_LOGI(TAG, "FPGA framed SPI stream started: %u-byte DMA reads at %u Hz, every %u ms or back to back when full%s",
                 (unsigned)CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES,
                 (unsigned)CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ,
                 (unsigned)CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS,
                 CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS ? ", payload = CAN/UART/counter records -> CAN/UART/DIO values" :
                 (CONFIG_SIGNALBENCH_FPGA_SPI_CHECK_COUNTER ? ", checking the FPGA test counter" : ""));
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
