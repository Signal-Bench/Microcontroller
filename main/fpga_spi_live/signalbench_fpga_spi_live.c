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
#include "signalbench_fpga_cfg.h"
#include "signalbench_fpga_spi_control.h"
#include "signalbench_fpga_link.h"
#include "signalbench_rec_pipeline.h"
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

#if !CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS
#error "Protocol v3 firmware supports only the sniffer-record payload (CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS)"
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
    uint32_t cfg_sent;
    uint32_t cfg_errors;
} sb_fpga_spi_stats_t;

static bool s_enable = true;
static bool s_task_live;
static atomic_bool s_spi_ready;
static spi_device_handle_t s_fpga_dev;
static SemaphoreHandle_t s_spi_mutex;
static TaskHandle_t s_task_handle;
static sb_stream_output_t s_output;
static sb_fpga_spi_stats_t s_stats;
static bool s_usb_pad_reclaim_warning_logged;
static sb_fpga_link_t s_link;
static uint8_t *s_tx_buf;   // DMA-capable, SB_FPGA_SPI_READ_LEN bytes (0x5C block, then 0xC3 block)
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
//     received records are still queued.
//   * Interrupt-driven, unlike polling_transmit, so a 2 KB read (~16 ms at
//     1 MHz) sleeps the task instead of spinning the CPU.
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

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static bool output_ready(void)
{
    if (s_output.tx == NULL) {
        return false;
    }
    return (s_output.is_ready == NULL) ? true : s_output.is_ready();
}

// ---------------------------------------------------------------------------
// Protocol v3 config block (contract section 3).
//
// Shared state: s_cfg is written by the control worker (requests) and the SPI task
// (send / echo bookkeeping), always under s_cfg_lock, for a few instructions at a
// time; the SPI transfer itself happens outside the lock on a copied block.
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

#define SB_CFG_WAIT_POLL_MS 10u

static portMUX_TYPE s_cfg_lock = portMUX_INITIALIZER_UNLOCKED;
static sb_fpga_cfg_sm_t s_cfg;
static bool s_cfg_ready;

static void cfg_init_once(void)
{
    static const uint32_t boot_baud[SB_CFG_UART_CHANNELS] = {
        CONFIG_SIGNALBENCH_FPGA_UART0_BAUD, CONFIG_SIGNALBENCH_FPGA_UART1_BAUD,
        CONFIG_SIGNALBENCH_FPGA_UART2_BAUD, CONFIG_SIGNALBENCH_FPGA_UART3_BAUD,
    };
    taskENTER_CRITICAL(&s_cfg_lock);
    if (!s_cfg_ready) {
        sb_fpga_cfg_sm_init(&s_cfg, boot_baud);
        s_cfg_ready = true;
    }
    taskEXIT_CRITICAL(&s_cfg_lock);
}

// SPI task: send the block when due (change, resync, or unconfirmed for 100 ms). The
// block and its request number are snapshotted together; a request that lands during
// the transfer is not marked sent (sb_fpga_cfg_sm_sent ignores a stale req).
static void cfg_service(void)
{
    uint8_t block[SB_CFG_BLOCK_LEN];
    uint32_t req = 0u;
    bool due;

    taskENTER_CRITICAL(&s_cfg_lock);
    due = sb_fpga_cfg_sm_due(&s_cfg, now_ms()) && sb_fpga_cfg_sm_block(&s_cfg, block, &req) == SB_CFG_BLOCK_LEN;
    taskEXIT_CRITICAL(&s_cfg_lock);
    if (!due) {
        return;
    }
    const esp_err_t err = sb_fpga_spi_send_config(s_fpga_dev, s_spi_mutex, s_tx_buf, block);
    taskENTER_CRITICAL(&s_cfg_lock);
    sb_fpga_cfg_sm_sent(&s_cfg, now_ms(), req);
    taskEXIT_CRITICAL(&s_cfg_lock);
    if (err == ESP_OK) {
        s_stats.cfg_sent++;
    } else {
        s_stats.cfg_errors++;
        s_stats.spi_errors++;
    }
}

static bool cfg_error(void)
{
    taskENTER_CRITICAL(&s_cfg_lock);
    const bool e = s_cfg_ready && sb_fpga_cfg_sm_error(&s_cfg);
    taskEXIT_CRITICAL(&s_cfg_lock);
    return e;
}

// Control worker: wait until the FPGA echoes request `req` (or a later one).
static esp_err_t cfg_wait(uint32_t req, uint32_t timeout_ms)
{
    if (req == 0u) {
        return ESP_ERR_INVALID_ARG;
    }
    for (uint32_t waited = 0u;; waited += SB_CFG_WAIT_POLL_MS) {
        taskENTER_CRITICAL(&s_cfg_lock);
        const bool done = sb_fpga_cfg_sm_done(&s_cfg, req);
        taskEXIT_CRITICAL(&s_cfg_lock);
        if (done) {
            return ESP_OK;
        }
        if (waited >= timeout_ms) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(SB_MS_TO_TICKS_CEIL(SB_CFG_WAIT_POLL_MS));
    }
}

esp_err_t sb_fpga_spi_live_request_probe_mode(uint8_t probe_mode)
{
    if (probe_mode >= SB_CFG_PROBE_MODES) {
        return ESP_ERR_INVALID_ARG;
    }
    cfg_init_once();
    taskENTER_CRITICAL(&s_cfg_lock);
    const uint32_t req = sb_fpga_cfg_sm_set_probe_mode(&s_cfg, probe_mode);
    taskEXIT_CRITICAL(&s_cfg_lock);
    return (req != 0u) ? ESP_OK : ESP_ERR_INVALID_ARG;
}

esp_err_t sb_fpga_spi_live_set_uart_baud(uint8_t channel, uint32_t baud, uint32_t timeout_ms)
{
    uint16_t div;

    if (channel >= SB_CFG_UART_CHANNELS || !sb_fpga_cfg_divisor(baud, &div)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_task_handle == NULL) {
        return ESP_ERR_INVALID_STATE;   // nobody would send the block
    }
    cfg_init_once();
    taskENTER_CRITICAL(&s_cfg_lock);
    const uint32_t prev = s_cfg.want_baud[channel];
    const uint32_t req = sb_fpga_cfg_sm_set_baud(&s_cfg, channel, baud);
    taskEXIT_CRITICAL(&s_cfg_lock);
    esp_err_t err = cfg_wait(req, timeout_ms);
    if (err == ESP_ERR_TIMEOUT) {
        // FAILED must mean nothing changed: put the previous divisor back (new gen),
        // unless the echo arrived just now.
        taskENTER_CRITICAL(&s_cfg_lock);
        const bool done = sb_fpga_cfg_sm_revert_baud(&s_cfg, req, channel, baud, prev);
        taskEXIT_CRITICAL(&s_cfg_lock);
        err = done ? ESP_OK : ESP_ERR_TIMEOUT;
    }
    return err;
}

esp_err_t sb_fpga_spi_live_set_spi_cfg(uint8_t spi_cfg, uint32_t timeout_ms)
{
    if ((spi_cfg & (uint8_t)~SB_CFG_SPI_MASK) != 0u) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_task_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    cfg_init_once();
    taskENTER_CRITICAL(&s_cfg_lock);
    const uint8_t prev = s_cfg.want.spi_cfg;
    const uint32_t req = sb_fpga_cfg_sm_set_spi_cfg(&s_cfg, spi_cfg);
    taskEXIT_CRITICAL(&s_cfg_lock);
    esp_err_t err = cfg_wait(req, timeout_ms);
    if (err == ESP_ERR_TIMEOUT) {
        taskENTER_CRITICAL(&s_cfg_lock);
        const bool done = sb_fpga_cfg_sm_revert_spi_cfg(&s_cfg, req, spi_cfg, prev);
        taskEXIT_CRITICAL(&s_cfg_lock);
        err = done ? ESP_OK : ESP_ERR_TIMEOUT;
    }
    return err;
}

uint32_t sb_fpga_spi_live_get_uart_baud(uint8_t channel)
{
    if (channel >= SB_CFG_UART_CHANNELS) {
        return 0u;
    }
    cfg_init_once();
    taskENTER_CRITICAL(&s_cfg_lock);
    const uint32_t b = s_cfg.applied_baud[channel];
    taskEXIT_CRITICAL(&s_cfg_lock);
    return b;
}

void sb_fpga_spi_live_get_cfg_status(uint8_t *gen, uint8_t *probe_mode_confirmed)
{
    cfg_init_once();
    taskENTER_CRITICAL(&s_cfg_lock);
    const uint8_t g = sb_fpga_cfg_sm_gen(&s_cfg);
    const uint8_t m = sb_fpga_cfg_sm_mode_confirmed(&s_cfg);
    taskEXIT_CRITICAL(&s_cfg_lock);
    if (gen != NULL) *gen = g;
    if (probe_mode_confirmed != NULL) *probe_mode_confirmed = m;
}

// ---------------------------------------------------------------------------
// Sniffer records (contract section 2) -> notifications (section 4), via the pure
// record pipeline. Backpressure: the next SPI read - and with it the ack that lets
// the FPGA free these records - is only issued once BLE has accepted every queued
// record. A refused notification is retried on the next poll.
//
// Shared state: s_rec is owned by fpga_spi_rec_task (one task); live_start()
// initialises it before the task exists.
// ---------------------------------------------------------------------------

static sb_rec_pipe_t s_rec;
static uint32_t s_last_dropped;   // FPGA cumulative dropped records at the last frame

static uint32_t esp_side_record_drops(void) { return s_rec.stats.no_client; }
static uint32_t record_layer_errors(void) { return s_rec.parser.stats.resyncs + s_rec.stats.overrun; }

static void publish_error_indicators(void)
{
    const sb_fpga_link_stats_t *ls = &s_link.stats;

    uint8_t fpga_errors = 0u;
    uint8_t mcu_errors = 0u;
    if (ls->bad_sync != 0u) fpga_errors |= SB_FPGA_ERROR_SYNC;
    if (ls->bad_len != 0u) fpga_errors |= SB_FPGA_ERROR_LENGTH;
    if (ls->bad_crc != 0u) fpga_errors |= SB_FPGA_ERROR_CRC;
    if (ls->ctrl_bad != 0u || ls->ack_rejected != 0u || cfg_error()) fpga_errors |= SB_FPGA_ERROR_CONTROL;
    if (ls->fpga_dropped != 0u) fpga_errors |= SB_FPGA_ERROR_DROPPED;
    if (ls->resyncs != 0u || ls->unexplained != 0u) fpga_errors |= SB_FPGA_ERROR_LINK_OTHER;
    if (s_stats.spi_errors != 0u) mcu_errors |= SB_MCU_ERROR_SPI;
    if (record_layer_errors() != 0u) mcu_errors |= SB_MCU_ERROR_RECORDS;
    // Records are only discarded while the output is not ready, so everything
    // discarded before a subscriber could receive data is excluded here. The
    // cumulative count stays in the console REC line.
    const bool ready = output_ready();
    if (ready && !s_output_was_ready) {
        s_drop_base = esp_side_record_drops();
    }
    s_output_was_ready = ready;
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

static bool io_tx(void *ctx, const uint8_t *pkt, size_t len)
{
    (void)ctx;
    return s_output.tx != NULL && s_output.tx(pkt, len);
}

static bool io_ready(void *ctx)
{
    (void)ctx;
    return output_ready();
}

static size_t io_max_len(void *ctx)
{
    (void)ctx;
    return (s_output.max_len != NULL) ? s_output.max_len() : SB_WIRE_MAX_FRAME_LEN;
}

static bool io_forwarded(void *ctx, uint8_t protocol)
{
    (void)ctx;
    return sb_ble_control_transport_forwarded(protocol);
}

// Overflow-only notification protocol: the selected one, FF when none / all.
static uint8_t io_selected(void *ctx)
{
    (void)ctx;
    return (uint8_t)sb_ble_control_get_protocol();
}

// resynced: the stream position jumped (first sync or FPGA restart / ACK_REJECTED).
// lost: it jumped while we were already synced, so records the FPGA never got an ack
// for are gone - flag it as a link drop.
static void rec_ingest(const sb_fpga_link_frame_t *frame, bool resynced, bool lost)
{
    uint32_t delta = 0u;

    if (resynced) {
        sb_rec_pipe_resync(&s_rec, lost);
    } else {
        delta = frame->dropped - s_last_dropped;   // mod 2^32
    }
    s_last_dropped = frame->dropped;
    (void)sb_rec_pipe_ingest(&s_rec, frame->payload, frame->payload_len, delta,
                             (frame->status & SB_FPGA_LINK_ST_DROPPED) != 0u, now_ms());
    if (sb_rec_pipe_queued(&s_rec) > 0 && !output_ready()) {
        sb_rec_pipe_discard(&s_rec);
        s_stats.skipped_reads++;
    }
}

// Returns false if the output refused a notification (records stay queued).
static bool rec_send(void)
{
    uint32_t baud[SB_CFG_UART_CHANNELS];
    uint8_t spi_mode;

    // Refresh the snapshot so the first packet after a new subscription does not
    // carry error bits from before it (publish also runs at the top of each loop).
    publish_error_indicators();
    taskENTER_CRITICAL(&s_cfg_lock);
    memcpy(baud, s_cfg.applied_baud, sizeof(baud));
    spi_mode = (uint8_t)(s_cfg.applied.spi_cfg & SB_SPI_ST_MODE_MASK);
    taskEXIT_CRITICAL(&s_cfg_lock);

    const sb_rec_pipe_io_t io = {
        .tx = io_tx,
        .ready = io_ready,
        .max_len = io_max_len,
        .forwarded = io_forwarded,
        .selected = io_selected,
        .baud = baud,
        .spi_mode = spi_mode,
    };
    const uint32_t before = s_rec.stats.notifications;
    const bool ok = sb_rec_pipe_send(&s_rec, now_ms(), &io);
    s_stats.frames_sent += s_rec.stats.notifications - before;
    return ok;
}

static void rec_log_status_if_due(TickType_t now, TickType_t *last_stats_log)
{
    static uint32_t last_can, last_uart;
    const TickType_t elapsed = now - *last_stats_log;
    const sb_fpga_link_stats_t *ls = &s_link.stats;
    const sb_link_rec_stats_t *ps = &s_rec.parser.stats;
    const sb_rec_pipe_stats_t *rs = &s_rec.stats;
    uint8_t gen = 0u, mode = 0u;

    if (elapsed < SB_MS_TO_TICKS_CEIL(SB_FPGA_SPI_STATS_LOG_MS)) {
        return;
    }
    const uint32_t ms = (uint32_t)(elapsed * portTICK_PERIOD_MS);
    const uint32_t can_rps = ms ? (uint32_t)(((uint64_t)(rs->sent[SB_REC_KIND_CAN] - last_can) * 1000u) / ms) : 0u;
    const uint32_t uart_rps = ms ? (uint32_t)(((uint64_t)(rs->sent[SB_REC_KIND_UART] - last_uart) * 1000u) / ms) : 0u;
    last_can = rs->sent[SB_REC_KIND_CAN];
    last_uart = rs->sent[SB_REC_KIND_UART];
    sb_fpga_spi_live_get_cfg_status(&gen, &mode);

    ESP_LOGI(TAG,
             "REC: CAN %u/s UART %u/s | decoded/sent can=%u/%u uart=%u/%u dio=%u/%u ctr=%u/%u i2c=%u/%u spi=%u/%u | "
             "filtered=%u no_client=%u overrun=%u mtu_small=%u | resync=%u skipped=%u | fpga_dropped=%u (session %u) | "
             "frames ok=%u bad sync/len/crc=%u/%u/%u ctrl_bad=%u ack_rej=%u | reads=%u spi_err=%u | "
             "cfg gen=%u mode=%u sent=%u err=%u | BLE frames=%u tx_fail=%u",
             (unsigned)can_rps, (unsigned)uart_rps,
             (unsigned)ps->can_records, (unsigned)rs->sent[SB_REC_KIND_CAN],
             (unsigned)ps->uart_records, (unsigned)rs->sent[SB_REC_KIND_UART],
             (unsigned)ps->dio_records, (unsigned)rs->sent[SB_REC_KIND_DIO],
             (unsigned)ps->ctr_records, (unsigned)rs->sent[SB_REC_KIND_CTR],
             (unsigned)ps->i2c_records, (unsigned)rs->sent[SB_REC_KIND_I2C],
             (unsigned)ps->spi_records, (unsigned)rs->sent[SB_REC_KIND_SPI],
             (unsigned)rs->filtered, (unsigned)rs->no_client, (unsigned)rs->overrun, (unsigned)rs->mtu_too_small,
             (unsigned)ps->resyncs, (unsigned)ps->skipped_bytes,
             (unsigned)ls->fpga_dropped, (unsigned)rs->fpga_dropped_total, (unsigned)ls->frames_ok,
             (unsigned)ls->bad_sync, (unsigned)ls->bad_len, (unsigned)ls->bad_crc, (unsigned)ls->ctrl_bad,
             (unsigned)ls->ack_rejected, (unsigned)s_stats.transactions, (unsigned)s_stats.spi_errors,
             (unsigned)gen, (unsigned)mode, (unsigned)s_stats.cfg_sent, (unsigned)s_stats.cfg_errors,
             (unsigned)s_stats.frames_sent, (unsigned)s_stats.tx_failures);
    *last_stats_log = now;
}

// Apply a frame's config echo (s_cfg) and tell the pipeline when the FPGA confirmed a
// new probe_mode (its loss marks belong to the capture that ended).
static void cfg_take_echo(const sb_fpga_link_frame_t *frame, bool resynced)
{
    taskENTER_CRITICAL(&s_cfg_lock);
    if (resynced) {
        sb_fpga_cfg_sm_resync(&s_cfg);   // send the config after every (re)sync
    }
    const uint8_t mode_before = s_cfg.applied.probe_mode;
    sb_fpga_cfg_sm_echo(&s_cfg, frame->cfg_gen, frame->cfg_probe_mode);
    const bool mode_changed = s_cfg.applied.probe_mode != mode_before;
    taskEXIT_CRITICAL(&s_cfg_lock);
    if (mode_changed) {
        sb_rec_pipe_mode_changed(&s_rec);
    }
}

// Stream disabled (STREAM_ENABLE 0, power-off quiesce): keep the config path alive so
// SET_BAUD / SET_SPI_CFG still confirm. One short 0x5C read per cycle, peeked: the link
// position is not advanced, so its control block re-acks the same point as the last real
// read (nothing is freed that was not delivered) and the FPGA resends the peeked samples
// once the stream is enabled again. No records are parsed, delivered or counted.
#define SB_FPGA_SPI_PEEK_LEN 32u
_Static_assert(SB_FPGA_SPI_PEEK_LEN % 4u == 0u && SB_FPGA_SPI_PEEK_LEN >= SB_FPGA_LINK_OVERHEAD + 2u &&
               SB_FPGA_SPI_PEEK_LEN <= CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES,
               "peek read must be a DMA-sized frame that fits the buffers");

static void cfg_poll_while_disabled(void)
{
    sb_fpga_link_frame_t frame;

    cfg_service();
    sb_fpga_link_build_ctrl(&s_link, s_tx_buf, SB_FPGA_SPI_PEEK_LEN);
    const esp_err_t err = fpga_spi_exchange(s_tx_buf, s_rx_buf, SB_FPGA_SPI_PEEK_LEN);
    if (err != ESP_OK) {
        s_stats.spi_errors++;
        return;
    }
    s_stats.transactions++;
    s_stats.bytes_clocked += SB_FPGA_SPI_PEEK_LEN;
    if (sb_fpga_link_peek(&s_link, s_rx_buf, SB_FPGA_SPI_PEEK_LEN, &frame) == SB_FPGA_LINK_OK) {
        cfg_take_echo(&frame, false);
    }
}

// One framed read per iteration:
//   1. Send the config block if due (its own CS transaction).
//   2. If nothing is queued: build the control block (acknowledging everything
//      received so far), clock SB_FPGA_SPI_READ_LEN bytes (DMA), check the frame,
//      take the config echo, and parse the new records.
//   3. Hand notifications to BLE; while it refuses, retry without reading, so the
//      FPGA keeps the records (nothing is acked until the next read).
//   4. If the frame filled the read, the FPGA has more: read again at once.
//      Otherwise wait for the poll period.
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

        // Both DMA buffers: TX alone can fail while RX succeeded (and vice versa).
        if ((s_rx_buf == NULL || s_tx_buf == NULL) &&
            (sb_fpga_spi_live_init_bus() != ESP_OK || !alloc_dma_buffers())) {
            ESP_LOGW(TAG, "FPGA SPI bus or DMA buffers unavailable, retrying");
            vTaskDelay(SB_MS_TO_TICKS_CEIL(1000));
            last_wake = xTaskGetTickCount();
            continue;
        }

        sb_rec_pipe_set_ready(&s_rec, output_ready());

        if (!s_enable) {
            cfg_poll_while_disabled();
            vTaskDelay(SB_MS_TO_TICKS_CEIL(20));
            last_wake = xTaskGetTickCount();
            continue;
        }

        cfg_service();

        read_again = false;
        if (sb_rec_pipe_queued(&s_rec) == 0) {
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
            const bool was_synced = s_link.synced;
            const uint32_t resyncs_before = s_link.stats.resyncs;
            if (sb_fpga_link_process(&s_link, s_rx_buf, SB_FPGA_SPI_READ_LEN, &frame) == SB_FPGA_LINK_OK) {
                read_again = frame.full;
                const bool jumped = s_link.stats.resyncs != resyncs_before;
                cfg_take_echo(&frame, !was_synced || jumped);
                if (!raw_console_dump_enabled()) {
                    rec_ingest(&frame, !was_synced || jumped, was_synced && jumped);
                }
            }
        }

        // has_work includes FPGA drops with no records to carry them (overflow-only).
        if (sb_rec_pipe_has_work(&s_rec) && !rec_send()) {
            s_stats.tx_failures++;
            read_again = false;
        }

        rec_log_status_if_due(xTaskGetTickCount(), &last_stats_log);

        if (read_again && sb_rec_pipe_queued(&s_rec) == 0) {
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
    // Real sniffer records: never counter-check.
    sb_fpga_link_init(&s_link, false);
    sb_rec_pipe_init(&s_rec);
    s_last_dropped = 0u;
    cfg_init_once();
    taskENTER_CRITICAL(&s_cfg_lock);
    sb_fpga_cfg_sm_resync(&s_cfg);
    taskEXIT_CRITICAL(&s_cfg_lock);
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

    if (xTaskCreate(fpga_spi_rec_task, "fpga_spi_live_task", SB_FPGA_SPI_TASK_STACK, NULL,
                    SB_FPGA_SPI_TASK_PRIO, &s_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create fpga_spi_live_task");
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }

    if (!raw_console_dump_enabled()) {
        ESP_LOGI(TAG, "FPGA framed SPI stream started: %u-byte DMA reads at %u Hz, every %u ms or back to back "
                      "when full; protocol v3 records -> notifications, config block 0xC3",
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
