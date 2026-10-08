#include "signalbench_fpga_spi_live.h"

#include <stdbool.h>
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

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ
#define CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ 2000000
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS
#define CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS 10
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES
#define CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES 64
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

#define TAG "SB_FPGA_SPI"

#define SB_FPGA_SPI_HOST SPI2_HOST
#define SB_FPGA_SPI_TASK_STACK 4096
#define SB_FPGA_SPI_TASK_PRIO 5
#define SB_FPGA_SPI_STATS_LOG_MS 5000
#define SB_FPGA_SPI_MAX_TLV_DATA_LEN (SB_STREAM_MAX_PAYLOAD - SB_STREAM_FRAME_HDR_LEN - 3u - 3u - 3u - 2u)

#define SB_FPGA_SPI_MODE0 0u
#define SB_FPGA_SPI_CS_INDEX 0u

#define SB_ESP32H2_USB_D_MINUS_GPIO GPIO_NUM_26
#define SB_ESP32H2_USB_D_PLUS_GPIO GPIO_NUM_27

#define SB_MS_TO_TICKS_CEIL(ms) ((TickType_t)(((ms) + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS))

typedef struct {
    uint32_t transactions;
    uint32_t bytes_clocked;
    uint32_t frames_sent;
    uint32_t spi_errors;
    uint32_t tx_failures;
} sb_fpga_spi_stats_t;

static bool s_enable = true;
static bool s_task_live;
static bool s_spi_ready;
static spi_device_handle_t s_fpga_dev;
static SemaphoreHandle_t s_spi_mutex;
static TaskHandle_t s_task_handle;
static sb_stream_output_t s_output;
static sb_fpga_spi_stats_t s_stats;
static uint16_t s_frame_sequence;
static bool s_usb_pad_reclaim_warning_logged;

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
    err = spi_bus_initialize(SB_FPGA_SPI_HOST, &bus_cfg, SPI_DMA_DISABLED);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "SPI2 bus already initialized, adding FPGA device to existing bus");
    } else {
        ESP_RETURN_ON_ERROR(err, TAG, "failed to initialize SPI2 bus");
    }

    const spi_device_interface_config_t dev_cfg = {
        .mode = SB_FPGA_SPI_MODE0,
        .clock_speed_hz = CONFIG_SIGNALBENCH_FPGA_SPI_CLOCK_HZ,
        .spics_io_num = SB_PIN_FPGA_SPI_CSN,
        .queue_size = 1,
        .cs_ena_pretrans = 1,
        .cs_ena_posttrans = 1,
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

static esp_err_t fpga_spi_transmit(const uint8_t *tx_buf, uint8_t *rx_buf, size_t len)
{
    spi_transaction_t transaction = {
        .length = len * 8u,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };

    return spi_device_polling_transmit(s_fpga_dev, &transaction);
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

    memset(rx_buf, 0, len);
    err = fpga_spi_transmit(tx_buf, rx_buf, len);
    xSemaphoreGive(s_spi_mutex);
    return err;
}

static bool send_spi_rx_frame(const uint8_t *payload, size_t payload_len)
{
    const uint8_t chip_select = SB_FPGA_SPI_CS_INDEX;
    const uint8_t mode = SB_FPGA_SPI_MODE0;
    size_t offset = 0;

    if (payload == NULL || payload_len == 0) {
        return true;
    }

    while (offset < payload_len) {
        sb_frame_ctx_t frame;
        const size_t remaining = payload_len - offset;
        const uint8_t chunk_len = (uint8_t)(remaining > SB_FPGA_SPI_MAX_TLV_DATA_LEN
                                      ? SB_FPGA_SPI_MAX_TLV_DATA_LEN
                                      : remaining);

        sb_frame_init(&frame, SB_BUS_SPI);
        frame.seq = s_frame_sequence;
        if (!sb_frame_append_tlv(&frame, SB_TLV_SPI_CHIP_SELECT, &chip_select, sizeof(chip_select),
                                 &s_output, &s_stats.frames_sent, TAG)) {
            s_stats.tx_failures++;
            return false;
        }
        if (!sb_frame_append_tlv(&frame, SB_TLV_SPI_MODE, &mode, sizeof(mode),
                                 &s_output, &s_stats.frames_sent, TAG)) {
            s_stats.tx_failures++;
            return false;
        }
        if (!sb_frame_append_tlv(&frame, SB_TLV_SPI_DATA, &payload[offset], chunk_len,
                                 &s_output, &s_stats.frames_sent, TAG)) {
            s_stats.tx_failures++;
            return false;
        }
        const bool sent_ok = sb_frame_send(&frame, &s_output, &s_stats.frames_sent, TAG);
        s_frame_sequence = frame.seq;
        if (!sent_ok) {
            s_stats.tx_failures++;
            return false;
        }

        offset += chunk_len;
    }

    return true;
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
    return sb_bus_type_is_valid(type) ? ESP_ERR_NOT_SUPPORTED : ESP_ERR_INVALID_ARG;
}

static void log_rx_status_if_due(TickType_t now, TickType_t *last_stats_log,
                                 const uint8_t *rx_buf, size_t rx_len)
{
    char sample[3u * 8u + 1u] = {0};
    size_t sample_len = 0;
    const size_t preview_len = rx_len < 8u ? rx_len : 8u;

    if (s_stats.transactions != 1u &&
        (now - *last_stats_log) < SB_MS_TO_TICKS_CEIL(SB_FPGA_SPI_STATS_LOG_MS)) {
        return;
    }

    for (size_t i = 0; i < preview_len; i++) {
        sample_len += (size_t)snprintf(&sample[sample_len], sizeof(sample) - sample_len,
                                     "%s%02X", i == 0 ? "" : " ", rx_buf[i]);
    }

    ESP_LOGI(TAG,
             "RX reads=%u bytes=%u BLE_frames=%u output_ready=%u spi_err=%u tx_fail=%u sample=%s",
             (unsigned)s_stats.transactions,
             (unsigned)s_stats.bytes_clocked,
             (unsigned)s_stats.frames_sent,
             sb_frame_output_ready(&s_output) ? 1u : 0u,
             (unsigned)s_stats.spi_errors,
             (unsigned)s_stats.tx_failures,
             sample);
    *last_stats_log = now;
}

static void fpga_spi_live_task(void *arg)
{
    const uint8_t tx_buf[CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES] = {0};
    uint8_t rx_buf[CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES] = {0};
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_stats_log = last_wake;
    (void)arg;

    while (1) {
        if (!s_task_live) {
            s_task_handle = NULL;
            vTaskDelete(NULL);
            return;
        }

        if (!s_enable) {
            vTaskDelay(SB_MS_TO_TICKS_CEIL(20));
            continue;
        }

        const esp_err_t err = fpga_spi_exchange(tx_buf, rx_buf, sizeof(rx_buf));
        if (err == ESP_OK) {
            s_stats.transactions++;
            s_stats.bytes_clocked += sizeof(rx_buf);
            if (raw_console_dump_enabled()) {
                dump_rx_raw_console(rx_buf, sizeof(rx_buf));
            } else {
                if (raw_console_mirror_enabled()) {
                    dump_rx_raw_console(rx_buf, sizeof(rx_buf));
                }
                (void)send_spi_rx_frame(rx_buf, sizeof(rx_buf));
                log_rx_status_if_due(xTaskGetTickCount(), &last_stats_log, rx_buf, sizeof(rx_buf));
            }
        } else {
            s_stats.spi_errors++;
            ESP_LOGW(TAG, "SPI read failed: %s", esp_err_to_name(err));
            vTaskDelay(SB_MS_TO_TICKS_CEIL(100));
        }

        vTaskDelayUntil(&last_wake, SB_MS_TO_TICKS_CEIL(CONFIG_SIGNALBENCH_FPGA_SPI_POLL_PERIOD_MS));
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
    }

    if (s_task_handle != NULL) {
        s_task_live = true;
        return;
    }

    memset(&s_stats, 0, sizeof(s_stats));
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

    if (xTaskCreate(fpga_spi_live_task, "fpga_spi_live_task", SB_FPGA_SPI_TASK_STACK, NULL,
                    SB_FPGA_SPI_TASK_PRIO, &s_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create fpga_spi_live_task");
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }

    if (!raw_console_dump_enabled()) {
        ESP_LOGI(TAG, "FPGA raw SPI/TLV stream started: reading %u bytes every %u ms, no control commands",
                 (unsigned)CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES,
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
