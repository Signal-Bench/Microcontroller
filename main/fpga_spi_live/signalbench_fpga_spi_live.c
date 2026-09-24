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
#include "esp_rom_sys.h"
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

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_PARTIAL_LINE_FLUSH_MS
#define CONFIG_SIGNALBENCH_FPGA_SPI_PARTIAL_LINE_FLUSH_MS 100
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_MAX_LINE_LEN
#define CONFIG_SIGNALBENCH_FPGA_SPI_MAX_LINE_LEN 192
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_REQUIRE_HANDSHAKE
#define CONFIG_SIGNALBENCH_FPGA_SPI_REQUIRE_HANDSHAKE 0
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

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_RAW_DUMP_SKIP_CONTROL
#define CONFIG_SIGNALBENCH_FPGA_SPI_RAW_DUMP_SKIP_CONTROL 0
#endif

#ifndef CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS 0
#endif

#ifndef CONFIG_SIGNALBENCH_FPGA_SPI_PRINT_ASCII
#define CONFIG_SIGNALBENCH_FPGA_SPI_PRINT_ASCII 0
#endif

#define TAG "SB_FPGA_SPI"

#define SB_FPGA_SPI_HOST SPI2_HOST
#define SB_FPGA_SPI_TASK_STACK 4096
#define SB_FPGA_SPI_TASK_PRIO 5
#define SB_FPGA_SPI_STATS_LOG_MS 5000
#define SB_FPGA_SPI_READY_RETRY_MS 500
#define SB_FPGA_SPI_HANDSHAKE_ATTEMPTS 5
#define SB_FPGA_SPI_COMMAND_RX_BYTES 16
#define SB_FPGA_SPI_COMMAND_ATTEMPTS 3
#define SB_FPGA_SPI_COMMAND_TURNAROUND_US 20

#define SB_FPGA_SPI_MODE0 0u
#define SB_FPGA_SPI_CS_INDEX 0u

#define SB_PROTO_MAGIC_0 0x53u
#define SB_PROTO_MAGIC_1 0x42u
#define SB_PROTO_READY_0 0xA5u
#define SB_PROTO_READY_1 0x5Au
#define SB_PROTO_MODE_CMD 0x4Du
#define SB_PROTO_READY_OK_0 0x4Fu
#define SB_PROTO_READY_OK_1 0x4Bu
#define SB_PROTO_MODE_ACK 0x41u

#define SB_ESP32H2_USB_D_MINUS_GPIO GPIO_NUM_26
#define SB_ESP32H2_USB_D_PLUS_GPIO GPIO_NUM_27

#define SB_MS_TO_TICKS_CEIL(ms) ((TickType_t)(((ms) + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS))

typedef struct {
    uint32_t transactions;
    uint32_t bytes_clocked;
    uint32_t payload_bytes;
    uint32_t idle_fill_bytes;
    uint32_t lines_rx;
    uint32_t frames_sent;
    uint32_t spi_errors;
    uint32_t parse_errors;
    uint32_t line_bytes_dropped;
    uint32_t handshake_attempts;
    uint32_t handshake_failures;
    uint32_t mode_commands;
} sb_fpga_spi_stats_t;

static bool s_enable = true;
static bool s_task_live;
static bool s_spi_ready;
static bool s_ready_checked;
static bool s_ready_ok;
static spi_device_handle_t s_fpga_dev;
static SemaphoreHandle_t s_spi_mutex;
static TaskHandle_t s_task_handle;
static sb_stream_output_t s_output;
static sb_fpga_spi_stats_t s_stats;
static uint8_t s_line_buf[CONFIG_SIGNALBENCH_FPGA_SPI_MAX_LINE_LEN];
static size_t s_line_len;
static uint32_t s_line_dropped;
static TickType_t s_last_line_byte_tick;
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

static bool skip_control_traffic_for_raw_dump(void)
{
    return raw_console_dump_enabled() && CONFIG_SIGNALBENCH_FPGA_SPI_RAW_DUMP_SKIP_CONTROL;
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
    esp_err_t err;

    err = sb_fpga_spi_live_init_bus();
    if (err != ESP_OK) {
        return err;
    }

    if (s_spi_mutex != NULL) {
        if (xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
    }

    err = fpga_spi_transmit(tx_buf, rx_buf, len);

    if (s_spi_mutex != NULL) {
        xSemaphoreGive(s_spi_mutex);
    }

    return err;
}

static bool buffer_contains(const uint8_t *buf, size_t buf_len, const uint8_t *expected, size_t expected_len)
{
    if (expected_len == 0 || expected_len > buf_len) {
        return false;
    }

    for (size_t offset = 0; offset <= buf_len - expected_len; offset++) {
        if (memcmp(&buf[offset], expected, expected_len) == 0) {
            return true;
        }
    }

    return false;
}

static esp_err_t fpga_spi_command(const uint8_t command[4], const uint8_t expected[4], uint8_t *response)
{
    uint8_t command_rx[4] = {0};
    uint8_t response_tx[SB_FPGA_SPI_COMMAND_RX_BYTES] = {0};
    esp_err_t err = sb_fpga_spi_live_init_bus();

    if (err != ESP_OK) {
        return err;
    }
    if (s_spi_mutex != NULL && xSemaphoreTake(s_spi_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    err = fpga_spi_transmit(command, command_rx, sizeof(command_rx));
    if (err == ESP_OK) {
        // The response is prepared in fabric after the hard SPI block exposes
        // the command's final RX byte. Give that service path time to drain
        // RX and preload the first ACK byte before asserting CS again.
        esp_rom_delay_us(SB_FPGA_SPI_COMMAND_TURNAROUND_US);
        memset(response, 0, SB_FPGA_SPI_COMMAND_RX_BYTES);
        err = fpga_spi_transmit(response_tx, response, SB_FPGA_SPI_COMMAND_RX_BYTES);
    }

    if (s_spi_mutex != NULL) {
        xSemaphoreGive(s_spi_mutex);
    }
    if (err != ESP_OK) {
        return err;
    }

    return buffer_contains(response, SB_FPGA_SPI_COMMAND_RX_BYTES, expected, 4)
               ? ESP_OK
               : ESP_ERR_INVALID_RESPONSE;
}

static esp_err_t run_ready_handshake(void)
{
    const uint8_t tx[4] = {
        SB_PROTO_MAGIC_0,
        SB_PROTO_MAGIC_1,
        SB_PROTO_READY_0,
        SB_PROTO_READY_1,
    };
    const uint8_t expected[4] = {
        SB_PROTO_MAGIC_0,
        SB_PROTO_MAGIC_1,
        SB_PROTO_READY_OK_0,
        SB_PROTO_READY_OK_1,
    };
    uint8_t rx[SB_FPGA_SPI_COMMAND_RX_BYTES] = {0};
    esp_err_t err = ESP_OK;

    for (uint32_t attempt = 0; attempt < SB_FPGA_SPI_HANDSHAKE_ATTEMPTS; attempt++) {
        memset(rx, 0, sizeof(rx));
        err = fpga_spi_command(tx, expected, rx);
        s_stats.handshake_attempts++;
        if (err != ESP_OK) {
            if (err != ESP_ERR_INVALID_RESPONSE) {
                s_stats.spi_errors++;
            }
            s_stats.handshake_failures++;
            ESP_LOGW(TAG, "ready handshake failed: %s", esp_err_to_name(err));
            vTaskDelay(SB_MS_TO_TICKS_CEIL(20));
            continue;
        }

        s_ready_ok = true;
        ESP_LOGI(TAG, "FPGA ready handshake accepted");
        return ESP_OK;
    }

    s_ready_ok = false;
    return (err == ESP_OK) ? ESP_ERR_INVALID_RESPONSE : err;
}

static bool byte_is_idle_fill(uint8_t byte)
{
    return byte == 0x00u || byte == 0xFFu;
}

static bool byte_is_line_payload(uint8_t byte)
{
    return byte == '\t' || (byte >= 0x20u && byte <= 0x7Eu);
}

static bool append_overflow_tlvs(sb_frame_ctx_t *frame, uint32_t dropped)
{
    while (dropped > 0) {
        const uint16_t chunk = dropped > 0xFFFFu ? 0xFFFFu : (uint16_t)dropped;
        const uint8_t value[2] = {
            (uint8_t)(chunk & 0xFFu),
            (uint8_t)((chunk >> 8) & 0xFFu),
        };

        frame->flags |= SB_STREAM_FLAG_OVERFLOW | SB_STREAM_FLAG_DROPPED;
        if (!sb_frame_append_tlv(frame, SB_TLV_OVERFLOW, value, sizeof(value), &s_output, &s_stats.frames_sent, TAG)) {
            return false;
        }
        dropped -= chunk;
    }

    return true;
}

static void send_spi_line_frame(const uint8_t *line, size_t line_len, uint32_t dropped)
{
    sb_frame_ctx_t frame;
    const uint8_t chip_select = SB_FPGA_SPI_CS_INDEX;
    const uint8_t mode = SB_FPGA_SPI_MODE0;

    if (line_len == 0 && dropped == 0) {
        return;
    }

#if CONFIG_SIGNALBENCH_FPGA_SPI_PRINT_ASCII
    ESP_LOGI(TAG, "line[%u]: %.*s", (unsigned)line_len, (int)line_len, (const char *)line);
#endif

    sb_frame_init(&frame, SB_BUS_SPI);
    (void)sb_frame_append_tlv(&frame, SB_TLV_SPI_CHIP_SELECT, &chip_select, sizeof(chip_select),
                              &s_output, &s_stats.frames_sent, TAG);
    (void)sb_frame_append_tlv(&frame, SB_TLV_SPI_MODE, &mode, sizeof(mode), &s_output, &s_stats.frames_sent, TAG);
    (void)append_overflow_tlvs(&frame, dropped);
    (void)sb_frame_append_tlv(&frame, SB_TLV_SPI_DATA, line, (uint8_t)line_len,
                              &s_output, &s_stats.frames_sent, TAG);
    (void)sb_frame_send(&frame, &s_output, &s_stats.frames_sent, TAG);

    s_stats.lines_rx++;
}

static void flush_current_line(void)
{
    send_spi_line_frame(s_line_buf, s_line_len, s_line_dropped);
    s_line_len = 0;
    s_line_dropped = 0;
}

static void flush_partial_line_if_idle(TickType_t now)
{
    const TickType_t flush_ticks = SB_MS_TO_TICKS_CEIL(CONFIG_SIGNALBENCH_FPGA_SPI_PARTIAL_LINE_FLUSH_MS);

    if (s_line_len == 0) {
        return;
    }
    if ((now - s_last_line_byte_tick) >= flush_ticks) {
        flush_current_line();
    }
}

static void process_rx_byte(uint8_t byte, TickType_t now)
{
    if (byte_is_idle_fill(byte)) {
        s_stats.idle_fill_bytes++;
        return;
    }

    if (byte == '\r' || byte == '\n') {
        flush_current_line();
        return;
    }

    if (!byte_is_line_payload(byte)) {
        s_stats.parse_errors++;
        return;
    }

    s_stats.payload_bytes++;
    s_last_line_byte_tick = now;
    if (s_line_len < sizeof(s_line_buf)) {
        s_line_buf[s_line_len++] = byte;
    } else {
        s_line_dropped++;
        s_stats.line_bytes_dropped++;
    }
}

static void process_rx_buffer(const uint8_t *rx_buf, size_t len, TickType_t now)
{
    for (size_t i = 0; i < len; i++) {
        process_rx_byte(rx_buf[i], now);
    }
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
    const uint8_t tx[4] = {
        SB_PROTO_MAGIC_0,
        SB_PROTO_MAGIC_1,
        SB_PROTO_MODE_CMD,
        (uint8_t)type,
    };
    const uint8_t expected[4] = {
        SB_PROTO_MAGIC_0,
        SB_PROTO_MAGIC_1,
        SB_PROTO_MODE_ACK,
        (uint8_t)type,
    };
    uint8_t rx[SB_FPGA_SPI_COMMAND_RX_BYTES] = {0};
    esp_err_t err;

    if (!sb_bus_type_is_valid(type)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (skip_control_traffic_for_raw_dump()) {
        return ESP_OK;
    }

    err = ESP_ERR_INVALID_RESPONSE;
    for (uint32_t attempt = 0; attempt < SB_FPGA_SPI_COMMAND_ATTEMPTS; attempt++) {
        memset(rx, 0, sizeof(rx));
        err = fpga_spi_command(tx, expected, rx);
        s_stats.mode_commands++;
        if (err == ESP_OK) {
            break;
        }
        if (err != ESP_ERR_INVALID_RESPONSE) {
            s_stats.spi_errors++;
        }
        if (attempt + 1u < SB_FPGA_SPI_COMMAND_ATTEMPTS) {
            vTaskDelay(SB_MS_TO_TICKS_CEIL(2));
        }
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG,
                 "mode command for %s failed after %u attempts: %s, rx=%02X %02X %02X %02X %02X %02X %02X %02X",
                 sb_bus_type_to_str(type), (unsigned)SB_FPGA_SPI_COMMAND_ATTEMPTS,
                 esp_err_to_name(err), rx[0], rx[1], rx[2], rx[3],
                 rx[4], rx[5], rx[6], rx[7]);
        return err;
    }

    ESP_LOGI(TAG, "mode command acknowledged: %s", sb_bus_type_to_str(type));
    return ESP_OK;
}

static bool ensure_ready_for_reads(void)
{
    esp_err_t err;

    if (s_ready_checked && (s_ready_ok || !CONFIG_SIGNALBENCH_FPGA_SPI_REQUIRE_HANDSHAKE)) {
        return true;
    }

    err = run_ready_handshake();
    s_ready_checked = true;
    if (err == ESP_OK) {
        return true;
    }

    if (CONFIG_SIGNALBENCH_FPGA_SPI_REQUIRE_HANDSHAKE) {
        ESP_LOGW(TAG, "waiting for required FPGA ready handshake: %s", esp_err_to_name(err));
        vTaskDelay(SB_MS_TO_TICKS_CEIL(SB_FPGA_SPI_READY_RETRY_MS));
        s_ready_checked = false;
        return false;
    }

    ESP_LOGW(TAG, "continuing in raw SPI line mode without matched ready ack");
    return true;
}

#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
static void log_stats_if_due(TickType_t now, TickType_t *last_stats_log)
{
    if ((now - *last_stats_log) < SB_MS_TO_TICKS_CEIL(SB_FPGA_SPI_STATS_LOG_MS)) {
        return;
    }

    ESP_LOGI(TAG,
             "stats trans=%u clocked=%u payload=%u idle=%u lines=%u frames=%u spi_err=%u parse_err=%u dropped=%u handshake=%s",
             (unsigned)s_stats.transactions,
             (unsigned)s_stats.bytes_clocked,
             (unsigned)s_stats.payload_bytes,
             (unsigned)s_stats.idle_fill_bytes,
             (unsigned)s_stats.lines_rx,
             (unsigned)s_stats.frames_sent,
             (unsigned)s_stats.spi_errors,
             (unsigned)s_stats.parse_errors,
             (unsigned)s_stats.line_bytes_dropped,
             s_ready_ok ? "ok" : "not-acknowledged");
    *last_stats_log = now;
}
#endif

static void fpga_spi_live_task(void *arg)
{
    uint8_t tx_buf[CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES] = {0};
    uint8_t rx_buf[CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES] = {0};
    TickType_t last_wake = xTaskGetTickCount();
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
    TickType_t last_stats_log = last_wake;
#endif
    (void)arg;

    while (1) {
        TickType_t now;
        esp_err_t err;

        if (!s_task_live) {
            if (!raw_console_dump_enabled()) {
                flush_current_line();
            }
            s_task_handle = NULL;
            vTaskDelete(NULL);
            return;
        }

        if (!s_enable) {
            vTaskDelay(SB_MS_TO_TICKS_CEIL(20));
            continue;
        }

        if (!skip_control_traffic_for_raw_dump() && !ensure_ready_for_reads()) {
            continue;
        }

        memset(rx_buf, 0, sizeof(rx_buf));
        err = fpga_spi_exchange(tx_buf, rx_buf, sizeof(rx_buf));
        now = xTaskGetTickCount();
        if (err == ESP_OK) {
            s_stats.transactions++;
            s_stats.bytes_clocked += sizeof(rx_buf);
            if (raw_console_dump_enabled()) {
                dump_rx_raw_console(rx_buf, sizeof(rx_buf));
            } else {
                if (raw_console_mirror_enabled()) {
                    dump_rx_raw_console(rx_buf, sizeof(rx_buf));
                }
                process_rx_buffer(rx_buf, sizeof(rx_buf), now);
                flush_partial_line_if_idle(now);
            }
        } else {
            s_stats.spi_errors++;
            ESP_LOGW(TAG, "SPI read failed: %s", esp_err_to_name(err));
            vTaskDelay(SB_MS_TO_TICKS_CEIL(100));
        }

#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
        if (!raw_console_dump_enabled()) {
            log_stats_if_due(now, &last_stats_log);
        }
#endif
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
    s_line_len = 0;
    s_line_dropped = 0;
    s_ready_checked = false;
    s_ready_ok = false;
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
        ESP_LOGI(TAG, "FPGA SPI live stream started");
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
