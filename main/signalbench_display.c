#include "signalbench_display.h"
#include "sdkconfig.h"

#if CONFIG_SIGNALBENCH_DISPLAY_ENABLE

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "fpga_spi_live/signalbench_board_pins.h"
#include "fpga_spi_live/signalbench_fpga_spi_live.h"

#define DISPLAY_TASK_STACK 6144
#define DISPLAY_TASK_PRIORITY 2
#define MS_TICKS(ms) ((TickType_t)(((ms) + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS))

static const char *TAG = "SB_DISPLAY";
static esp_lcd_panel_io_handle_t s_io;
static esp_lcd_panel_handle_t s_panel;
static TaskHandle_t s_task;
static sb_display_snapshot_fn s_snapshot;

static bool pins_valid(void)
{
    const gpio_num_t controls[] = {SB_PIN_LCD_CS, SB_PIN_LCD_DC, SB_PIN_LCD_RST, SB_PIN_LCD_BL};
    const gpio_num_t bus[] = {SB_PIN_FPGA_SPI_SCK, SB_PIN_FPGA_SPI_MOSI,
                              SB_PIN_FPGA_SPI_MISO, SB_PIN_FPGA_SPI_CSN};
    for (size_t i = 0; i < sizeof(controls) / sizeof(controls[0]); ++i) {
        if (!GPIO_IS_VALID_OUTPUT_GPIO(controls[i])) return false;
        for (size_t j = 0; j < sizeof(bus) / sizeof(bus[0]); ++j) {
            if (controls[i] == bus[j]) return false;
        }
        for (size_t j = 0; j < i; ++j) {
            if (controls[i] == controls[j]) return false;
        }
    }
    return true;
}

static void release_display(void)
{
    (void)gpio_set_level(SB_PIN_LCD_BL, 0);
    if (s_panel != NULL) {
        (void)esp_lcd_panel_del(s_panel);
        s_panel = NULL;
    }
    if (s_io != NULL) {
        (void)esp_lcd_panel_io_del(s_io);
        s_io = NULL;
    }
    // The shared SPI bus and FPGA device remain owned by the FPGA driver.
}

static esp_err_t init_panel(void)
{
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "panel reset failed");
    vTaskDelay(MS_TICKS(120));
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "panel init failed");
    vTaskDelay(MS_TICKS(20)); // Complete the 120 ms sleep-out settling interval.

    // NHD-2.4-240320CF-BSXV-F panel-specific porch, power and gamma settings.
    // Datasheet: https://newhavendisplay.com/content/specs/NHD-2.4-240320CF-BSXV-F.pdf
    // RGB565 is selected by esp_lcd; the manufacturer's RGB666 demo is not used.
    static const struct {
        uint8_t command, length, data[14];
    } settings[] = {
        {0xB2, 5, {0x0C,0x0C,0x00,0x33,0x33}},
        {0xB7, 1, {0x35}}, {0xBB, 1, {0x2B}}, {0xC0, 1, {0x2C}},
        {0xC2, 2, {0x01,0xFF}}, {0xC3, 1, {0x11}}, {0xC4, 1, {0x20}},
        {0xC6, 1, {0x0F}}, {0xD0, 2, {0xA4,0xA1}},
        {0xE0,14, {0xD0,0x00,0x05,0x0E,0x15,0x0D,0x37,0x43,0x47,0x09,0x15,0x12,0x16,0x19}},
        {0xE1,14, {0xD0,0x00,0x05,0x0D,0x0C,0x06,0x2D,0x44,0x40,0x0E,0x1C,0x18,0x16,0x19}},
    };
    for (size_t i = 0; i < sizeof(settings) / sizeof(settings[0]); ++i) {
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(s_io, settings[i].command,
                             settings[i].data, settings[i].length), TAG, "panel settings failed");
    }
    // Landscape, 320x240. Checked on board 2 (2026-11-12): MV alone was flipped
    // top-to-bottom, MV|MX|MY mirrored left-to-right, MV|MY readable but upside
    // down, and MV|MX upright. ROTATE_180 selects MV|MY (the same image turned
    // 180 degrees) for a panel mounted the other way round.
#if CONFIG_SIGNALBENCH_DISPLAY_ROTATE_180
    const bool rotate = true;
#else
    const bool rotate = false;
#endif
    ESP_RETURN_ON_ERROR(esp_lcd_panel_swap_xy(s_panel, true), TAG, "orientation failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_mirror(s_panel, !rotate, rotate), TAG, "orientation failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_invert_color(s_panel, false), TAG, "inversion setting failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "display-on failed");
    return ESP_OK;
}

static bool write_rect(void *ctx, int x, int y, int width, int height,
                        const uint8_t *pixels, size_t length)
{
    (void)ctx;
    if (length != (size_t)width * (size_t)height * 2u) return false;
    const esp_err_t draw = esp_lcd_panel_draw_bitmap(s_panel, x, y, x + width, y + height, pixels);
    // tx_color is asynchronous. A no-command tx_param drains its queued DMA
    // transfers, including on an error path, before the scanline is reused.
    const esp_err_t drained = esp_lcd_panel_io_tx_param(s_io, -1, NULL, 0);
    // Release the bus between scanlines and let the higher-priority FPGA task
    // run. A full-width row occupies only 640 bytes; updates use smaller rows.
    vTaskDelay(1);
    return draw == ESP_OK && drained == ESP_OK;
}

static void display_task(void *arg)
{
    (void)arg;
    const esp_err_t err = init_panel();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "display initialization failed: %s", esp_err_to_name(err));
        release_display();
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    sb_display_status_t previous;
    bool valid = false, failed = false;
    for (;;) {
        sb_display_status_t status;
        s_snapshot(&status);
        if (sb_display_render(&status, valid ? &previous : NULL, write_rect, NULL)) {
            previous = status;
            valid = true;
            if (failed) ESP_LOGI(TAG, "display updates resumed");
            failed = false;
            (void)gpio_set_level(SB_PIN_LCD_BL, 1);
        } else {
            if (!failed) ESP_LOGW(TAG, "display transfer failed; retrying on next refresh");
            failed = true;
        }
        vTaskDelay(MS_TICKS(CONFIG_SIGNALBENCH_DISPLAY_REFRESH_MS));
    }
}

esp_err_t sb_display_start(sb_display_snapshot_fn snapshot)
{
    if (snapshot == NULL) return ESP_ERR_INVALID_ARG;
    if (s_task != NULL) return ESP_ERR_INVALID_STATE;
    if (!pins_valid()) {
        ESP_LOGE(TAG, "LCD controls conflict with SPI pins; select the board pin profile or fix custom definitions");
        return ESP_ERR_INVALID_ARG;
    }
    // This runs before the FPGA stream task is started, serializing bus setup.
    // Reuse its SPI host and pin definitions, including the F1 MOSI workaround.
    ESP_RETURN_ON_ERROR(sb_fpga_spi_live_init_bus(), TAG, "shared SPI bus unavailable");
    ESP_RETURN_ON_ERROR(gpio_set_level(SB_PIN_LCD_BL, 0), TAG, "backlight idle failed");
    const gpio_config_t backlight = {
        .pin_bit_mask = 1ULL << SB_PIN_LCD_BL,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&backlight), TAG, "backlight GPIO failed");

    const esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = SB_PIN_LCD_CS,
        .dc_gpio_num = SB_PIN_LCD_DC,
        .spi_mode = 0,
        .pclk_hz = CONFIG_SIGNALBENCH_DISPLAY_SPI_CLOCK_HZ,
        .trans_queue_depth = 1,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    esp_err_t err = esp_lcd_new_panel_io_spi(SB_FPGA_SPI_HOST, &io_config, &s_io);
    if (err != ESP_OK) goto fail;
    const esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = SB_PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
        .data_endian = LCD_RGB_DATA_ENDIAN_BIG,
    };
    err = esp_lcd_new_panel_st7789(s_io, &panel_config, &s_panel);
    if (err != ESP_OK) goto fail;
    s_snapshot = snapshot;
    if (xTaskCreate(display_task, "sb_display", DISPLAY_TASK_STACK, NULL,
                    DISPLAY_TASK_PRIORITY, &s_task) != pdPASS) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }
    ESP_LOGI(TAG, "NHD-2.4-240320CF-BSXV-F: 320x240 landscape, SPI %u Hz, CS=%d DC=%d RST=%d BL=%d",
             (unsigned)CONFIG_SIGNALBENCH_DISPLAY_SPI_CLOCK_HZ, (int)SB_PIN_LCD_CS,
             (int)SB_PIN_LCD_DC, (int)SB_PIN_LCD_RST, (int)SB_PIN_LCD_BL);
    return ESP_OK;

fail:
    release_display();
    return err;
}

#else

esp_err_t sb_display_start(sb_display_snapshot_fn snapshot)
{
    (void)snapshot;
    return ESP_OK;
}

#endif
