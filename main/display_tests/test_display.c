#include "signalbench_display_view.h"
#include "signalbench_wire_format.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t framebuffer[SB_DISPLAY_WIDTH * SB_DISPLAY_HEIGHT * 2];
static uint8_t expected[sizeof(framebuffer)];
static unsigned calls;
static size_t transferred;
static unsigned fail_on_call;
static int min_x, min_y, max_x, max_y; // bounding box of the last render's writes

static bool capture(void *ctx, int x, int y, int width, int height,
                     const uint8_t *pixels, size_t length)
{
    (void)ctx;
    assert(x >= 0 && y >= 0 && width > 0 && height == 1);
    assert(x + width <= SB_DISPLAY_WIDTH && y + height <= SB_DISPLAY_HEIGHT);
    assert(length == (size_t)width * 2u && length <= 640u);
    ++calls;
    if (fail_on_call != 0 && calls == fail_on_call) return false;
    memcpy(framebuffer + ((size_t)y * SB_DISPLAY_WIDTH + (size_t)x) * 2u, pixels, length);
    transferred += length;
    if (x < min_x) min_x = x;
    if (y < min_y) min_y = y;
    if (x + width > max_x) max_x = x + width;
    if (y + 1 > max_y) max_y = y + 1;
    return true;
}

static void reset_counts(void)
{
    calls = 0; transferred = 0; fail_on_call = 0;
    min_x = SB_DISPLAY_WIDTH; min_y = SB_DISPLAY_HEIGHT; max_x = 0; max_y = 0;
}

static uint16_t pixel(int x, int y)
{
    const size_t o = ((size_t)y * SB_DISPLAY_WIDTH + (size_t)x) * 2u;
    return (uint16_t)((framebuffer[o] << 8) | framebuffer[o + 1u]);
}

// Pixels clearly brighter than the dark background (sum of 565 channels).
static unsigned bright_pixels(int left, int top, int width, int height)
{
    unsigned n = 0;
    for (int y = top; y < top + height; ++y) {
        for (int x = left; x < left + width; ++x) {
            const uint16_t v = pixel(x, y);
            if (((v >> 11) & 31) + ((v >> 6) & 31) + (v & 31) > 40) ++n;
        }
    }
    return n;
}

static void full(const sb_display_status_t *s)
{
    reset_counts();
    assert(sb_display_render(s, NULL, capture, NULL));
    assert(calls == SB_DISPLAY_HEIGHT && transferred == sizeof(framebuffer));
}

// A dirty update from `before` must give exactly the full-refresh image of `after`.
static void check_incremental(const sb_display_status_t *before, const sb_display_status_t *after)
{
    full(before);
    reset_counts();
    assert(sb_display_render(after, before, capture, NULL));
    memcpy(expected, framebuffer, sizeof(expected));
    memset(framebuffer, 0xA5, sizeof(framebuffer));
    full(after);
    assert(memcmp(expected, framebuffer, sizeof(expected)) == 0);
}

// Only the given box may be written when going from `before` to `after`.
static void check_confined(const sb_display_status_t *before, const sb_display_status_t *after,
                           int x, int y, int w, int h)
{
    full(before);
    reset_counts();
    assert(sb_display_render(after, before, capture, NULL));
    assert(calls > 0 && calls < SB_DISPLAY_HEIGHT);
    assert(min_x >= x && min_y >= y && max_x <= x + w && max_y <= y + h);
}

static void check_no_redraw(const sb_display_status_t *before, const sb_display_status_t *after)
{
    full(before);
    reset_counts();
    assert(sb_display_render(after, before, capture, NULL));
    assert(calls == 0);
}

typedef struct { const char *name; sb_display_status_t status; } preview_t;

static const preview_t PREVIEWS[] = {
    {"01_can_ok", {87, false, true, SB_BUS_CAN, 0, 0, 0}},
    {"02_i2c_ok", {64, false, true, SB_BUS_I2C, 0, 0, 0}},
    {"03_spi_ok", {100, true, true, SB_BUS_SPI, 0, 0, 0}},
    {"04_dio_ok", {42, false, true, SB_BUS_DIO, 0, 0, 0}},
    {"05_uart_ok", {73, true, true, SB_BUS_UART, 0, 0, 0}},
    {"05b_uart_rs485", {73, false, true, SB_BUS_UART, 0, 0, 1}},
    {"05c_uart_ttl", {73, false, true, SB_BUS_UART, 0, 0, 2}},
    {"06_idle_offline", {91, false, false, SB_BUS_NONE, SB_FPGA_ERROR_UNKNOWN, SB_MCU_ERROR_NO_PROTOCOL, 0}},
    {"07_i2c_rate_error", {58, false, true, SB_BUS_I2C, SB_FPGA_ERROR_RATE, 0, 0}},
    {"08_can_fpga_and_mcu", {18, false, true, SB_BUS_CAN, SB_FPGA_ERROR_CAPTURE | SB_FPGA_ERROR_DROPPED,
                             SB_MCU_ERROR_FRAME_LOSS, 0}},
    {"09_spi_many_errors", {7, false, true, SB_BUS_SPI,
                            SB_FPGA_ERROR_BUS_STUCK | SB_FPGA_ERROR_RATE | SB_FPGA_ERROR_LINK_OTHER |
                                SB_FPGA_ERROR_CONTROL,
                            SB_MCU_ERROR_GAUGE | SB_MCU_ERROR_DROPPED | SB_MCU_ERROR_BLE, 0}},
    {"10_uart_no_gauge", {0xFF, false, true, SB_BUS_UART, 0, SB_MCU_ERROR_GAUGE, 0}},
};

int main(int argc, char **argv)
{
    const sb_display_status_t base = {87, false, true, SB_BUS_CAN, 0, 0, 0};

    // Layout: content where the design puts it.
    full(&base);
    assert(bright_pixels(10, 10, 36, 20) > 40);    // battery glyph, top left
    assert(bright_pixels(50, 8, 60, 24) > 40);     // "87%"
    assert(bright_pixels(200, 4, 112, 30) > 40);   // BLE icon + "Connected", top right
    assert(bright_pixels(20, 48, 64, 64) > 600);   // protocol icon, left
    assert(bright_pixels(100, 50, 120, 36) > 200); // protocol name beside it
    assert(bright_pixels(12, 122, 296, 24) > 600); // probe chips
    assert(bright_pixels(12, 150, 296, 22) > 60);  // probe labels
    assert(bright_pixels(100, 196, 120, 24) > 40); // "No errors"

    // No traffic while nothing changes.
    reset_counts();
    assert(sb_display_render(&base, &base, capture, NULL));
    assert(calls == 0 && transferred == 0);

    sb_display_status_t next = base;
    next.battery_pct = 100;
    check_incremental(&base, &next);
    check_confined(&base, &next, 0, 0, 160, 40);
    next.charging = true;
    check_incremental(&base, &next);
    check_confined(&base, &next, 0, 0, 160, 40);

    next = base;
    next.connected = false;
    check_incremental(&base, &next);
    check_confined(&base, &next, 160, 0, 160, 40);

    next = base;
    next.fpga_errors = SB_FPGA_ERROR_RATE;
    check_incremental(&base, &next);
    check_confined(&base, &next, 0, 176, 320, 64);
    check_incremental(&next, &base); // panel erased back to "No errors"
    next.mcu_errors = 0x7F;
    next.fpga_errors = 0xFF;
    check_incremental(&base, &next);

    // UART source changes only the protocol region; ignored for other protocols.
    sb_display_status_t uart = base;
    uart.protocol = SB_BUS_UART;
    next = uart;
    next.uart_src = 1;
    check_incremental(&uart, &next);
    check_confined(&uart, &next, 0, 40, 320, 136);
    sb_display_status_t ttl = next;
    ttl.uart_src = 2;
    check_incremental(&next, &ttl);
    next = base;
    next.uart_src = 2;
    check_no_redraw(&base, &next);

    // Unavailable battery values look identical; never a false 0%.
    next = base;
    next.battery_pct = 0xFF;
    check_incremental(&base, &next);
    sb_display_status_t also_unknown = next;
    also_unknown.battery_pct = 101;
    also_unknown.charging = true;
    check_no_redraw(&next, &also_unknown);

    // MCU FF is the BLE "no protocol" sentinel, not eight error flags.
    next = base;
    next.mcu_errors = SB_MCU_ERROR_NO_PROTOCOL;
    check_no_redraw(&base, &next);

    // Every protocol, unknown values and back: full repaint (the tint follows the protocol).
    for (int protocol = SB_BUS_I2C; protocol < SB_BUS_COUNT; ++protocol) {
        next = base;
        next.protocol = (sb_bus_type_t)protocol;
        check_incremental(&base, &next);
    }
    next.protocol = SB_BUS_NONE;
    check_incremental(&base, &next);
    next.protocol = (sb_bus_type_t)0x55;
    check_incremental(&base, &next);
    check_incremental(&next, &base);

    // Arguments and failed transfers.
    reset_counts();
    assert(!sb_display_render(NULL, NULL, capture, NULL));
    assert(!sb_display_render(&base, NULL, NULL, NULL));
    assert(calls == 0);
    reset_counts();
    fail_on_call = 3;
    assert(!sb_display_render(&base, NULL, capture, NULL) && calls == 3);
    full(&base);
    next = base;
    next.mcu_errors = 0x48;
    reset_counts();
    fail_on_call = 2;
    assert(!sb_display_render(&next, &base, capture, NULL));
    reset_counts();
    assert(sb_display_render(&next, &base, capture, NULL)); // retried from the old cache
    memcpy(expected, framebuffer, sizeof(expected));
    full(&next);
    assert(memcmp(expected, framebuffer, sizeof(expected)) == 0);

    if (argc == 2) {
        for (size_t i = 0; i < sizeof(PREVIEWS) / sizeof(PREVIEWS[0]); ++i) {
            full(&PREVIEWS[i].status);
            char path[512];
            snprintf(path, sizeof(path), "%s/%s.rgb565", argv[1], PREVIEWS[i].name);
            FILE *f = fopen(path, "wb");
            assert(f != NULL);
            assert(fwrite(framebuffer, 1, sizeof(framebuffer), f) == sizeof(framebuffer));
            assert(fclose(f) == 0);
        }
    }
    puts("PASS: layout, no idle traffic, confined dirty regions == full refresh, unknown battery, "
         "MCU FF sentinel, all protocols, error panel, failed-transfer retry");
    return 0;
}
