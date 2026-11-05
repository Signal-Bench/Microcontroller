#include "signalbench_display_view.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t framebuffer[SB_DISPLAY_WIDTH * SB_DISPLAY_HEIGHT * 2];
static uint8_t expected[sizeof(framebuffer)];
static unsigned calls;
static size_t transferred;
static unsigned fail_on_call;

static bool capture(void *ctx, int x, int y, int width, int height,
                     const uint8_t *pixels, size_t length)
{
    (void)ctx;
    assert(x >= 0 && y >= 0 && width > 0 && height == 1);
    assert(x + width <= SB_DISPLAY_WIDTH && y + height <= SB_DISPLAY_HEIGHT);
    assert(length == (size_t)width * 2u && length <= 480u);
    ++calls;
    if (fail_on_call != 0 && calls == fail_on_call) return false;
    memcpy(framebuffer + ((size_t)y * SB_DISPLAY_WIDTH + (size_t)x) * 2u, pixels, length);
    transferred += length;
    return true;
}

static void reset_counts(void) { calls = 0; transferred = 0; fail_on_call = 0; }

static bool inside(int x, int y, int left, int top, int width, int height)
{
    return x >= left && x < left + width && y >= top && y < top + height;
}

static unsigned colored_pixels(int left, int top, int width, int height)
{
    unsigned result = 0;
    for (int y = top; y < top + height; ++y) {
        for (int x = left; x < left + width; ++x) {
            const size_t offset = ((size_t)y * SB_DISPLAY_WIDTH + (size_t)x) * 2u;
            if (framebuffer[offset] != 0 || framebuffer[offset + 1u] != 0) ++result;
        }
    }
    return result;
}

static void check_layout(const sb_display_status_t *status)
{
    assert(sb_display_render(status, NULL, capture, NULL));
    assert(calls == SB_DISPLAY_HEIGHT && transferred == sizeof(framebuffer));
    assert(colored_pixels(0, 0, 120, 32) != 0);     // battery top left
    assert(colored_pixels(120, 0, 120, 32) != 0);   // connection top right
    assert(colored_pixels(8, 144, 224, 32) != 0);   // protocol centered
    assert(colored_pixels(0, 288, 120, 32) != 0);   // FPGA bottom left
    assert(colored_pixels(120, 288, 120, 32) != 0); // MCU bottom right
    bool green_seen = false;
    for (int y = 0; y < SB_DISPLAY_HEIGHT; ++y) {
        for (int x = 0; x < SB_DISPLAY_WIDTH; ++x) {
            const size_t offset = ((size_t)y * SB_DISPLAY_WIDTH + (size_t)x) * 2u;
            if (framebuffer[offset] == 0 && framebuffer[offset + 1u] == 0) continue;
            assert(inside(x,y,8,8,104,16) || inside(x,y,124,8,108,16) ||
                   inside(x,y,8,116,224,16) || inside(x,y,8,144,224,32) ||
                   inside(x,y,8,296,108,16) || inside(x,y,136,296,96,16));
            // Check RGB565 byte order, not host endianness.
            if (framebuffer[offset] == 0x07 && framebuffer[offset + 1u] == 0xE0) green_seen = true;
        }
    }
    assert(green_seen);
}

static void check_incremental(const sb_display_status_t *before, const sb_display_status_t *after)
{
    reset_counts();
    assert(sb_display_render(before, NULL, capture, NULL));
    reset_counts();
    assert(sb_display_render(after, before, capture, NULL));
    assert(calls > 0 && calls < SB_DISPLAY_HEIGHT && transferred < sizeof(framebuffer));
    memcpy(expected, framebuffer, sizeof(expected));
    memset(framebuffer, 0xA5, sizeof(framebuffer));
    assert(sb_display_render(after, NULL, capture, NULL));
    // Dirty updates must produce exactly the same screen as a full refresh,
    // particularly when a long label is replaced with a shorter one.
    assert(memcmp(expected, framebuffer, sizeof(expected)) == 0);
}

int main(int argc, char **argv)
{
    sb_display_status_t base = {.battery_pct = 95, .connected = true,
                                .protocol = SB_BUS_CAN, .fpga_errors = 0, .mcu_errors = 0};
    check_layout(&base);
    reset_counts();
    assert(sb_display_render(&base, &base, capture, NULL));
    assert(calls == 0 && transferred == 0); // no continuous full-screen traffic

    sb_display_status_t next = base;
    next.battery_pct = 100;
    check_incremental(&base, &next);
    reset_counts();
    assert(sb_display_render(&base, &next, capture, NULL));
    assert(calls == 16 && transferred < 4000); // only the battery box
    next.battery_pct = 0;
    next.connected = false;
    next.protocol = SB_BUS_NONE;
    next.fpga_errors = 0x81;
    next.mcu_errors = 0xFF;
    check_incremental(&base, &next);
    check_incremental(&next, &base);

    next = base;
    next.battery_pct = 0xFF;
    check_incremental(&base, &next);
    sb_display_status_t also_unknown = next;
    also_unknown.battery_pct = 101;
    reset_counts();
    assert(sb_display_render(&also_unknown, &next, capture, NULL));
    assert(calls == 0); // unavailable values share BAT:--%, never a false 0%

    for (int protocol = SB_BUS_I2C; protocol < SB_BUS_COUNT; ++protocol) {
        next = base;
        next.protocol = (sb_bus_type_t)protocol;
        if (next.protocol != base.protocol) check_incremental(&base, &next);
    }
    next.protocol = (sb_bus_type_t)0x55;
    check_incremental(&base, &next);
    check_incremental(&next, &base); // erase the longer UNKNOWN label

    reset_counts();
    assert(!sb_display_render(NULL, NULL, capture, NULL));
    assert(!sb_display_render(&base, NULL, NULL, NULL));
    assert(calls == 0);
    fail_on_call = 3;
    assert(!sb_display_render(&base, NULL, capture, NULL) && calls == 3);
    reset_counts();
    assert(sb_display_render(&base, NULL, capture, NULL));
    next = base;
    next.mcu_errors = 0x48;
    reset_counts();
    fail_on_call = 2;
    assert(!sb_display_render(&next, &base, capture, NULL));
    reset_counts();
    assert(sb_display_render(&next, &base, capture, NULL));
    memcpy(expected, framebuffer, sizeof(expected));
    assert(sb_display_render(&next, NULL, capture, NULL));
    assert(memcmp(expected, framebuffer, sizeof(expected)) == 0);

    if (argc == 2) {
        assert(sb_display_render(&base, NULL, capture, NULL));
        FILE *preview = fopen(argv[1], "wb");
        assert(preview != NULL);
        assert(fwrite(framebuffer, 1, sizeof(framebuffer), preview) == sizeof(framebuffer));
        assert(fclose(preview) == 0);
    }
    puts("PASS: status layout, RGB565, all protocols, unknown battery, dirty updates, text erasure and failed-transfer retry");
    return 0;
}
