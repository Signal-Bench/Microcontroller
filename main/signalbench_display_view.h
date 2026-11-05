#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signalbench_stream_types.h"

#define SB_DISPLAY_WIDTH 240
#define SB_DISPLAY_HEIGHT 320

typedef struct {
    uint8_t battery_pct; // 0..100; anything else is unavailable.
    bool connected;     // BLE connection, independent of notification subscription.
    sb_bus_type_t protocol;
    uint8_t fpga_errors;
    uint8_t mcu_errors;
} sb_display_status_t;

// RGB565, most significant byte first. The callback must finish using pixels
// before returning; the renderer reuses its single scanline buffer immediately.
typedef bool (*sb_display_write_rect_fn)(void *ctx, int x, int y, int width, int height,
                                         const uint8_t *pixels, size_t length);

// previous == NULL clears/redraws the whole screen. Otherwise only changed
// fields are redrawn, including their backgrounds to erase longer old text.
// Retain the new status as previous only when this returns true.
bool sb_display_render(const sb_display_status_t *status, const sb_display_status_t *previous,
                        sb_display_write_rect_fn write_rect, void *ctx);
