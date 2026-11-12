#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signalbench_stream_types.h"

// Landscape: the panel is mounted sideways (driver sets MADCTL MV).
#define SB_DISPLAY_WIDTH 320
#define SB_DISPLAY_HEIGHT 240

typedef struct {
    uint8_t battery_pct; // 0..100; anything else is unavailable.
    bool charging;      // BQ24232 /CHG asserted (only meaningful with a valid battery %).
    bool connected;     // BLE connection, independent of notification subscription.
    sb_bus_type_t protocol;
    uint8_t fpga_errors; // SB_FPGA_ERROR_* bitmask (signalbench_wire_format.h)
    uint8_t mcu_errors;  // SB_MCU_ERROR_* bitmask; whole-byte FF is treated as "no flags"
    uint8_t uart_src;    // UART only: 0 RS-232, 1 RS-485, 2 TTL on the probes (FPGA UART_SRC)
} sb_display_status_t;

// Probe numbers count the P1 header from the left: probe n = P1.(17 - n), so
// P1.16 is probe 1 and P1.1 (CAN-H) is probe 16.

// RGB565, most significant byte first. The callback must finish using pixels
// before returning; the renderer reuses its single scanline buffer immediately.
typedef bool (*sb_display_write_rect_fn)(void *ctx, int x, int y, int width, int height,
                                         const uint8_t *pixels, size_t length);

// previous == NULL clears/redraws the whole screen. Otherwise only changed
// regions are redrawn (a protocol change repaints everything, because the
// background tint follows the protocol colour, as on the app's select page).
// Retain the new status as previous only when this returns true.
bool sb_display_render(const sb_display_status_t *status, const sb_display_status_t *previous,
                        sb_display_write_rect_fn write_rect, void *ctx);
