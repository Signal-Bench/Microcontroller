#include "signalbench_display_view.h"

#include <stdio.h>
#include <string.h>

enum { BATTERY, CONNECTION, PROTOCOL, FPGA_ERRORS, MCU_ERRORS, FIELD_COUNT };
enum { LEFT, CENTER, RIGHT };
enum { WHITE = 0xFFFF, GREEN = 0x07E0, AMBER = 0xFD20, GRAY = 0x8410 };

typedef struct {
    int x, y, width, height, scale, align;
    uint16_t color;
    char text[16];
} field_t;

// Five-pixel-wide glyphs, one row per byte (bit 4 is the leftmost pixel).
typedef struct { char value; uint8_t rows[7]; } glyph_t;
static const glyph_t font[] = {
    {'0', {14,17,19,21,25,17,14}}, {'1', {4,12,4,4,4,4,14}},
    {'2', {14,17,1,2,4,8,31}},    {'3', {30,1,1,14,1,1,30}},
    {'4', {2,6,10,18,31,2,2}},   {'5', {31,16,16,30,1,1,30}},
    {'6', {14,16,16,30,17,17,14}}, {'7', {31,1,2,4,8,8,8}},
    {'8', {14,17,17,14,17,17,14}}, {'9', {14,17,17,15,1,1,14}},
    {'A', {14,17,17,31,17,17,17}}, {'B', {30,17,17,30,17,17,30}},
    {'C', {14,17,16,16,16,17,14}}, {'D', {30,17,17,17,17,17,30}},
    {'E', {31,16,16,30,16,16,31}}, {'F', {31,16,16,30,16,16,16}},
    {'G', {14,17,16,23,17,17,15}}, {'H', {17,17,17,31,17,17,17}},
    {'I', {14,4,4,4,4,4,14}},     {'J', {7,2,2,2,2,18,12}},
    {'K', {17,18,20,24,20,18,17}}, {'L', {16,16,16,16,16,16,31}},
    {'M', {17,27,21,21,17,17,17}}, {'N', {17,25,21,19,17,17,17}},
    {'O', {14,17,17,17,17,17,14}}, {'P', {30,17,17,30,16,16,16}},
    {'Q', {14,17,17,17,21,18,13}}, {'R', {30,17,17,30,20,18,17}},
    {'S', {15,16,16,14,1,1,30}},  {'T', {31,4,4,4,4,4,4}},
    {'U', {17,17,17,17,17,17,14}}, {'V', {17,17,17,17,17,10,4}},
    {'W', {17,17,17,21,21,21,10}}, {'X', {17,17,10,4,10,17,17}},
    {'Y', {17,17,10,4,4,4,4}},    {'Z', {31,1,2,4,8,16,31}},
    {':', {0,4,4,0,4,4,0}},      {'-', {0,0,0,14,0,0,0}},
    {'%', {24,25,2,4,8,19,3}},
};

static const char *protocol_name(sb_bus_type_t protocol)
{
    switch (protocol) {
    case SB_BUS_I2C: return "I2C";
    case SB_BUS_SPI: return "SPI";
    case SB_BUS_DIO: return "DIO";
    case SB_BUS_CAN: return "CAN";
    case SB_BUS_UART: return "UART";
    case SB_BUS_NONE: return "NONE";
    default: return "UNKNOWN";
    }
}

static void make_fields(const sb_display_status_t *status, field_t fields[FIELD_COUNT])
{
    fields[BATTERY] = (field_t){8, 8, 104, 16, 2, LEFT, WHITE, ""};
    fields[CONNECTION] = (field_t){124, 8, 108, 16, 2, RIGHT, GREEN, ""};
    fields[PROTOCOL] = (field_t){8, 144, 224, 32, 4, CENTER, WHITE, ""};
    fields[FPGA_ERRORS] = (field_t){8, 296, 108, 16, 2, LEFT, GREEN, ""};
    fields[MCU_ERRORS] = (field_t){136, 296, 96, 16, 2, RIGHT, GREEN, ""};

    if (status->battery_pct <= 100u) {
        snprintf(fields[BATTERY].text, sizeof(fields[BATTERY].text), "BAT:%u%%",
                 (unsigned)status->battery_pct);
        if (status->battery_pct <= 20u) fields[BATTERY].color = AMBER;
    } else {
        strcpy(fields[BATTERY].text, "BAT:--%");
        fields[BATTERY].color = GRAY;
    }
    strcpy(fields[CONNECTION].text, status->connected ? "CONNECTED" : "OFFLINE");
    if (!status->connected) fields[CONNECTION].color = GRAY;
    strcpy(fields[PROTOCOL].text, protocol_name(status->protocol));
    snprintf(fields[FPGA_ERRORS].text, sizeof(fields[FPGA_ERRORS].text), "FPGA:0X%02X",
             (unsigned)status->fpga_errors);
    snprintf(fields[MCU_ERRORS].text, sizeof(fields[MCU_ERRORS].text), "MCU:0X%02X",
             (unsigned)status->mcu_errors);
    if (status->fpga_errors != 0u) fields[FPGA_ERRORS].color = AMBER;
    if (status->mcu_errors != 0u) fields[MCU_ERRORS].color = AMBER;
}

static uint8_t glyph_row(char value, int row)
{
    if (row >= 7) return 0;
    for (size_t i = 0; i < sizeof(font) / sizeof(font[0]); ++i) {
        if (font[i].value == value) return font[i].rows[row];
    }
    return 0;
}

static void paint_text_row(const field_t *field, int y, int x, int width, uint8_t *pixels)
{
    if (y < field->y || y >= field->y + field->height) return;
    const int text_width = (int)strlen(field->text) * 6 * field->scale;
    int origin = field->x;
    if (field->align == CENTER) origin += (field->width - text_width) / 2;
    if (field->align == RIGHT) origin += field->width - text_width;
    const int row = (y - field->y) / field->scale;
    for (size_t i = 0; field->text[i] != '\0'; ++i) {
        const uint8_t bits = glyph_row(field->text[i], row);
        for (int col = 0; col < 5; ++col) {
            if ((bits & (1u << (4 - col))) == 0) continue;
            for (int repeat = 0; repeat < field->scale; ++repeat) {
                const int px = origin + ((int)i * 6 + col) * field->scale + repeat;
                if (px < x || px >= x + width) continue;
                const size_t offset = (size_t)(px - x) * 2u;
                pixels[offset] = (uint8_t)(field->color >> 8);
                pixels[offset + 1u] = (uint8_t)field->color;
            }
        }
    }
}

bool sb_display_render(const sb_display_status_t *status, const sb_display_status_t *previous,
                        sb_display_write_rect_fn write_rect, void *ctx)
{
    if (status == NULL || write_rect == NULL) return false;
    field_t fields[FIELD_COUNT], old[FIELD_COUNT];
    _Alignas(4) uint8_t pixels[SB_DISPLAY_WIDTH * 2];
    make_fields(status, fields);

    if (previous == NULL) {
        const field_t title = {8, 116, 224, 16, 2, CENTER, GRAY, "PROTOCOL"};
        for (int y = 0; y < SB_DISPLAY_HEIGHT; ++y) {
            memset(pixels, 0, sizeof(pixels));
            paint_text_row(&title, y, 0, SB_DISPLAY_WIDTH, pixels);
            for (int i = 0; i < FIELD_COUNT; ++i) {
                paint_text_row(&fields[i], y, 0, SB_DISPLAY_WIDTH, pixels);
            }
            if (!write_rect(ctx, 0, y, SB_DISPLAY_WIDTH, 1, pixels, sizeof(pixels))) return false;
        }
        return true;
    }

    make_fields(previous, old);
    for (int i = 0; i < FIELD_COUNT; ++i) {
        const field_t *field = &fields[i];
        if (field->color == old[i].color && strcmp(field->text, old[i].text) == 0) continue;
        const size_t length = (size_t)field->width * 2u;
        for (int y = field->y; y < field->y + field->height; ++y) {
            memset(pixels, 0, length);
            paint_text_row(field, y, field->x, field->width, pixels);
            if (!write_rect(ctx, field->x, y, field->width, 1, pixels, length)) return false;
        }
    }
    return true;
}
