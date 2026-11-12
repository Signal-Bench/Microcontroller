// Status screen for the NHD-2.4-240320CF-BSXV-F, mounted sideways (320x240).
//
//   +--------------------------------------------+
//   | [###] 87% (bolt)            (bt) Connected |  battery top left, BLE top right
//   | [icon] CAN                                 |  same Material icon + colour as the
//   |        Controller Area Network             |  app's protocol-select pager card
//   |    (11)     (15)     (16)                  |  probes to connect, left to right
//   |     GND     CAN L    CAN H                 |  in header order
//   |        (ok) No errors  |  red error panel  |  FPGA / MCU flag names
//   +--------------------------------------------+
//
// Drawing is integer-only (the ESP32-H2 has no FPU) and works one scanline at
// a time: each region paints its own background and content for a given row,
// so a partial redraw produces exactly the pixels a full redraw would.
#include "signalbench_display_view.h"

#include <stdio.h>
#include <string.h>

#include "signalbench_display_assets.h"
#include "signalbench_wire_format.h"

typedef struct { uint8_t r, g, b; } rgb_t;

// Android app palette (ui/theme/Color.kt dark scheme, DashboardScreen.kt cards).
static const rgb_t BG             = {0x19, 0x1C, 0x1A}; // BackgroundDark
static const rgb_t ON_SURFACE     = {0xE1, 0xE3, 0xDF}; // OnSurfaceDark
static const rgb_t ON_SURFACE_VAR = {0xBF, 0xC9, 0xC2}; // OnSurfaceVariantDark
static const rgb_t OUTLINE        = {0x89, 0x93, 0x8D}; // OutlineDark
static const rgb_t PRIMARY        = {0x6C, 0xDB, 0xAC}; // PrimaryDark
static const rgb_t AMBER          = {0xFF, 0xB9, 0x51}; // low battery (no app equivalent)
static const rgb_t ERROR_C        = {0xFF, 0xB4, 0xAB}; // ErrorDark
static const rgb_t ERROR_CONT     = {0x93, 0x00, 0x0A}; // ErrorContainerDark
static const rgb_t ON_ERROR_CONT  = {0xFF, 0xDA, 0xD6}; // OnErrorContainerDark

// One probe chip: header probe number (P1.(17 - n)) and the signal on it.
// off = present on the header but not captured by the gateware.
typedef struct { uint8_t probe; const char *label; bool off; } pin_t;

typedef struct {
    const char *name, *subtitle;
    const sb_icon_t *icon;
    rgb_t color;
    const pin_t *pins;
    uint8_t pin_count;
} protocol_style_t;

// Probe use from the V5 gateware (fpga-code feat/v5 v5_core.v + signalbench_v5.pcf):
// IDCn sits on P1.(8+n), so IDC1 = probe 8 ... IDC8 = probe 1. IDC2 (probe 7)
// has no input: the PLL takes its FPGA pin. CAN = P1.1/2, RS-485 = P1.3/4,
// GND = P1.5/6 (probes 12/11), RS-232 = P1.7/8. Live netlist 2026-09-09.
#define PINS(a) (a), (uint8_t)(sizeof(a) / sizeof((a)[0]))
static const pin_t PINS_I2C[] = {{5, "SCL", false}, {8, "SDA", false}, {11, "GND", false}};
static const pin_t PINS_SPI[] = {{4, "CS", false}, {5, "SCK", false}, {6, "MISO", false},
                                 {8, "MOSI", false}, {11, "GND", false}};
static const pin_t PINS_DIO[] = {{1, "", false}, {2, "", false}, {3, "", false}, {4, "", false},
                                 {5, "", false}, {6, "", false}, {7, "off", true}, {8, "", false},
                                 {11, "GND", false}};
static const pin_t PINS_CAN[] = {{11, "GND", false}, {15, "CAN L", false}, {16, "CAN H", false}};
static const pin_t PINS_RS232[] = {{9, "TX", false}, {10, "RX", false}, {11, "GND", false}};
static const pin_t PINS_RS485[] = {{11, "GND", false}, {13, "B", false}, {14, "A", false}};
static const pin_t PINS_TTL[] = {{6, "TX", false}, {8, "RX", false}, {11, "GND", false}};

static protocol_style_t protocol_style(const sb_display_status_t *s)
{
    switch (s->protocol) {
    case SB_BUS_I2C:
        return (protocol_style_t){"I2C", "Inter-Integrated Circuit", &sb_icon_i2c, {0x7B, 0xA4, 0xC6}, PINS(PINS_I2C)};
    case SB_BUS_SPI:
        return (protocol_style_t){"SPI", "Serial Peripheral Interface", &sb_icon_spi, {0xB3, 0xCC, 0xBD}, PINS(PINS_SPI)};
    case SB_BUS_DIO:
        return (protocol_style_t){"Digital IO", "Probe 7 not captured", &sb_icon_dio, {0xA5, 0xCC, 0xE0}, PINS(PINS_DIO)};
    case SB_BUS_CAN:
        return (protocol_style_t){"CAN", "Controller Area Network", &sb_icon_can, ERROR_C, PINS(PINS_CAN)};
    case SB_BUS_UART: {
        const rgb_t c = {0x89, 0xB3, 0x8D};
        if (s->uart_src == 1u) return (protocol_style_t){"UART", "RS-485", &sb_icon_uart, c, PINS(PINS_RS485)};
        if (s->uart_src == 2u) return (protocol_style_t){"UART", "TTL on the probes", &sb_icon_uart, c, PINS(PINS_TTL)};
        return (protocol_style_t){"UART", "RS-232", &sb_icon_uart, c, PINS(PINS_RS232)};
    }
    case SB_BUS_NONE:
        return (protocol_style_t){"Idle", "Select a protocol\nin the app", &sb_icon_idle, OUTLINE, NULL, 0};
    default:
        return (protocol_style_t){"Unknown", "Unrecognised\nprotocol byte", &sb_icon_idle, OUTLINE, NULL, 0};
    }
}

// ------------------------------------------------------------ scanline state
// Colours are kept with 4 fractional bits (0..4080) until the final RGB565
// quantisation, where a 4x4 Bayer matrix hides banding in the tint gradient.
typedef struct { uint16_t r, g, b; } rgb12_t;

typedef struct {
    int y;          // row being painted
    int x0, width;  // span being painted
    rgb12_t *px;    // width entries
    rgb_t tint;     // protocol colour
} row_t;

static const uint8_t BAYER[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};

static uint16_t mix(uint16_t a, uint16_t b, int num, int den)
{
    return (uint16_t)((int)a + (((int)b - (int)a) * num) / den);
}

// Background, like the app pager page: protocol colour at 15% over the
// background at the top, plain background mid-screen, 5% at the bottom.
static rgb12_t background(const rgb_t *tint, int y)
{
    const rgb12_t bg = {BG.r * 16u, BG.g * 16u, BG.b * 16u};
    const int half = SB_DISPLAY_HEIGHT / 2;
    // tint alpha in 1/1600 steps (15% -> 240, 5% -> 80) keeps the ramp smooth before dithering
    const int a = y < half ? 240 * (half - y) / half
                           : 80 * (y - half) / (SB_DISPLAY_HEIGHT - 1 - half);
    return (rgb12_t){mix(bg.r, tint->r * 16u, a, 1600), mix(bg.g, tint->g * 16u, a, 1600),
                     mix(bg.b, tint->b * 16u, a, 1600)};
}

static void fill_background(row_t *row)
{
    const rgb12_t bg = background(&row->tint, row->y);
    for (int i = 0; i < row->width; ++i) row->px[i] = bg;
}

// Blend colour c over pixel x of the current row with coverage alpha/15.
static void blend(row_t *row, int x, const rgb_t *c, unsigned alpha)
{
    if (alpha == 0u || x < row->x0 || x >= row->x0 + row->width) return;
    rgb12_t *p = &row->px[x - row->x0];
    p->r = mix(p->r, c->r * 16u, (int)alpha, 15);
    p->g = mix(p->g, c->g * 16u, (int)alpha, 15);
    p->b = mix(p->b, c->b * 16u, (int)alpha, 15);
}

static void draw_alpha(row_t *row, const uint8_t *alpha, int w, int h, int x, int y, const rgb_t *c)
{
    if (row->y < y || row->y >= y + h) return;
    const uint8_t *line = alpha + (size_t)(row->y - y) * (size_t)((w + 1) / 2);
    int from = row->x0 > x ? row->x0 - x : 0;
    int to = row->x0 + row->width < x + w ? row->x0 + row->width - x : w;
    for (int i = from; i < to; ++i) {
        const uint8_t byte = line[i / 2];
        blend(row, x + i, c, (i & 1) ? (byte & 0x0Fu) : (byte >> 4));
    }
}

static void draw_icon(row_t *row, const sb_icon_t *icon, int x, int y, const rgb_t *c)
{
    draw_alpha(row, icon->alpha, icon->width, icon->height, x, y, c);
}

static const sb_glyph_t *glyph(const sb_font_t *font, char ch)
{
    const unsigned index = (unsigned)(unsigned char)ch - font->first;
    if (index >= font->count) return &font->glyphs['?' - font->first];
    return &font->glyphs[index];
}

// Widest line; '\n' starts a new line.
static int text_width(const sb_font_t *font, const char *text)
{
    int w = 0, line = 0;
    for (; *text != '\0'; ++text) {
        if (*text == '\n') { line = 0; continue; }
        line += glyph(font, *text)->advance;
        if (line > w) w = line;
    }
    return w;
}

static int text_lines(const char *text)
{
    int n = 1;
    for (; *text != '\0'; ++text) n += *text == '\n';
    return n;
}

#define LINE_PITCH 20 // medium16 line spacing for multi-line text

// Returns the pen position after the text; '\n' returns to x one line lower.
static int draw_text(row_t *row, const sb_font_t *font, const char *text, int x, int baseline,
                     const rgb_t *c)
{
    const int start = x;
    for (; *text != '\0'; ++text) {
        if (*text == '\n') {
            x = start;
            baseline += LINE_PITCH;
            continue;
        }
        const sb_glyph_t *g = glyph(font, *text);
        if (g->width != 0u) {
            draw_alpha(row, font->alpha + g->offset, g->width, g->height, x + g->left,
                       baseline + g->top, c);
        }
        x += g->advance;
    }
    return x;
}

// Anti-aliased rounded rectangle (4x4 supersampled corners); c == NULL paints
// the background back, which is how outlines are hollowed out.
static void fill_round_rect(row_t *row, int x, int y, int w, int h, int r, const rgb_t *c)
{
    if (row->y < y || row->y >= y + h) return;
    const int from = row->x0 > x ? row->x0 : x;
    const int to = row->x0 + row->width < x + w ? row->x0 + row->width : x + w;
    const rgb12_t bg = background(&row->tint, row->y);
    for (int px = from; px < to; ++px) {
        unsigned coverage = 16u;
        const bool left = px < x + r, right = px >= x + w - r;
        const bool top = row->y < y + r, bottom = row->y >= y + h - r;
        if ((left || right) && (top || bottom)) {
            // corner: count 4x4 samples inside the circle, in 1/8-pixel units
            const int cx = left ? x + r : x + w - r, cy = top ? y + r : y + h - r;
            coverage = 0u;
            for (int sy = 0; sy < 4; ++sy) {
                for (int sx = 0; sx < 4; ++sx) {
                    const int dx = (px - cx) * 8 + sx * 2 + 1;
                    const int dy = (row->y - cy) * 8 + sy * 2 + 1;
                    if (dx * dx + dy * dy <= r * r * 64) ++coverage;
                }
            }
        }
        if (coverage == 0u) continue;
        const unsigned alpha = (coverage * 15u + 8u) / 16u;
        if (c != NULL) {
            blend(row, px, c, alpha);
        } else {
            rgb12_t *p = &row->px[px - row->x0];
            p->r = mix(p->r, bg.r, (int)alpha, 15);
            p->g = mix(p->g, bg.g, (int)alpha, 15);
            p->b = mix(p->b, bg.b, (int)alpha, 15);
        }
    }
}

// ------------------------------------------------------------------ regions
enum { R_BATTERY, R_LINK, R_PROTOCOL, R_ERRORS, REGION_COUNT };
typedef struct { int x, y, w, h; } rect_t;
static const rect_t REGIONS[REGION_COUNT] = {
    [R_BATTERY]  = {0, 0, 160, 40},
    [R_LINK]     = {160, 0, 160, 40},
    [R_PROTOCOL] = {0, 40, 320, 136},
    [R_ERRORS]   = {0, 176, 320, 64},
};

static bool battery_known(const sb_display_status_t *s) { return s->battery_pct <= 100u; }

static void paint_battery(row_t *row, const sb_display_status_t *s)
{
    const int bx = 12, by = 12, bw = 30, bh = 16;
    const bool known = battery_known(s);
    const unsigned pct = known ? s->battery_pct : 0u;
    const rgb_t *level = !known ? &OUTLINE : pct <= 10u ? &ERROR_C : pct <= 20u ? &AMBER : &PRIMARY;
    const rgb_t *frame = known ? &ON_SURFACE : &OUTLINE;

    fill_round_rect(row, bx, by, bw, bh, 4, frame);            // body
    fill_round_rect(row, bx + 2, by + 2, bw - 4, bh - 4, 2, NULL);
    fill_round_rect(row, bx + bw, by + 5, 3, bh - 10, 1, frame); // terminal nub
    if (known) {
        const int inner = bw - 8;
        int fill = (int)((pct * (unsigned)inner + 50u) / 100u);
        if (pct > 0u && fill == 0) fill = 1;
        if (fill > 0) fill_round_rect(row, bx + 4, by + 4, fill, bh - 8, 1, level);
    }

    char text[8];
    if (known) snprintf(text, sizeof(text), "%u%%", pct);
    else strcpy(text, "--%");
    const rgb_t *text_color = !known ? &OUTLINE : pct <= 20u ? level : &ON_SURFACE;
    const int end = draw_text(row, &sb_font_medium20, text, 52, 27, text_color);
    if (known && s->charging) draw_icon(row, &sb_icon_bolt, end + 3, 11, &AMBER);
}

static void paint_link(row_t *row, const sb_display_status_t *s)
{
    const char *text = s->connected ? "Connected" : "Offline";
    const rgb_t *c = s->connected ? &ON_SURFACE : &OUTLINE;
    const int right = SB_DISPLAY_WIDTH - 12;
    const int x = right - text_width(&sb_font_medium16, text);
    draw_text(row, &sb_font_medium16, text, x, 26, c);
    draw_icon(row, s->connected ? &sb_icon_bt_on : &sb_icon_bt_off, x - 26, 8,
              s->connected ? &PRIMARY : &OUTLINE);
}

// Icon on the left, name and subtitle beside it, then the probe chips in
// header order. Without chips the header block is centred in the region.
#define CHIP_Y 122
#define CHIP_H 24
#define CHIP_LABEL_BASELINE 166

static int chip_width(const pin_t *p)
{
    char num[4];
    snprintf(num, sizeof(num), "%u", p->probe);
    const int w = text_width(&sb_font_medium16, num) + 12;
    return w < 24 ? 24 : w;
}

static int pin_slot(const pin_t *p)
{
    const int c = chip_width(p), l = text_width(&sb_font_medium16, p->label);
    return c > l ? c : l;
}

static void paint_pins(row_t *row, const protocol_style_t *style)
{
    const int left = 12, avail = SB_DISPLAY_WIDTH - 24;
    int total = 0;
    for (int i = 0; i < style->pin_count; ++i) total += pin_slot(&style->pins[i]);
    int gap = style->pin_count > 1 ? (avail - total) / (style->pin_count - 1) : 0;
    if (gap > 22) gap = 22;
    int x = left + (avail - total - gap * (style->pin_count - 1)) / 2;
    for (int i = 0; i < style->pin_count; ++i) {
        const pin_t *p = &style->pins[i];
        const int slot = pin_slot(p), cw = chip_width(p), cx = x + (slot - cw) / 2;
        const bool gnd = strcmp(p->label, "GND") == 0;
        const rgb_t *fill = p->off || gnd ? &OUTLINE : &style->color;
        fill_round_rect(row, cx, CHIP_Y, cw, CHIP_H, 7, fill);
        if (p->off) fill_round_rect(row, cx + 2, CHIP_Y + 2, cw - 4, CHIP_H - 4, 5, NULL);
        char num[4];
        snprintf(num, sizeof(num), "%u", p->probe);
        const int nw = text_width(&sb_font_medium16, num);
        draw_text(row, &sb_font_medium16, num, cx + (cw - nw) / 2, CHIP_Y + 18, p->off ? &OUTLINE : &BG);
        const int lw = text_width(&sb_font_medium16, p->label);
        draw_text(row, &sb_font_medium16, p->label, x + (slot - lw) / 2, CHIP_LABEL_BASELINE,
                  p->off ? &OUTLINE : &ON_SURFACE_VAR);
        x += slot + gap;
    }
}

static void paint_protocol(row_t *row, const sb_display_status_t *s)
{
    const protocol_style_t style = protocol_style(s);
    const rect_t *r = &REGIONS[R_PROTOCOL];
    const int icon_x = 20, text_x = icon_x + style.icon->width + 16;
    // name cap height ~29 px, then subtitle lines at LINE_PITCH
    const int block = 29 + 24 + (text_lines(style.subtitle) - 1) * LINE_PITCH + 4;
    const int top = style.pin_count > 0 ? r->y + 8 : r->y + (r->h - style.icon->height) / 2;
    const int name_baseline = style.pin_count > 0 ? top + (style.icon->height - block) / 2 + 29
                                                  : r->y + (r->h - block) / 2 + 29;
    draw_icon(row, style.icon, icon_x, top, &style.color);
    draw_text(row, &sb_font_bold40, style.name, text_x, name_baseline, &style.color);
    draw_text(row, &sb_font_medium16, style.subtitle, text_x, name_baseline + 24, &ON_SURFACE_VAR);
    if (style.pin_count > 0) paint_pins(row, &style);
}

typedef struct { uint8_t mask; const char *name; } flag_t;
// Most important first: these are what fits on the line before "+N".
static const flag_t FPGA_FLAGS[] = {
    {SB_FPGA_ERROR_UNKNOWN, "No link"},      {SB_FPGA_ERROR_LINK_FRAME, "Bad frames"},
    {SB_FPGA_ERROR_BUS_STUCK, "Bus stuck"},  {SB_FPGA_ERROR_RATE, "Rate too fast"},
    {SB_FPGA_ERROR_DROPPED, "Dropped"},      {SB_FPGA_ERROR_CAPTURE, "Capture"},
    {SB_FPGA_ERROR_LINK_OTHER, "Resync"},    {SB_FPGA_ERROR_CONTROL, "Control"},
};
static const flag_t MCU_FLAGS[] = {
    {SB_MCU_ERROR_GAUGE, "Gauge"},           {SB_MCU_ERROR_BOARD, "Charger/IO"},
    {SB_MCU_ERROR_SPI, "SPI driver"},        {SB_MCU_ERROR_RECORDS, "Parser"},
    {SB_MCU_ERROR_DROPPED, "Records lost"},  {SB_MCU_ERROR_FRAME_LOSS, "Overflow"},
    {SB_MCU_ERROR_BLE, "BLE"},               {0x80u, "Reserved"},
};

static uint8_t mcu_flags(const sb_display_status_t *s)
{
    return s->mcu_errors == SB_MCU_ERROR_NO_PROTOCOL ? 0u : s->mcu_errors;
}

// "FPGA  Bus stuck, Rate too fast +1": as many names as fit, then the remainder count.
static void paint_flag_line(row_t *row, const char *label, uint8_t mask, const flag_t *flags,
                            int baseline)
{
    const int left = 24, right = SB_DISPLAY_WIDTH - 24;
    int x = draw_text(row, &sb_font_medium16, label, left, baseline, &ERROR_C) + 10;
    unsigned remaining = 0u;
    for (int i = 0; i < 8; ++i) remaining += (mask & flags[i].mask) ? 1u : 0u;
    bool first = true;
    for (int i = 0; i < 8; ++i) {
        if ((mask & flags[i].mask) == 0u) continue;
        char tail[8];
        snprintf(tail, sizeof(tail), " +%u", remaining - 1u);
        const int need = text_width(&sb_font_medium16, first ? "" : ", ") +
                         text_width(&sb_font_medium16, flags[i].name) +
                         (remaining > 1u ? text_width(&sb_font_medium16, tail) : 0);
        if (x + need > right) {
            snprintf(tail, sizeof(tail), first ? "+%u" : " +%u", remaining);
            draw_text(row, &sb_font_medium16, tail, x, baseline, &ON_ERROR_CONT);
            return;
        }
        if (!first) x = draw_text(row, &sb_font_medium16, ", ", x, baseline, &ON_ERROR_CONT);
        x = draw_text(row, &sb_font_medium16, flags[i].name, x, baseline, &ON_ERROR_CONT);
        first = false;
        --remaining;
    }
}

static void paint_errors(row_t *row, const sb_display_status_t *s)
{
    const uint8_t fpga = s->fpga_errors, mcu = mcu_flags(s);
    if (fpga == 0u && mcu == 0u) {
        const char *text = "No errors";
        const int w = sb_icon_ok.width + 8 + text_width(&sb_font_medium16, text);
        const int x = (SB_DISPLAY_WIDTH - w) / 2;
        draw_icon(row, &sb_icon_ok, x, 198, &PRIMARY);
        draw_text(row, &sb_font_medium16, text, x + sb_icon_ok.width + 8, 214, &ON_SURFACE_VAR);
        return;
    }
    fill_round_rect(row, 12, 182, SB_DISPLAY_WIDTH - 24, 52, 12, &ERROR_CONT);
    if (fpga != 0u && mcu != 0u) {
        paint_flag_line(row, "FPGA", fpga, FPGA_FLAGS, 203);
        paint_flag_line(row, "MCU", mcu, MCU_FLAGS, 225);
    } else if (fpga != 0u) {
        paint_flag_line(row, "FPGA", fpga, FPGA_FLAGS, 214);
    } else {
        paint_flag_line(row, "MCU", mcu, MCU_FLAGS, 214);
    }
}

static void paint_region(int region, row_t *row, const sb_display_status_t *s)
{
    switch (region) {
    case R_BATTERY:  paint_battery(row, s); break;
    case R_LINK:     paint_link(row, s); break;
    case R_PROTOCOL: paint_protocol(row, s); break;
    default:         paint_errors(row, s); break;
    }
}

static bool region_changed(int region, const sb_display_status_t *a, const sb_display_status_t *b)
{
    switch (region) {
    case R_BATTERY:
        if (battery_known(a) != battery_known(b)) return true;
        return battery_known(a) && (a->battery_pct != b->battery_pct || a->charging != b->charging);
    case R_LINK:     return a->connected != b->connected;
    case R_PROTOCOL:
        return a->protocol != b->protocol || (a->protocol == SB_BUS_UART && a->uart_src != b->uart_src);
    default:         return a->fpga_errors != b->fpga_errors || mcu_flags(a) != mcu_flags(b);
    }
}

// ------------------------------------------------------------------- output
static bool flush(const row_t *row, sb_display_write_rect_fn write_rect, void *ctx)
{
    _Alignas(4) static uint8_t out[SB_DISPLAY_WIDTH * 2];
    for (int i = 0; i < row->width; ++i) {
        const int x = row->x0 + i;
        const unsigned t = BAYER[row->y & 3][x & 3]; // 0..15
        const rgb12_t p = row->px[i];
        // value/4080 -> levels with an ordered-dither threshold
        unsigned r = ((unsigned)p.r * 31u * 16u + t * 4080u + 2040u) / (4080u * 16u);
        unsigned g = ((unsigned)p.g * 63u * 16u + t * 4080u + 2040u) / (4080u * 16u);
        unsigned b = ((unsigned)p.b * 31u * 16u + t * 4080u + 2040u) / (4080u * 16u);
        if (r > 31u) r = 31u;
        if (g > 63u) g = 63u;
        if (b > 31u) b = 31u;
        const uint16_t v = (uint16_t)((r << 11) | (g << 5) | b);
        out[i * 2] = (uint8_t)(v >> 8);
        out[i * 2 + 1] = (uint8_t)v;
    }
    return write_rect(ctx, row->x0, row->y, row->width, 1, out, (size_t)row->width * 2u);
}

bool sb_display_render(const sb_display_status_t *status, const sb_display_status_t *previous,
                        sb_display_write_rect_fn write_rect, void *ctx)
{
    if (status == NULL || write_rect == NULL) return false;
    static rgb12_t pixels[SB_DISPLAY_WIDTH];
    const rgb_t tint = protocol_style(status).color;

    if (previous == NULL || previous->protocol != status->protocol) {
        for (int y = 0; y < SB_DISPLAY_HEIGHT; ++y) {
            row_t row = {y, 0, SB_DISPLAY_WIDTH, pixels, tint};
            fill_background(&row);
            for (int r = 0; r < REGION_COUNT; ++r) {
                if (y >= REGIONS[r].y && y < REGIONS[r].y + REGIONS[r].h) paint_region(r, &row, status);
            }
            if (!flush(&row, write_rect, ctx)) return false;
        }
        return true;
    }

    for (int r = 0; r < REGION_COUNT; ++r) {
        if (!region_changed(r, status, previous)) continue;
        const rect_t *rect = &REGIONS[r];
        for (int y = rect->y; y < rect->y + rect->h; ++y) {
            row_t row = {y, rect->x, rect->w, pixels, tint};
            fill_background(&row);
            paint_region(r, &row, status);
            if (!flush(&row, write_rect, ctx)) return false;
        }
    }
    return true;
}
