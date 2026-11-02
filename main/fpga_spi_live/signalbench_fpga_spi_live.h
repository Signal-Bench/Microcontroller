#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "signalbench_wire_format.h"

#include "signalbench_stream_iface.h"
#include "signalbench_stream_types.h"

esp_err_t sb_fpga_spi_live_init_bus(void);
const sb_stream_driver_t *sb_fpga_spi_live_stream_driver(void);

// Thread-safe FPGA/link and MCU stream error snapshot, published each SPI loop.
// Cumulative since boot, except MCU 04 (records discarded since the BLE stream
// last became deliverable); false before the first snapshot. FPGA 0x08 includes
// "config block unconfirmed after 10 tries".
bool sb_fpga_spi_live_get_error_indicators(uint8_t *fpga_errors, uint8_t *mcu_errors);

// ---- Protocol v3 config block (docs/PROTOCOL_V3_CONTRACT.md section 3) ----
// All of these may be called from any task; the SPI task sends the 0xC3 block and
// tracks the FPGA's echo.

// Request probe_mode 0..3. Returns at once (no wait for the echo); ESP_ERR_INVALID_ARG
// for an invalid mode.
esp_err_t sb_fpga_spi_live_request_probe_mode(uint8_t probe_mode);

// Set UART channel 0..3 to `baud` and block until the FPGA echoes the new config.
// ESP_ERR_INVALID_ARG: channel or divisor round(12e6 / baud) outside 16..65535;
// ESP_ERR_TIMEOUT: no matching echo within timeout_ms; ESP_ERR_INVALID_STATE: the
// SPI task is not running.
esp_err_t sb_fpga_spi_live_set_uart_baud(uint8_t channel, uint32_t baud, uint32_t timeout_ms);

// Set spi_cfg (bit0 CPHA, bit1 CPOL, bit2 LSB-first) and block until echoed. Errors as
// for sb_fpga_spi_live_set_uart_baud.
esp_err_t sb_fpga_spi_live_set_spi_cfg(uint8_t spi_cfg, uint32_t timeout_ms);

// Live configured baud of a channel (the config the FPGA last confirmed; the FPGA reset
// defaults 9600/9600/9600/115200 before the first confirmation). 0 for channel >= 4.
uint32_t sb_fpga_spi_live_get_uart_baud(uint8_t channel);

// Current config generation and the FPGA-confirmed probe_mode (0xFF until confirmed).
void sb_fpga_spi_live_get_cfg_status(uint8_t *gen, uint8_t *probe_mode_confirmed);
