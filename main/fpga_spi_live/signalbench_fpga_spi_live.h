#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#include "signalbench_wire_format.h"

#include "signalbench_stream_iface.h"
#include "signalbench_stream_types.h"

esp_err_t sb_fpga_spi_live_init_bus(void);
// Send one raw Transport Type byte in a separate CS-low, 8-clock MOSI transfer.
// Serialized with capture reads. ESP_OK means transmitted, not FPGA-confirmed;
// FPGA gateware must decode this transaction (older images ignore MOSI).
esp_err_t sb_fpga_spi_live_send_mode(sb_bus_type_t type);
const sb_stream_driver_t *sb_fpga_spi_live_stream_driver(void);

// Thread-safe FPGA/link and MCU stream error snapshot, published each SPI loop.
// Cumulative since boot, except MCU 04 (records discarded since the BLE stream
// last became deliverable); false before the first snapshot.
bool sb_fpga_spi_live_get_error_indicators(uint8_t *fpga_errors, uint8_t *mcu_errors);
