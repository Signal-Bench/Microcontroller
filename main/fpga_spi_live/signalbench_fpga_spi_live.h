#pragma once

#include <stdbool.h>

#include "esp_err.h"

#include "signalbench_battery_frame.h"

#include "signalbench_stream_iface.h"
#include "signalbench_stream_types.h"

esp_err_t sb_fpga_spi_live_init_bus(void);
// Compatibility API: raw streaming has no mode command and returns NOT_SUPPORTED.
esp_err_t sb_fpga_spi_live_send_mode(sb_bus_type_t type);
const sb_stream_driver_t *sb_fpga_spi_live_stream_driver(void);

// Link-health counters for TLV 0xB2 (CONTRACT.md 7.2), cumulative since boot:
// fills spi_transactions, link_frames_ok, link_errors, fpga_records_dropped and,
// in ble_failures_or_drops, the records discarded on the ESP side (no BLE
// subscriber). ble_frames_sent is left SB_LINK_STATS_NA for the BLE layer to fill.
// Thread-safe (copy of a snapshot the SPI task publishes every loop iteration).
// Returns false (and *out holds zeros) before the SPI task has published once.
bool sb_fpga_spi_live_get_link_stats(sb_link_stats_t *out);
