#pragma once

#include "esp_err.h"

#include "signalbench_stream_iface.h"
#include "signalbench_stream_types.h"

esp_err_t sb_fpga_spi_live_init_bus(void);
// Compatibility API: raw streaming has no mode command and returns NOT_SUPPORTED.
esp_err_t sb_fpga_spi_live_send_mode(sb_bus_type_t type);
const sb_stream_driver_t *sb_fpga_spi_live_stream_driver(void);
