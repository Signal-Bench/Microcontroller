#pragma once

#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "signalbench_stream_types.h"

// Internal helper: serialize a standalone selector transaction with stream reads.
esp_err_t sb_fpga_spi_send_mode(spi_device_handle_t device, SemaphoreHandle_t mutex,
                               sb_bus_type_t type);
