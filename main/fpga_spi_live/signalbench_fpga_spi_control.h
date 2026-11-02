#pragma once

#include <stddef.h>
#include <stdint.h>

#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "signalbench_fpga_cfg.h"

// Send one 14-byte protocol v3 config block (0xC3 ...) as its own CS transaction on the
// link SPI device, serialised with the 0x5C stream reads by the same mutex. MISO is not
// captured (no RX buffer): the block never consumes, acks or advances stream data.
// dma_buf: a DMA-capable buffer of at least SB_CFG_BLOCK_LEN bytes owned by the caller
// (the SPI task's TX buffer between reads), so the driver never allocates a bounce
// buffer at run time. Returns ESP_OK once the transfer completed (not FPGA-confirmed:
// confirmation is the echo in later 0x5C frames).
esp_err_t sb_fpga_spi_send_config(spi_device_handle_t device, SemaphoreHandle_t mutex,
                                  uint8_t *dma_buf, const uint8_t block[SB_CFG_BLOCK_LEN]);
