#include "signalbench_fpga_spi_control.h"

#include <string.h>

esp_err_t sb_fpga_spi_send_config(spi_device_handle_t device, SemaphoreHandle_t mutex,
                                  uint8_t *dma_buf, const uint8_t block[SB_CFG_BLOCK_LEN])
{
    if (block == NULL || block[0] != SB_CFG_MAGIC) {
        return ESP_ERR_INVALID_ARG;
    }
    if (device == NULL || mutex == NULL || dma_buf == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    const TickType_t timeout = (100u + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS;
    if (xSemaphoreTake(mutex, timeout) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    // CS low, 14 bytes on MOSI, CS high. TX only: rx_buffer NULL, so nothing clocked in
    // is stored. SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL makes a misaligned buffer an error
    // instead of a silent heap bounce buffer (ESP32-H2: address alignment only).
    memcpy(dma_buf, block, SB_CFG_BLOCK_LEN);
    spi_transaction_t transaction = {
        .flags = SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL,
        .length = SB_CFG_BLOCK_LEN * 8u,
        .rxlength = 0,
        .tx_buffer = dma_buf,
        .rx_buffer = NULL,
    };
    const esp_err_t err = spi_device_transmit(device, &transaction);
    xSemaphoreGive(mutex);
    return err;
}
