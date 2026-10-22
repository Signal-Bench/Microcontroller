#include "signalbench_fpga_spi_control.h"

esp_err_t sb_fpga_spi_send_mode(spi_device_handle_t device, SemaphoreHandle_t mutex,
                               sb_bus_type_t type)
{
    if (!sb_bus_type_is_valid(type)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (device == NULL || mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    const TickType_t timeout = (100u + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS;
    if (xSemaphoreTake(mutex, timeout) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    // CS low, eight clocks, CS high. DMA is enabled for long capture reads;
    // inline TX storage handles this short transfer without a DMA RX buffer.
    spi_transaction_t transaction = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 8,
        .tx_data = {(uint8_t)type},
    };
    const esp_err_t err = spi_device_transmit(device, &transaction);
    xSemaphoreGive(mutex);
    return err;
}
