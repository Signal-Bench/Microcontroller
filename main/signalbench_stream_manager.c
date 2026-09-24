#include "signalbench_stream_manager.h"

#include "esp_log.h"
#include "sdkconfig.h"

#ifndef CONFIG_LOG_MAXIMUM_LEVEL
#define CONFIG_LOG_MAXIMUM_LEVEL ESP_LOG_INFO
#endif

#ifndef CONFIG_SIGNALBENCH_SPI_LIVE_FPGA
#define CONFIG_SIGNALBENCH_SPI_LIVE_FPGA 0
#endif

#include "signalbench_stream_can.h"
#include "signalbench_stream_dio.h"
#if CONFIG_SIGNALBENCH_SPI_LIVE_FPGA
#include "fpga_spi_live/signalbench_fpga_spi_live.h"
#endif
#include "signalbench_stream_i2c.h"
#include "signalbench_stream_spi.h"
#include "signalbench_stream_uart.h"

static const char *TAG = "SB_STREAM_MGR";

static const sb_stream_driver_t *s_drivers[SB_BUS_COUNT];
static sb_bus_type_t s_active = SB_BUS_SPI;
static sb_bus_type_t s_fpga_protocol = SB_BUS_SPI;
static bool s_initialized;
static bool s_enabled = true;
static sb_stream_output_t s_output;

const char *sb_bus_type_to_str(sb_bus_type_t type)
{
    switch (type) {
    case SB_BUS_I2C: return "I2C";
    case SB_BUS_SPI: return "SPI";
    case SB_BUS_DIO: return "DIO";
    case SB_BUS_CAN: return "CAN";
    case SB_BUS_UART: return "UART";
    default: return "UNKNOWN";
    }
}

bool sb_bus_type_is_valid(sb_bus_type_t type)
{
    return (type >= SB_BUS_I2C) && (type < SB_BUS_COUNT);
}

void sb_stream_manager_init(const sb_stream_output_t *output)
{
    if (s_initialized) {
        return;
    }

    s_drivers[SB_BUS_I2C] = sb_i2c_stream_driver();
    s_drivers[SB_BUS_SPI] = sb_spi_stream_driver();
    s_drivers[SB_BUS_DIO] = sb_dio_stream_driver();
    s_drivers[SB_BUS_CAN] = sb_can_stream_driver();
    s_drivers[SB_BUS_UART] = sb_uart_stream_driver();

    if (output != NULL) {
        s_output = *output;
    } else {
        s_output.tx = NULL;
        s_output.is_ready = NULL;
    }

    if (s_drivers[s_active] != NULL && s_drivers[s_active]->start != NULL) {
        s_drivers[s_active]->start(&s_output);
    }
    if (s_drivers[s_active] != NULL && s_drivers[s_active]->set_enable != NULL) {
        s_drivers[s_active]->set_enable(s_enabled);
    }
    (void)sb_stream_manager_set_fpga_protocol(s_active);

    s_initialized = true;
    ESP_LOGI(TAG, "initialized, active=%s", sb_bus_type_to_str(s_active));
}

esp_err_t sb_stream_manager_select(sb_bus_type_t type)
{
    if (!sb_bus_type_is_valid(type)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (type == s_active) {
        return ESP_OK;
    }
    if (s_drivers[type] == NULL) {
        return ESP_ERR_NOT_SUPPORTED;
    }

    if (s_drivers[s_active] != NULL && s_drivers[s_active]->stop != NULL) {
        s_drivers[s_active]->stop();
    }

    s_active = type;
    if (s_drivers[s_active] != NULL && s_drivers[s_active]->start != NULL) {
        s_drivers[s_active]->start(&s_output);
    }
    if (s_drivers[s_active] != NULL && s_drivers[s_active]->set_enable != NULL) {
        s_drivers[s_active]->set_enable(s_enabled);
    }

    (void)sb_stream_manager_set_fpga_protocol(type);
    ESP_LOGI(TAG, "active stream selected: %s", sb_bus_type_to_str(type));
    return ESP_OK;
}

sb_bus_type_t sb_stream_manager_get_active(void)
{
    return s_active;
}

const char *sb_stream_manager_get_active_name(void)
{
    return sb_bus_type_to_str(s_active);
}

sb_bus_type_t sb_stream_manager_get_fpga_protocol(void)
{
    return s_fpga_protocol;
}

void sb_stream_manager_set_enable(bool enable)
{
    s_enabled = enable;
    if (!s_initialized) {
        return;
    }
    if (s_drivers[s_active] != NULL && s_drivers[s_active]->set_enable != NULL) {
        s_drivers[s_active]->set_enable(enable);
    }
}

esp_err_t sb_stream_manager_set_fpga_protocol(sb_bus_type_t type)
{
    esp_err_t err;

    if (!sb_bus_type_is_valid(type)) {
        return ESP_ERR_INVALID_ARG;
    }

#if CONFIG_SIGNALBENCH_SPI_LIVE_FPGA
    err = sb_fpga_spi_live_send_mode(type);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "failed to send mode select to FPGA over SPI (mode=%s): %s",
                 sb_bus_type_to_str(type), esp_err_to_name(err));
        return err;
    }
#else
    ESP_LOGI(TAG, "TODO: send mode select to FPGA over control SPI (mode=%s)", sb_bus_type_to_str(type));
    err = ESP_OK;
#endif

    s_fpga_protocol = type;
    ESP_LOGI(TAG, "FPGA protocol command sent: %s", sb_bus_type_to_str(type));
    return err;
}
