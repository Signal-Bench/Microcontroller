#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "signalbench_stream_iface.h"
#include "signalbench_stream_types.h"

void sb_stream_manager_init(const sb_stream_output_t *output);
esp_err_t sb_stream_manager_select(sb_bus_type_t type);
sb_bus_type_t sb_stream_manager_get_active(void);
const char *sb_stream_manager_get_active_name(void);
esp_err_t sb_stream_manager_set_fpga_protocol(sb_bus_type_t type);
sb_bus_type_t sb_stream_manager_get_fpga_protocol(void);
void sb_stream_manager_set_enable(bool enable);
// Last value given to sb_stream_manager_set_enable() (true at boot). Added for BLE GET_INFO.
bool sb_stream_manager_get_enable(void);
