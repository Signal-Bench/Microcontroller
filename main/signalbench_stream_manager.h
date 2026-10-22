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
// Last successfully transmitted request; the FPGA does not confirm its mode.
sb_bus_type_t sb_stream_manager_get_fpga_protocol(void);
void sb_stream_manager_set_enable(bool enable);
bool sb_stream_manager_get_enable(void);
