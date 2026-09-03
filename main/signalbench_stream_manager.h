#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "signalbench_stream_iface.h"
#include "signalbench_stream_types.h"

void sb_stream_manager_init(const sb_stream_output_t *output);
esp_err_t sb_stream_manager_select(sb_bus_type_t type);
esp_err_t sb_stream_manager_select_by_name(const char *name);
sb_bus_type_t sb_stream_manager_get_active(void);
const char *sb_stream_manager_get_active_name(void);
const char *sb_stream_manager_get_active_variable_name(void);
void sb_stream_manager_set_enable(bool enable);
void sb_stream_manager_send_mode_to_fpga(sb_bus_type_t type);
