#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signalbench_stream_iface.h"

void sb_i2c_stream_start(const sb_stream_output_t *output);
void sb_i2c_stream_stop(void);
void sb_i2c_stream_set_enable(bool enable);
void sb_i2c_stream_set_period_ms(uint32_t period_ms);
void sb_i2c_stream_set_i2c_addr7(uint8_t addr7);
void sb_i2c_stream_set_data_len(uint8_t len);
size_t sb_i2c_fpga_spi_read_fifo(uint8_t *dst, size_t max_len);
const sb_stream_driver_t *sb_i2c_stream_driver(void);

