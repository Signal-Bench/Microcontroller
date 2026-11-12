#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#include "signalbench_wire_format.h"
#include "signalbench_ble_control_proto.h"

#include "signalbench_stream_iface.h"
#include "signalbench_stream_types.h"

// V5 FPGA link (link v2, notes/V5_FPGA_SPEC.md): one SPI task runs the link
// engine (signalbench_v5_engine.h): register control, capture state, record
// parsing, BLE packets.
esp_err_t sb_fpga_spi_live_init_bus(void);
const sb_stream_driver_t *sb_fpga_spi_live_stream_driver(void);

// Thread-safe FPGA/link and MCU stream error snapshot, published each SPI loop.
// FPGA byte: merged V5 bits (sb_v5_engine_status). MCU byte: 01 SPI errors,
// 02 record alignment lost, 04 records discarded since the BLE stream last
// became deliverable. false before the first snapshot.
bool sb_fpga_spi_live_get_error_indicators(uint8_t *fpga_errors, uint8_t *mcu_errors);

// Execute a BLE FPGA command (02-05, 08-0E) through the register controller and
// wait for it (control task; up to 1 s, then FAILED). data (>= 12 bytes) gets
// the reply data of GET_BAUD / GET_SETTING / GET_CAPTURE_STATUS.
sb_ctl_status_t sb_fpga_spi_live_command(const sb_ctl_cmd_t *cmd, uint8_t *data, size_t *data_len);

// What the app asked for (survives BLE reconnects): protocol (SB_BUS_NONE if
// none), STREAM_ENABLE, UART baud, UART source (SB_USRC_*: 0 RS-232, 1 RS-485, 2 TTL probes).
uint8_t sb_fpga_spi_live_protocol(void);
bool sb_fpga_spi_live_stream_enabled(void);
uint32_t sb_fpga_spi_live_uart_baud(void);
uint8_t sb_fpga_spi_live_uart_src(void);
