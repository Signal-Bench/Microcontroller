#pragma once

#include <stdbool.h>

typedef enum {
    // Wire values shared by header byte 3, SET_MODE arguments and MOSI selectors.
    SB_BUS_I2C = 0x00,
    SB_BUS_SPI = 0x01,
    SB_BUS_DIO = 0x02,
    SB_BUS_CAN = 0x03,
    SB_BUS_UART = 0x04,
    SB_BUS_COUNT,
    SB_BUS_NONE = 0xFF, // No data type protocol received; never a valid selector.
} sb_bus_type_t;

const char *sb_bus_type_to_str(sb_bus_type_t type);
bool sb_bus_type_is_valid(sb_bus_type_t type);
