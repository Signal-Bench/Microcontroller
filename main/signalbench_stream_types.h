#pragma once

#include <stdbool.h>

typedef enum {
    SB_BUS_I2C = 0,
    SB_BUS_SPI,
    SB_BUS_DIO,
    SB_BUS_CAN,
    SB_BUS_UART,
    SB_BUS_COUNT
} sb_bus_type_t;

const char *sb_bus_type_to_str(sb_bus_type_t type);
bool sb_bus_type_is_valid(sb_bus_type_t type);
bool sb_bus_type_from_str(const char *name, sb_bus_type_t *type);
