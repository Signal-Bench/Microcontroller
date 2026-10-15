#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signalbench_stream_iface.h"
#include "signalbench_stream_types.h"
#include "signalbench_wire_format.h"

#define SB_STREAM_MAX_PAYLOAD SB_WIRE_MAX_FRAME_LEN
#define SB_STREAM_FRAME_HDR_LEN SB_WIRE_HEADER_LEN

#define SB_STREAM_FLAG_OVERFLOW (1u << 0)
#define SB_STREAM_FLAG_DROPPED  (1u << 1)

#define SB_TLV_TRANSPORT_TYPE 0x01
#define SB_TLV_OVERFLOW       0x03

#define SB_TLV_I2C_START 0x10
#define SB_TLV_I2C_ADDR  0x11
#define SB_TLV_I2C_DATA  0x12
#define SB_TLV_I2C_STOP  0x14

#define SB_TLV_SPI_CHIP_SELECT 0x20
#define SB_TLV_SPI_MODE        0x21
#define SB_TLV_SPI_DATA        0x22

#define SB_TLV_DIO_CHANNEL_MASK 0x30
#define SB_TLV_DIO_STATE        0x31
#define SB_TLV_DIO_PATTERN      0x32

#define SB_TLV_CAN_ID   0x40
#define SB_TLV_CAN_DLC  0x41
#define SB_TLV_CAN_DATA 0x42

#define SB_TLV_UART_BAUD 0x50
#define SB_TLV_UART_DATA 0x51

typedef struct {
    uint8_t buf[SB_STREAM_MAX_PAYLOAD];
    size_t len;
    size_t tlv_len;
    uint16_t seq;
    uint8_t flags;
    sb_bus_type_t bus_type;
    uint8_t user_tlv_count;
} sb_frame_ctx_t;

void sb_frame_init(sb_frame_ctx_t *frame, sb_bus_type_t bus_type);
void sb_frame_reset(sb_frame_ctx_t *frame);
bool sb_frame_append_tlv(sb_frame_ctx_t *frame, uint8_t type, const uint8_t *value, uint8_t value_len,
                         const sb_stream_output_t *output, uint32_t *frames_sent, const char *tag);
bool sb_frame_send(sb_frame_ctx_t *frame, const sb_stream_output_t *output, uint32_t *frames_sent, const char *tag);
bool sb_frame_output_ready(const sb_stream_output_t *output);
