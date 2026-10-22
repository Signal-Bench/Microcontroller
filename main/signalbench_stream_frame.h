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

typedef struct {
    uint8_t buf[SB_STREAM_MAX_PAYLOAD];
    size_t len;
    size_t value_len;
    uint16_t seq;
    uint8_t flags;
    sb_bus_type_t bus_type;
} sb_frame_ctx_t;

void sb_frame_init(sb_frame_ctx_t *frame, sb_bus_type_t bus_type);
void sb_frame_reset(sb_frame_ctx_t *frame);
// Append opaque value bytes after the fixed header. No inner type or length
// bytes are emitted. A value must fit in one packet; callers chunk raw streams.
bool sb_frame_append_values(sb_frame_ctx_t *frame, const uint8_t *value, size_t value_len,
                            const sb_stream_output_t *output, uint32_t *frames_sent, const char *tag);
bool sb_frame_send(sb_frame_ctx_t *frame, const sb_stream_output_t *output, uint32_t *frames_sent, const char *tag);
bool sb_frame_output_ready(const sb_stream_output_t *output);
