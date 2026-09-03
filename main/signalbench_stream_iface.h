#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef bool (*sb_stream_tx_fn)(const uint8_t *data, size_t len);
typedef bool (*sb_stream_ready_fn)(void);

typedef struct {
    sb_stream_tx_fn tx;
    sb_stream_ready_fn is_ready;
} sb_stream_output_t;

typedef struct {
    void (*start)(const sb_stream_output_t *output);
    void (*stop)(void);
    void (*set_enable)(bool enable);
} sb_stream_driver_t;

