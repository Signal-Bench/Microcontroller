#pragma once

#include "signalbench_stream_frame.h"

#define SB_SPI_FRAME_OVERHEAD (SB_STREAM_FRAME_HDR_LEN + 11u)
#define SB_SPI_FRAME_MAX_DATA_LEN (SB_STREAM_MAX_PAYLOAD - SB_SPI_FRAME_OVERHEAD)
// FPGA samples are forwarded in chunks of at most this many bytes: even, so
// a chunk never splits a 16-bit sample.
#define SB_FPGA_SPI_CHUNK_LEN (SB_SPI_FRAME_MAX_DATA_LEN & ~(size_t)1u)

// A rejected send leaves the sequence unchanged so the same read can be retried.
bool sb_fpga_spi_send_frame(const uint8_t *data, size_t len, uint16_t *sequence,
                            const sb_stream_output_t *output, uint32_t *frames_sent);
