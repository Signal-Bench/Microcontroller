#include "signalbench_fpga_spi_frame.h"

bool sb_fpga_spi_send_frame(const uint8_t *data, size_t len, uint16_t *sequence,
                            const sb_stream_output_t *output, uint32_t *frames_sent)
{
    sb_frame_ctx_t frame;

    if (data == NULL || len == 0 || len > SB_SPI_FRAME_MAX_DATA_LEN || sequence == NULL) {
        return false;
    }

    sb_frame_init(&frame, SB_BUS_SPI);
    frame.seq = *sequence;
    if (!sb_frame_append_values(&frame, data, len,
                             output, frames_sent, "SB_FPGA_SPI") ||
        !sb_frame_send(&frame, output, frames_sent, "SB_FPGA_SPI")) {
        return false;
    }

    *sequence = frame.seq;
    return true;
}
