#include "signalbench_stream_spi.h"

// The SPI stream slot is the live FPGA reader: every protocol arrives as FPGA
// sniffer records over the framed SPI link (protocol v3). The former synthetic
// "Hello World" SPI pattern was removed with the other fake stream drivers.
#include "fpga_spi_live/signalbench_fpga_spi_live.h"

const sb_stream_driver_t *sb_spi_stream_driver(void)
{
    return sb_fpga_spi_live_stream_driver();
}
