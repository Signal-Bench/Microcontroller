CC = gcc
CFLAGS = -std=c11 -Wall -Wextra -Werror -g -fsanitize=address,undefined
TARGET = ../../../build/test_spi_frame
LINK_TARGET = ../../../build/test_fpga_link

.PHONY: test
test: $(TARGET) $(LINK_TARGET)
	$(TARGET)
	$(LINK_TARGET) vectors/fpga_frames.txt

$(TARGET): test_spi_frame.c ../signalbench_fpga_spi_frame.c ../signalbench_fpga_spi_frame.h ../../signalbench_stream_frame.c ../../signalbench_stream_frame.h ../../signalbench_stream_iface.h ../../signalbench_stream_types.h stubs/esp_log.h stubs/sdkconfig.h
	mkdir -p ../../../build
	$(CC) $(CFLAGS) -I.. -I../.. -Istubs test_spi_frame.c ../signalbench_fpga_spi_frame.c ../../signalbench_stream_frame.c -o $(TARGET)

# The framed FPGA link. vectors/fpga_frames.txt comes from `make vectors` in
# fpga-code/spi_frame_stream: real RTL frames this parser must agree with.
$(LINK_TARGET): test_fpga_link.c ../signalbench_fpga_link.c ../signalbench_fpga_link.h vectors/fpga_frames.txt
	mkdir -p ../../../build
	$(CC) $(CFLAGS) -I.. test_fpga_link.c ../signalbench_fpga_link.c -o $(LINK_TARGET)
