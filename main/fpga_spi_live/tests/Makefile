CC = gcc
CFLAGS = -std=c11 -Wall -Wextra -Werror -g -fsanitize=address,undefined
TARGET = ../../../build/test_spi_frame

.PHONY: test
test: $(TARGET)
	$(TARGET)

$(TARGET): test_spi_frame.c ../signalbench_fpga_spi_frame.c ../signalbench_fpga_spi_frame.h ../../signalbench_stream_frame.c ../../signalbench_stream_frame.h ../../signalbench_stream_iface.h ../../signalbench_stream_types.h stubs/esp_log.h stubs/sdkconfig.h
	mkdir -p ../../../build
	$(CC) $(CFLAGS) -I.. -I../.. -Istubs test_spi_frame.c ../signalbench_fpga_spi_frame.c ../../signalbench_stream_frame.c -o $(TARGET)
