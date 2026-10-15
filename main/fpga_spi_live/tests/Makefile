CC = gcc
CFLAGS = -std=c11 -Wall -Wextra -Werror -g -fsanitize=address,undefined
TARGET = ../../../build/test_spi_frame
LINK_TARGET = ../../../build/test_fpga_link
REC_TARGET = ../../../build/test_link_records
SBB_INC = ../../../components/signalbench_board/include
WIRE_HDR = ../../signalbench_wire_format.h
# FPGA testbench vectors with CAN/UART records, if the FPGA side has produced them.
REC_VECTORS ?= $(wildcard ../../../../../fpga_bringup/can_frame_link_board/frames_vectors_esp.txt)

.PHONY: test
test: $(TARGET) $(LINK_TARGET) $(REC_TARGET)
	$(TARGET)
	$(LINK_TARGET) vectors/fpga_frames.txt
	$(REC_TARGET) $(REC_VECTORS)

$(TARGET): test_spi_frame.c ../signalbench_fpga_spi_frame.c ../signalbench_fpga_spi_frame.h ../../signalbench_stream_frame.c ../../signalbench_stream_frame.h ../../signalbench_stream_iface.h ../../signalbench_stream_types.h $(WIRE_HDR) stubs/esp_log.h stubs/sdkconfig.h
	mkdir -p ../../../build
	$(CC) $(CFLAGS) -I.. -I../.. -Istubs test_spi_frame.c ../signalbench_fpga_spi_frame.c ../../signalbench_stream_frame.c -o $(TARGET)

# The framed FPGA link. vectors/fpga_frames.txt comes from `make vectors` in
# fpga-code/spi_frame_stream: real RTL frames this parser must agree with.
$(LINK_TARGET): test_fpga_link.c ../signalbench_fpga_link.c ../signalbench_fpga_link.h vectors/fpga_frames.txt
	mkdir -p ../../../build
	$(CC) $(CFLAGS) -I.. test_fpga_link.c ../signalbench_fpga_link.c -o $(LINK_TARGET)

# CAN/UART sniffer records -> SB frames, and the battery frame (CONTRACT.md).
$(REC_TARGET): test_link_records.c ../signalbench_link_records.c ../signalbench_link_records.h ../../signalbench_battery_frame.c ../../signalbench_battery_frame.h $(WIRE_HDR) $(SBB_INC)/sbb_report.h
	mkdir -p ../../../build
	$(CC) $(CFLAGS) -I.. -I../.. -I$(SBB_INC) test_link_records.c ../signalbench_link_records.c ../../signalbench_battery_frame.c -o $(REC_TARGET)
