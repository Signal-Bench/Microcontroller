# Host tests for the V5 MCU FPGA-link code (pure C, no ESP-IDF).
#   make            build + run all tests
#   make vectors    write the BLE notification vectors to $(VECTORS_DIR)
CC ?= gcc
CFLAGS = -std=c11 -Wall -Wextra -Werror -g -fsanitize=address,undefined
B = ../../../build/host_tests
SBB_INC = ../../../components/signalbench_board/include
VECTORS_DIR ?= $(HOME)/Documents/capstone/v5-vectors/mcu

LINK_SRC = ../signalbench_fpga_link.c
REC_SRC = ../signalbench_link_records.c
ENGINE_SRC = $(LINK_SRC) $(REC_SRC) ../signalbench_fpga_ctl.c ../signalbench_v5_engine.c ../../signalbench_ble_control_proto.c fpga_model.c
HDRS = $(wildcard ../*.h) ../../signalbench_wire_format.h ../../signalbench_ble_control_proto.h ../../signalbench_stream_types.h fpga_model.h test_util.h

TESTS = $(B)/test_fpga_link $(B)/test_link_records $(B)/test_v5_engine $(B)/test_battery_frame $(B)/test_spi_frame

.PHONY: test vectors fpga-replay clean
test: $(TESTS)
	@set -e; for t in $(TESTS); do $$t; done

$(B):
	mkdir -p $(B)

$(B)/test_fpga_link: test_fpga_link.c fpga_model.c $(LINK_SRC) $(HDRS) | $(B)
	$(CC) $(CFLAGS) -I.. -I../.. test_fpga_link.c fpga_model.c $(LINK_SRC) -o $@

$(B)/test_link_records: test_link_records.c $(REC_SRC) $(HDRS) | $(B)
	$(CC) $(CFLAGS) -I.. -I../.. test_link_records.c $(REC_SRC) -o $@

$(B)/test_v5_engine: test_v5_engine.c $(ENGINE_SRC) $(HDRS) | $(B)
	$(CC) $(CFLAGS) -I.. -I../.. test_v5_engine.c $(ENGINE_SRC) -o $@

$(B)/gen_v5_vectors: gen_v5_vectors.c $(ENGINE_SRC) $(HDRS) | $(B)
	$(CC) $(CFLAGS) -I.. -I../.. gen_v5_vectors.c $(ENGINE_SRC) -o $@

# Test-only battery/link-statistics frame (CONTRACT.md 2, 7.2).
$(B)/test_battery_frame: test_battery_frame.c ../../signalbench_battery_frame.c ../../signalbench_battery_frame.h $(SBB_INC)/sbb_report.h test_util.h | $(B)
	$(CC) $(CFLAGS) -I.. -I../.. -I$(SBB_INC) test_battery_frame.c ../../signalbench_battery_frame.c -o $@

# Stream frame builder + BLE status header helpers.
$(B)/test_spi_frame: test_spi_frame.c ../signalbench_fpga_spi_frame.c ../../signalbench_stream_frame.c ../../signalbench_wire_format.h stubs/esp_log.h stubs/sdkconfig.h | $(B)
	$(CC) $(CFLAGS) -I.. -I../.. -Istubs test_spi_frame.c ../signalbench_fpga_spi_frame.c ../../signalbench_stream_frame.c -o $@

vectors: $(B)/gen_v5_vectors
	mkdir -p $(VECTORS_DIR)
	$(B)/gen_v5_vectors $(VECTORS_DIR)

$(B)/replay_fpga_vectors: replay_fpga_vectors.c $(LINK_SRC) $(REC_SRC) $(HDRS) | $(B)
	$(CC) $(CFLAGS) -I.. -I../.. replay_fpga_vectors.c $(LINK_SRC) $(REC_SRC) -o $@

# BLE notifications from the FPGA link transfers (v5-vectors/fpga/*.txt).
fpga-replay: $(B)/replay_fpga_vectors
	mkdir -p $(VECTORS_DIR)
	$(B)/replay_fpga_vectors $(HOME)/Documents/capstone/v5-vectors/fpga $(VECTORS_DIR)

clean:
	rm -rf $(B)
