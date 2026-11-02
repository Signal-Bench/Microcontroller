CC = gcc
CFLAGS = -std=c11 -Wall -Wextra -Wshadow -Werror -g -fsanitize=address,undefined
BUILD = ../../../build
LINK_TARGET = $(BUILD)/test_fpga_link
REC_TARGET = $(BUILD)/test_link_records
CFG_TARGET = $(BUILD)/test_fpga_cfg
GEN_TARGET = $(BUILD)/gen_v3_notifications
SBB_INC = ../../../components/signalbench_board/include
WIRE_HDR = ../../signalbench_wire_format.h
REC_SRCS = ../signalbench_link_records.c ../signalbench_seg_encoder.c ../signalbench_rec_pipeline.c
REC_HDRS = ../signalbench_link_records.h ../signalbench_seg_encoder.h ../signalbench_rec_pipeline.h $(WIRE_HDR)

# Record vectors replayed through the parser (test_link_records):
#   - vectors/v3_records_esp.txt: protocol v3 records written from the contract (this repo)
#   - validation/vectors/v3_records.txt: the FPGA end-to-end testbench's records, if present
#   - fpga_bringup/.../frames_vectors_esp.txt: older CAN/UART/counter link payload, if present
V3_FPGA_VECTORS = ../../../../../validation/vectors/v3_records.txt
REC_VECTORS ?= vectors/v3_records_esp.txt $(wildcard $(V3_FPGA_VECTORS)) \
               $(wildcard ../../../../../fpga_bringup/can_frame_link_board/frames_vectors_esp.txt)

# Notification vectors (contract section 6), generated from v3 records by the same
# pipeline the firmware runs. NOTIF_RECORDS defaults to this repo's contract-derived
# records; set NOTIF_RECORDS=$(V3_FPGA_VECTORS) to regenerate from the FPGA testbench.
NOTIF_RECORDS ?= vectors/v3_records_esp.txt
NOTIF_OUT ?= vectors/v3_notifications.txt

.PHONY: test vectors check-vectors
test: $(LINK_TARGET) $(REC_TARGET) $(CFG_TARGET) $(GEN_TARGET)
	$(LINK_TARGET) vectors/fpga_frames.txt
	$(CFG_TARGET)
	$(REC_TARGET) $(REC_VECTORS)
	$(GEN_TARGET) --check $(NOTIF_RECORDS) $(NOTIF_OUT)

# Regenerate the committed notification vectors (then copy to validation/vectors/).
vectors: $(GEN_TARGET)
	$(GEN_TARGET) $(NOTIF_RECORDS) $(NOTIF_OUT)

$(BUILD):
	mkdir -p $(BUILD)

# The framed FPGA link. vectors/fpga_frames.txt comes from `make vectors` in
# fpga-code/spi_frame_stream: real RTL frames this parser must agree with.
$(LINK_TARGET): test_fpga_link.c ../signalbench_fpga_link.c ../signalbench_fpga_link.h vectors/fpga_frames.txt | $(BUILD)
	$(CC) $(CFLAGS) -I.. test_fpga_link.c ../signalbench_fpga_link.c -o $@

# Protocol v3 config block + state machine.
$(CFG_TARGET): test_fpga_cfg.c ../signalbench_fpga_cfg.c ../signalbench_fpga_cfg.h ../signalbench_fpga_link.c ../signalbench_fpga_link.h | $(BUILD)
	$(CC) $(CFLAGS) -I.. test_fpga_cfg.c ../signalbench_fpga_cfg.c ../signalbench_fpga_link.c -o $@

# Records -> notifications (parser, encoders, segment assembly, pipeline, seq), and the
# retired battery frame helper.
$(REC_TARGET): test_link_records.c $(REC_SRCS) $(REC_HDRS) ../../signalbench_battery_frame.c ../../signalbench_battery_frame.h $(SBB_INC)/sbb_report.h | $(BUILD)
	$(CC) $(CFLAGS) -I.. -I../.. -I$(SBB_INC) test_link_records.c $(REC_SRCS) ../../signalbench_battery_frame.c -o $@

$(GEN_TARGET): gen_v3_notifications.c v3_decode.h $(REC_SRCS) $(REC_HDRS) | $(BUILD)
	$(CC) $(CFLAGS) -I.. -I../.. gen_v3_notifications.c $(REC_SRCS) -o $@
