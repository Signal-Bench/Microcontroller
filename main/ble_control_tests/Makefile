# Host unit test for the BLE control protocol (main/signalbench_ble_control_proto.c).
# Spec of record: docs/BLE_CONTROL_PROTOCOL.md. Run: make -C main/ble_control_tests
CC = gcc
CFLAGS = -std=c11 -Wall -Wextra -Wshadow -Werror -g -fsanitize=address,undefined
TARGET = test_ble_control

.PHONY: test
test: $(TARGET)
	./$(TARGET)

$(TARGET): test_ble_control.c ../signalbench_ble_control_proto.c ../signalbench_ble_control_proto.h ../signalbench_wire_format.h
	$(CC) $(CFLAGS) -I.. test_ble_control.c ../signalbench_ble_control_proto.c -o $(TARGET)
