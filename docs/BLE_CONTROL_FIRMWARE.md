# BLE control implementation

The wire protocol is defined in [BLE_CONTROL_PROTOCOL.md](BLE_CONTROL_PROTOCOL.md).
Its parser/dispatcher and independent protocol vectors are adopted from
[PR #3](https://github.com/Signal-Bench/Microcontroller/pull/3).

- `main/signalbench_ble_control_proto.c/.h`: pure-C validation, command dispatch,
  reply encoding, capabilities, status/baud/power-off formats, and filter helpers.
- `main/signalbench_ble_control.c/.h`: GATT validation, eight-entry copied-write
  queue, worker, connection generation checks, selected mode, latest readable
  reply, and bounded notification retries. Queue/task are allocated once at boot.
- `main/main.c`: GATT table and hardware callbacks, status overlay, actual packet
  filtering, reply buffer reservation, and no-protocol masking.
- `main/fpga_spi_live/signalbench_fpga_spi_live.c`: consumes non-selected record
  queues before encoding, so filtering cannot hold up read/ACK progress.
- `components/signalbench_board/src/sbb_main.c`: PR #3's board-task power-off
  request API; it reuses the button policy and does not interrupt gauge traffic.

Only UUID 0012 accepts command writes. One-byte selectors are parsed as SET_MODE,
not routed through another decoder or reply format. UUID 0011 is capture-only.

The worker serializes command execution. A per-connection generation protects
filter updates/replies and cancels deferred power-off after disconnect. Capture
senders read a locked snapshot of selection; the data header is copied before
masking or adding status so the producer's retry buffer remains intact.
Filtered packets are consumed successfully, rather than returned as congestion.
STREAM_ENABLE is independent of the connection's selected filter and persists
across reconnects. Runtime baud changes remain unsupported by current gateware.

Run `python main/tests/run_control_tests.py` to compile the production worker,
SPI sender, and protocol dispatcher with deterministic host substitutes. It also
runs the imported protocol vectors (all opcodes and 65,536 filter combinations).
The runner supports gcc, clang or a portable Zig compiler under build/host_tools.
Run `python -m pytest tools/signalbench-viz/tests -q` with pytest and numpy for
receiver, metadata decoding, CSV round trips, archive and C interoperability tests.
Build `idf.py build` for ESP32-H2; verify both raw and records configurations.

Hardware validation remains necessary for radio delivery, MOSI timing, physical
FPGA mode changes and board power-off behavior. Source tests/builds do not flash
or power off either device.
