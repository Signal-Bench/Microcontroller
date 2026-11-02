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
  filtering, reply buffer reservation, no-protocol masking, and the protocol v3 seq
  counter (stamped after `sb_wire_prepare_notification`, advanced only on `ESP_OK`,
  reset per connection, serialised by a mutex). Control hooks: `control_set_probe_mode`
  (SET_MODE -> probe_mode), `control_set_baud` / `control_set_spi_cfg` (block until the
  FPGA echo, 500 ms), `control_get_baud` (live baud), GET_STATUS cfg fields.
- `main/fpga_spi_live/signalbench_fpga_spi_live.c`: the SPI task. Sends the `0xC3`
  config block when due (`signalbench_fpga_cfg.c` state machine), takes the echo from
  every read frame, and runs the record pipeline (`signalbench_rec_pipeline.c`), which
  consumes non-selected record queues before encoding, so filtering cannot hold up
  read/ACK progress.
- `main/fpga_spi_live/signalbench_fpga_spi_control.c`: the `0xC3` CS transaction
  (14 bytes, TX only, from the task's DMA buffer, under the link SPI mutex).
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
across reconnects. SET_BAUD / SET_SPI_CFG block the worker for up to 500 ms while the
SPI task sends the config block and waits for its echo; other commands queue behind
them (eight entries).

Run `python main/tests/run_control_tests.py` to compile the production worker,
config-block SPI sender, and protocol dispatcher with deterministic host substitutes.
`make -C main/ble_control_tests` runs the dispatcher vectors under ASan/UBSan, and
`make -C main/fpga_spi_live/tests` the record, config-block and notification-vector tests. It also
runs the imported protocol vectors (all opcodes and 65,536 filter combinations).
The runner supports gcc, clang or a portable Zig compiler under build/host_tools.
Run `python -m pytest tools/signalbench-viz/tests -q` with pytest and numpy for
receiver, metadata decoding, CSV round trips, archive and C interoperability tests.
Build for ESP32-H2 with the records overlay:
`idf.py -B build_v3 -D IDF_TARGET=esp32h2 -D SDKCONFIG=$PWD/build_v3/sdkconfig
-D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.can-battery-test.defaults" build`
(the raw configuration no longer exists).

Hardware validation remains necessary for radio delivery, config-block timing and
echo on real gateware, physical FPGA mode changes and board power-off behavior. Source tests/builds do not flash
or power off either device.
