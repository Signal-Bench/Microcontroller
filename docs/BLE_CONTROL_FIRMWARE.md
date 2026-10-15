# BLE control channel: firmware notes

For Jason and kahzmic. Written 2026-10-15. The protocol itself is
[BLE_CONTROL_PROTOCOL.md](BLE_CONTROL_PROTOCOL.md); this page is how the firmware does it.

The data stream is unchanged. No data packet byte changed. Everything is additive.

## Files

| File | Change |
|---|---|
| `main/signalbench_ble_control_proto.{c,h}` | **New.** Pure C, no ESP-IDF includes. Parses a write, validates it, runs it through a table of board functions (`sb_ctl_platform_t`), encodes the reply. Also the SET_MODE filter test. |
| `main/signalbench_ble_control.{c,h}` | **New.** ESP-IDF glue: command queue, `ble_ctl_task`, the board functions, the filter state, the SET_BAUD hook. |
| `main/ble_control_tests/{Makefile,test_ble_control.c,.gitignore}` | **New.** Host unit test for the proto module. |
| `main/main.c` | Additions only (no line removed). See "main.c touch points". |
| `main/CMakeLists.txt` | Two new SRCS. |
| `main/fpga_spi_live/signalbench_fpga_spi_live.c` | One include and one commented block in `rec_send_queued()`: filtered record kinds are discarded before encoding (see SET_MODE). |
| `main/signalbench_stream_i2c.c` | `sb_i2c_stream_start()` recreates whichever of its two tasks is missing (runtime SET_MODE in the raw build). |
| `main/signalbench_stream_manager.{c,h}` | Added `sb_stream_manager_get_enable()` (GET_INFO needs it). Nothing else touched. |
| `components/signalbench_board/include/sbb.h` | Added `sbb_request_power_off()`, `sbb_power_off_pending()`, `sbb_poweroff_outcome_t`. |
| `components/signalbench_board/src/sbb_main.c` | Remote power-off. The RUN-mode tap code moved into `short_press_poweroff()`, which the button and the remote request now share. `do_poweroff()` is no longer inside `#if CONFIG_SBB_POWEROFF_ON_SHORT_PRESS`. |
| `components/signalbench_board/README.md` | New console line `SBB EVT BTN REMOTE_OFF` and a Behaviour bullet. Existing contract lines unchanged. |
| `TRANSPORT_DECODING_REFERENCE.md` | One line pointing to the protocol doc. |

## main.c touch points

1. `#include "signalbench_ble_control.h"`.
2. Two UUIDs: `BENCHTOP_CMD_CHAR_UUID` (byte 12 = `0x12`) and `BENCHTOP_REPLY_CHAR_UUID` (`0x13`).
3. Five new indices **after** `IDX_CHAR_CFG`: `IDX_CMD_DECL`, `IDX_CMD_VAL`, `IDX_REPLY_DECL`,
   `IDX_REPLY_VAL`, `IDX_REPLY_CFG`. The data characteristic keeps its handles. `IDX_NB` is now 9;
   the `num_handle != IDX_NB` check in `ESP_GATTS_CREAT_ATTR_TAB_EVT` still holds.
4. `reply_notify_enabled` (the 0x0013 CCCD), separate from the data `notify_enabled`.
5. Attribute table entries: Command decl (Write | Write Without Response), Command value
   (`ESP_GATT_PERM_WRITE`, max 20), Reply decl (Read | Notify), Reply value (`PERM_READ`, max 20),
   Reply CCCD. All `ESP_GATT_AUTO_RSP`.
6. `sb_ble_send_data_stream()`: one filter check after the ready/congested check. A filtered
   packet returns **true** so the producer counts it as delivered and moves on. Returning false
   would make the FPGA records path retry the same packet forever. In the records build this is
   only a backstop: the records path filters before encoding (see SET_MODE below).
7. Two hooks for the control module: `sb_ble_control_wire_status()` (wraps the existing
   `sb_current_wire_status()`) and `sb_ble_send_control_reply()` (stores the reply as the 0x0013
   value, then notifies it if 0x0013 is subscribed). The reply path has **no**
   sendable-packets gate: in the records build the priority-5 FPGA task takes every freed
   L2CAP slot first, so a priority-2 sender waiting for one could starve (POWER_OFF ack lost).
   Only one reply of at most 14 bytes is ever in flight.
8. End of `app_main_original_backup()`: `sb_ble_control_init()`, after the stream manager and
   the power hooks.
9. `ESP_GATTS_CONNECT_EVT`: clear `reply_notify_enabled`, call `sb_ble_control_on_connect()`
   (filter back to 0xFF).
10. `ESP_GATTS_WRITE_EVT`: two `else if` branches after the data CCCD: a write to 0x0012 goes to
    `sb_ble_control_on_write()`; a 2-byte write to the Reply CCCD sets `reply_notify_enabled`.
    Prepared (long) writes to 0x0012 are ignored. Writes over 20 bytes are refused by the BLE
    stack (attribute max length), so the firmware never sees them and sends no BAD_LENGTH.
11. `ESP_GATTS_DISCONNECT_EVT`: clear `reply_notify_enabled`, call `sb_ble_control_on_disconnect()`.

## Threading

* The GATTS callback runs in the Bluedroid BT task. `sb_ble_control_on_write()` copies the bytes
  into a 4-deep static FreeRTOS queue with zero timeout and returns. It never blocks. If the queue
  is full the write is dropped and logged; the phone's 2 s timeout covers it.
* `ble_ctl_task` (static, 3072-byte stack, priority 2: same as `sbb_task`, below the stream tasks)
  takes one command at a time, in order. It calls `sb_ctl_dispatch()` and sends the reply with
  `esp_ble_gatts_send_indicate(..., need_confirm=false)` on the 0x0013 value handle. Only a
  refusal by the stack (`ESP_ERR_NO_MEM` from the hook) is retried, 10 times, 20 ms apart. If
  0x0013 is not subscribed the command still runs and no reply is sent.
* A connection counter is bumped on every connect and disconnect. A queued write from an older
  connection is dropped, not run. It is checked again after the command runs (no reply goes to
  a new link) and around the filter store (a SET_MODE from an old link cannot overwrite the
  new link's 0xFF).
* The filter is one atomic byte. The BLE send path (any stream task) only reads it.
* No heap is used. Queue storage (4 x 28 B), task stack and TCB are in `.bss` (3628 bytes in total).

## SET_MODE, per build

**Sniffer-records build** (`CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS`, `sdkconfig.can-battery-test.defaults`):
the FPGA SPI driver is the only real source. It decodes CAN, UART and DIO records from the
FPGA. The CAN/UART/DIO slots in the stream manager are simulated generators. So
`sb_stream_manager_select()` would stop the live sniffer and start fake data. SET_MODE is
therefore **only a forwarding filter**: `sb_ble_send_data_stream()` drops data packets whose
transport is not the filter value. This happens in two places:
* `rec_send_queued()` in `fpga_spi_live/signalbench_fpga_spi_live.c` (one commented block, the
  only change to that file): before a CAN/UART/DIO frame is encoded, if its transport is
  filtered, those queued records are discarded (and so acked to the FPGA) and the frame is
  never built. That way a filtered frame cannot consume the Overflow TLV report or clear the
  `link_dropped` flags that the forwarded transport still has to carry.
* `sb_ble_send_data_stream()` (byte 5, the value of TLV `01 01 xx`) as a backstop, for a
  frame that was already encoded when the filter changed.
* `0xFF` = everything. This is the value at boot and after every new connection.
* `2` DIO, `3` CAN, `4` UART: OK.
* `0` I2C, `1` SPI: NOT_SUPPORTED (no such sniffer in this gateware). The filter does not change.
* Frames whose transport is not a data transport (System `0x10`) are never filtered.
* Filtered packets are acked to the FPGA and thrown away. They are not buffered for later. An
  Overflow TLV is not consumed by them: it rides the next forwarded CAN/UART frame. (Only a
  frame caught by the send-path backstop, i.e. one encoded just before the filter changed, can
  still take an Overflow report with it.)

**Raw build** (default `sdkconfig.defaults`): SET_MODE calls `sb_stream_manager_select()`. `0xFF`
is BAD_ARGUMENT. GET_INFO `mode` is `sb_stream_manager_get_active()`.
* Every switch stops the old driver's task(s), which delete themselves, and starts the new one
  with `xTaskCreate` (heap). This was only ever done once at boot before; switching at run time
  means task create/delete churn on the heap. Known limitation.
* `sb_i2c_stream_start()` (`signalbench_stream_i2c.c`) used to return early if *either* of its
  two task handles was still set, so I2C → other → I2C before both tasks had exited left the
  simulator half-started. It now recreates whichever task is missing.
* A driver `start()` returns `void`, so a failed `xTaskCreate` is logged but SET_MODE still
  answers OK. Reporting FAILED would need a return value in `sb_stream_driver_t` (all six
  drivers).

## SET_BAUD

The firmware validates channel 0..3 and baud 300..1000000 (else BAD_ARGUMENT), then calls
`sb_fpga_uart_set_baud_hook()` in `main/signalbench_ble_control.c`. Today it always returns
`ESP_ERR_NOT_SUPPORTED`, so the reply is NOT_SUPPORTED and GET_INFO capability bit2 is 0.

What the FPGA side needs before it can work:
1. A baud divisor per UART sniffer channel that can be loaded at run time. Today `UART0..3_BAUD`
   are gateware build parameters.
2. A field in the ESP → FPGA control block of the framed SPI link to carry channel + divisor, and
   a way to see that it took effect (an echo in the FPGA → ESP header is enough).

Then the ESP side: send that field from the hook, wait for the echo, update the baud used for
TLV 0x50 and the run-break rule in `signalbench_fpga_spi_live.c` (today `s_uart_baud` from
Kconfig), return `ESP_OK`, and set `SB_BLE_CTL_BAUD_RUNTIME_SUPPORTED` to 1.

GET_BAUD returns the Kconfig `CONFIG_SIGNALBENCH_FPGA_UART0..3_BAUD` value in the records build
and NOT_SUPPORTED in the raw build.

## POWER_OFF

1. `ble_ctl_task` checks `sbb_power_off_pending()` (BUSY if a request is pending or running).
2. It computes the outcome from `sbb_get_snapshot()`: CHGDISP → 2, expander valid and USB
   present → 1, else 0.
3. It sends the reply.
4. Outcome 0 or 1: it waits 300 ms, then calls `sbb_request_power_off()`. Outcome 2: nothing.
5. `sbb_request_power_off()` only sets a flag under the snapshot spinlock. It does not notify
   `sbb_task`, because that notification means "button edge". `sbb_task` checks the flag only
   in its **top-level loop**, never in `service()`: `service()` is also re-entered through
   `sbb_sleep_service()` inside gauge sequences (CONFIG UPDATE, data-memory block writes), and a
   KILL there would leave the gauge in CFGUPDATE. So the request runs within 50 ms, or after a
   running gauge sequence ends. It prints `SBB EVT BTN REMOTE_OFF`.
6. `sbb_task` then runs `short_press_poweroff()`, the same function a button tap in RUN uses:
   * USB known present: `POWEROFF`, ring blinks 3 times, `CHGDISP`, queued presses dropped.
   * Battery: `do_poweroff()`: `POWEROFF`, blink, `kill_power()` (USB absent for 1 s, then KILL).
   This runs whatever `CONFIG_SBB_POWEROFF_ON_SHORT_PRESS` is set to. Blinking and KILL stay on
   `sbb_task`.
7. In CHGDISP the request is a no-op. When the request finishes, the new mode is published in
   the same critical section that clears it, so a POWER_OFF right after answers "already looks off".
8. BUSY: `sbb_power_off_pending()` is true while a remote request is pending or running, and
   also while `sbb_task` is in any other power-off path (button tap, 2 s hold, SOCF shutdown,
   USB-out kill in CHGDISP).

Timing on battery: reply, 300 ms, up to 50 ms (longer during a gauge sequence), 600 ms blink,
1 s USB check, KILL. BLE drops about 2 s after the reply. With USB in, BLE stays connected and
data keeps flowing; only the LEDs go dark (protocol outcome 1).

## Testing

**Host test** (gcc, ASan + UBSan):

```
make -C main/ble_control_tests
```

The binary is built in `main/ble_control_tests/` (gitignored there).

It covers every opcode in both builds, wrong lengths, bad arguments, request_id 0, the legacy
byte, unknown opcodes, the filter, and the exact bytes of protocol section 5.

**Phone, nRF Connect:**
1. Connect to `BenchTop`. If the app cached the old 4-handle table, use "Refresh device cache"
   (Android) or toggle Bluetooth (iOS) so 0x0012/0x0013 appear.
2. On `...0013`, enable notifications.
3. On `...0012`, write hex (Write Request or Write Command):
   * `0101` → `81 01 00 01 ...` (GET_INFO).
   * `0602` → GET_STATUS, 14 bytes.
   * `020303` → `82 03 00` (records build: only CAN packets on 0x0011 now).
   * `0204FF` → `82 04 00` (everything again).
   * `030500` / `030501` → pause / resume the data stream.
   * `040600 00C20100` → `84 06 04` (SET_BAUD not supported).
   * `050703` → `85 07 00 00 C2 01 00` (records build: channel 3 at 115200).
   * `04` (one byte) → `82 00 00` (legacy picker, UART).
   * `07 08 A5` → `87 08 00 0x`, then the board powers off or looks off.
4. A plain Read of 0x0013 returns the last reply.

The console prints `SB_BLE_CTL: cmd 0x.. id .. -> status ..` for each command.

**Build** (both configs, separate build dirs):

```
idf.py -B build_raw -D SDKCONFIG=$PWD/build_raw/sdkconfig build
idf.py -B build_can -D SDKCONFIG=$PWD/build_can/sdkconfig \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.can-battery-test.defaults" build
```

## Known limits

* `sb_stream_manager_select()` has no lock. `ble_ctl_task` is its only runtime caller, but
  `sbb_task` can call `sb_stream_manager_set_enable()` (SOCF shutdown) at the same time. This is
  only a risk in the raw build, and only if SET_MODE lands during an SOCF shutdown.
* STREAM_ENABLE pause is deliberately not undone on disconnect or connect. A paused stream stays
  paused for the next phone until it sends `03 xx 01` (or the board reboots). GET_INFO byte
  `stream_enabled` reports it, so an app should read GET_INFO after connecting.
* In "looks off" (CHGDISP), BLE stays connected and the data stream keeps running, the same as
  after a button tap.
* Firmware build id in GET_INFO is 0 (no numbering scheme yet; `SB_BLE_CTL_FW_BUILD_ID`).
