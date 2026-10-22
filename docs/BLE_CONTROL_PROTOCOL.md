# BLE commands and FPGA protocol selection

The app can send commands while receiving capture notifications over the same
BLE connection. The ESP32 queues commands on a worker task and sends the selected
protocol to the FPGA on MOSI. Capture reads and command transfers share a mutex;
each complete SPI transaction owns CS until it finishes.

## BLE characteristics

Service: `00000010-5f88-1eb5-3d4a-427c9f2bd15a` (device name `BenchTop`).

| Characteristic UUID | Properties | Meaning |
| --- | --- | --- |
| `00000011-5f88-1eb5-3d4a-427c9f2bd15a` | Read, Notify, Write, Write Without Response | Existing capture notifications; also accepts selector writes for apps using the original UUID |
| `00000012-5f88-1eb5-3d4a-427c9f2bd15a` | Write, Write Without Response | Dedicated command input; preferred for new app code |
| `00000013-5f88-1eb5-3d4a-427c9f2bd15a` | Read, Notify | Command result; separate CCCD from capture notifications |

Discover the updated service/characteristics after installing this firmware.
If an OS caches the previous GATT table, refresh its service cache/re-pair the
device as needed. Use UUIDs rather than hardcoded attribute handles.

On boot and each new BLE connection, protocol defaults to `FF` and MCU error
`FF` ("no data type protocol received"). Captured bytes are sent with the real
length and values even while unselected:
`[battery] [FPGA errors] FF FF [length] [captured bytes...]`.
Normal notification subscription, MTU and flow-control requirements still apply.
An additional `[battery] [FPGA errors] FF FF 00` heartbeat repeats once per second
until a valid command's MOSI transfer succeeds. MCU `FF` does not imply empty
values. `FF` is not a valid app selector or MOSI command.

## App writes

Each command is exactly **one raw binary byte**, the same value as the
protocol field in outgoing data (packet byte 3). Byte 4 counts captured value bytes, which begin at byte 5 with no inner
TLV tags or metadata. The old `01 01 <transport>` TLV is no longer sent.
Definitions are in [`signalbench_stream_types.h`](../main/signalbench_stream_types.h).

| Byte | Requested protocol |
| --- | --- |
| `00` | I2C |
| `01` | SPI |
| `02` | DIO |
| `03` | CAN |
| `04` | UART |

For CAN, write the single byte `03`. ASCII `"3"` (`33`), ASCII `"03"` (`30 33`),
the old Transport TLV `01 01 03`, and the CAN payload TLV IDs `40`/`41`/`42` are not commands.

Subscribe to capture notifications on `...0011...` and results on `...0013...`.
Keep those subscriptions active while writing commands to `...0012...` (or the
original `...0011...`). Prefer **Write With Response**, and send the next command
after receiving the previous result. No stop-stream or reconnect is needed.

The BLE callback validates length, offset, and selector, then copies the byte
into an eight-entry FIFO with no blocking wait. A successful ATT write response
means the command was **queued**, not executed. Invalid lengths, out-of-range
selectors, nonzero offsets, and prepared writes are rejected. A full queue returns
ATT `0x80` (no resources). Writes without response have the same validation but
cannot return an ATT error; rejected writes produce no completion notification.

## Command results

The result is exactly two bytes:

```text
[requested protocol] [status]
```

| Status | Meaning |
| --- | --- |
| `00` | The one-byte MOSI transaction finished successfully |
| `01` | FPGA control is unsupported by this firmware configuration |
| `02` | Request failed, such as SPI not initialized, mutex timeout, or driver error |

For example, `03 00` reports that the CAN selector was transmitted. It does
**not** confirm that the FPGA received it or switched modes. SPI has no implicit
command acknowledgement, and the present FPGA read-frame format has no selected-
protocol acknowledgement. A confirmed switch requires an agreed FPGA response.

`FF FF` from a read means no command result exists in this BLE connection yet.
The latest result remains readable if notifications are disabled or delivery
fails. Only the latest result is retained; there is no history or request ID.
Notifications retry with congestion/buffer checks for up to two seconds. Telemetry
reserves one available BLE packet for a pending result, then resumes normal use
of buffers. Result notifications use Notify, without an ATT indication confirmation.

One app owns the link. Disconnecting clears queued commands, subscriptions, and
the selected protocol (back to `FF`);
old-session commands are skipped before execution and old results are discarded.
A command that already started may finish its SPI transfer after disconnect.

## FPGA MOSI contract

The ESP32 is master. MOSI is ESP32 -> FPGA; MISO is FPGA -> ESP32. Use the
configured mode 0, MSB-first bus and existing pins/speed; see
[`fpga_spi_live/README.md`](../main/fpga_spi_live/README.md).

```text
CS:   high -> low                -> high
SCK:         exactly 8 clocks
MOSI:        selector 00..04
MISO:        ignored for this transaction
```

The FPGA should accept a selector only after a CS-framed transaction containing
exactly one complete byte with value `00` through `04`. Apply it on CS rising or
at the decoder's next safe capture boundary. Do not treat bytes in a longer
transaction as selectors: normal capture reads begin with `5C`, contain a ten-byte
ACK/control block with CRC, and have zero padding that must not select I2C.

Selector transactions must not consume/free captured samples or interpret their
dummy MISO output as an acknowledged read. Preserve normal ACK offsets and CRC
behavior for `5C` capture transactions. The ESP32 does not alter its existing
framed read format, parse the selector transfer's MISO byte, or flush capture
buffers when sending a selector.

The unselected value `FF` is a BLE telemetry sentinel only; the ESP32 does not
transmit it to the FPGA as a protocol selector.

**FPGA integration is required.** The FPGA images under `fpga-code-main/` in this
workspace do not implement this selector decoder (the raw stream images ignore
MOSI). This firmware adds the sender; the FPGA developer must add the matching
decoder and protocol multiplexer to the image being programmed.

Selecting a protocol does not activate the ESP32's synthetic demo generators or
blindly relabel arbitrary samples as another protocol. The existing raw build
still wraps received samples as SPI captured values. A records build decodes the existing
CAN/UART/DIO record formats. Agree on any additional FPGA payload formats before
changing the ESP32 data decoder. Disable the fake-counter check when switching
from test-counter samples to real capture records/data.

## Verification

Run `python main/tests/run_control_tests.py` for the actual control code with
deterministic host substitutes for FreeRTOS, BLE, and SPI. Tests cover all five
selector bytes, command copying, deferred execution, queue overflow, invalid
writes, results, retry/timeout, reconnect cancellation, and SPI mutex/driver
failures. The runner documents a portable host compiler option for Windows.
Build the ESP32-H2 firmware with `idf.py build` in the ESP-IDF environment.

On hardware, keep capture notifications running, write raw `03`, and confirm:

1. The logic analyzer shows a separate CS-low, eight-clock MOSI transaction `03`.
2. Framed capture reads still start with `5C`, with normal ACK/CRC behavior.
3. The app receives `03 00` on the result characteristic.
4. The matching FPGA image changes its actual capture source at a safe boundary.

Host tests/builds do not verify electrical timing, radio delivery, or the FPGA's
mode switch. Building source does not flash either device.
