# SignalBench BLE control protocol

Protocol version byte in GET_INFO is **2** on this branch (V5 register commands `08`–`0E`).

This branch uses the command/reply protocol from
[PR #3](https://github.com/Signal-Bench/Microcontroller/pull/3). There is one
command characteristic and one parser/dispatcher. A single-byte selector is a
compatibility form of SET_MODE on that same characteristic, with the same reply
format. The previous two-byte selector result format is retired.

## Characteristics

Device `BenchTop`, service `00000010-5f88-1eb5-3d4a-427c9f2bd15a`:

| UUID | Properties | Use |
| --- | --- | --- |
| `00000011-5f88-1eb5-3d4a-427c9f2bd15a` | Read, Notify | Capture data only; no command writes |
| `00000012-5f88-1eb5-3d4a-427c9f2bd15a` | Write, Write Without Response | The only command input |
| `00000013-5f88-1eb5-3d4a-427c9f2bd15a` | Read, Notify | Latest command reply, with its own CCCD |

Discover the updated GATT service after flashing. Refresh cached services if
necessary; use UUIDs instead of attribute handles.

## Commands and replies

```text
Command: [opcode] [request_id] [arguments...]
Reply:   [opcode | 80] [request_id] [status] [reply data on success...]
```

Request IDs are 1-255, chosen by the app. Writes have at most 20 bytes. Replies are at most 15 bytes (`0D` returns 12 data bytes), so both fit the default ATT MTU. Prepared writes, nonzero offsets,
zero-length writes and writes longer than 20 bytes are rejected at ATT. Ordinary
writes are copied into an eight-entry queue without blocking the BLE callback.
A successful ATT write response means queued, not executed. Queue exhaustion
returns ATT `80` (no resources); Write Without Response cannot return ATT errors.

The worker validates command lengths/arguments and replies with protocol errors.
Unknown single-byte writes are ignored. Protocol commands execute in FIFO order;
wait for the matching reply before sending the next request or reusing its ID.

| Status | Meaning |
| --- | --- |
| `00` | OK |
| `01` | UNKNOWN_COMMAND |
| `02` | BAD_LENGTH |
| `03` | BAD_ARGUMENT |
| `04` | NOT_SUPPORTED |
| `05` | BUSY |
| `06` | FAILED |

| Opcode | Command | Arguments | Success reply data |
| --- | --- | --- | --- |
| `01` | GET_INFO | none | Version, payload mode, capabilities, selected mode, stream enabled, UART channel count, firmware build ID LE16 (8 bytes) |
| `02` | SET_MODE | protocol byte | none |
| `03` | STREAM_ENABLE | `00` pause, `01` resume | none |
| `04` | SET_BAUD | channel, baud LE32 | none. Channel 0–3 is accepted and ignored; one `UART_BAUD` |
| `05` | GET_BAUD | channel 0-3 | baud LE32 read from the FPGA |
| `06` | GET_STATUS | none | Battery percent, voltage LE16, signed current LE16, power state, USB, charging, full, FPGA errors, MCU errors (11 bytes) |
| `07` | POWER_OFF | confirmation `A5` | Outcome: `00` off on battery, `01` looks off on USB, `02` already looks off |
| `08` | SET_SETTING | register, value LE32 | none |
| `09` | GET_SETTING | register | value LE32 |
| `0A` | SET_TRIGGER | `TRIG_LEN`, then 0–4 TRIG bytes | none |
| `0B` | ARM_RECORD | none | none |
| `0C` | STOP | none | none. Same FPGA command as `03 00` |
| `0D` | GET_CAPTURE_STATUS | none | STATUS LE32, REC_BYTES LE32, ERR_CNT LE32 (12 bytes) |
| `0E` | DOWNLOAD | none | none |

GET_INFO is 8 bytes: version (`02`), payload mode (`01` records), capability
bits, selected mode, stream enabled, UART line count (`02` = RX and TX), firmware
build ID LE16. Capability bits: `01` SET_MODE, `02` STREAM_ENABLE, `04` runtime
SET_BAUD, `08` POWER_OFF, `10` GET_STATUS, `20` GET_BAUD, `40` V5 capture ops
`08`–`0E`. The records build sets `04`, `20` and `40`. Unavailable voltage is
`FFFF`, current `7FFF`, battery percent `FF`. Power state is `00` running or `01`
looks off. Firmware build ID is zero when not configured.

POWER_OFF queues the same board-task behavior as a short button press. The reply
is published before a 300 ms delay and the request; a stale BLE session cancels
the deferred action. On USB the board looks off; on battery it can disconnect and
cut its power. Sending the command requires the literal confirmation byte `A5`.
Pause persists across reconnects until resume or reboot.

## V5 register commands

`08` writes one FPGA settings register. The first argument is the register
address, then the value LE32. Accepted addresses: `10` UART_BAUD, `11`
UART_FORMAT, `14` UART_SRC, `20` CAN_BRP (1–255), `30` SPI_MODE (0–15), `34`
SPI_RATE, `40` I2C_RATE. Anything else is `03` BAD_ARGUMENT. Baud is also
checked against the wanted UART interface: RS-232 is 300–250000, RS-485 and
TTL are 300–1500000. `04` SET_BAUD uses that same check. The parse step accepts
300–1500000; the controller applies the interface limit.

`09` reads a register back from the FPGA: `00`, `01`, `03`–`06`, and the
settings registers above.

`0A` writes the trigger. The first argument is the `TRIG_LEN` byte (bits 2:0
length, bit 4 LINE). The next 0–4 bytes are `TRIG`, first byte lowest. CAN:
length at most 1, no LINE bit, and an 11-bit ID must be ≤ `7FF` unless bit 31
(IDE) is set. I2C: length at most 1, address ≤ `7F`. DIO is `04` NOT_SUPPORTED.

`0B` arms a recording. `03` if no protocol is selected, `04` for DIO. Arming
turns streaming off. `03 01` while a setting is over the streaming cutoff
(2 Mbps BLE, 2.8 Mbps link) is `03` BAD_ARGUMENT.

`0C` and `03 00` write CTRL = STOP. STOP while recording leaves the FPGA in
DONE and keeps the recording. STOP while DONE or DOWNLOADING discards it.

`0D` is capture status, separate from `06`. The 12 data bytes are STATUS,
REC_BYTES and ERR_CNT, each LE32. STATUS bits 2:0 are the capture state
(0 IDLE, 1 STREAMING, 2 ARMED, 3 RECORDING, 4 DONE, 5 DOWNLOADING) and bits
15:8 are the active protocol.

`0E` downloads a recording that is in DONE. ARMED, RECORDING or DOWNLOADING
replies `05` BUSY. Any other state replies `06` FAILED. The recording follows
as normal data notifications. A settings change while a recording is waiting
or downloading discards it and leaves the FPGA IDLE; the MCU does not re-arm.

## Selection and filtering

Protocol bytes: `00` I2C, `01` SPI, `02` DIO, `03` CAN, `04` UART.

On boot and a new connection, no selection has been received. Capture packets
keep protocol `FF` and MCU error `FF` ("no data type protocol received"), while
retaining real length and payload bytes. A header-only default heartbeat also
repeats once per second. Unknown-protocol data is opaque to the receiver.

A successful SET_MODE installs a forwarding filter. Only packets whose actual
source protocol matches are sent. Other packets/queued record kinds are consumed
without transmission, retry stalls, or fabricated loss reports. A failed command
retains the previous mode. Filtering happens before the no-protocol header mask
and before notification buffer checks. It never relabels SPI samples as CAN.

In the V5 records build, SET_MODE takes `00`–`04` or `FF`. `FF` writes
`PROTO_SEL` = `FF` and the FPGA decodes nothing. It is not an "all protocols"
mode. The FPGA emits only the selected protocol, so the MCU does not drop
unselected records. I2C, SPI, DIO, CAN and UART are all supported.

In live raw builds, SET_MODE sends the requested selector on MOSI, then filters
BLE by the same selection. The current raw decoder produces SPI packets, so a
CAN/UART selection can produce no data until the FPGA/input decoder actually
supplies that protocol. It does not activate synthetic demo sources. MOSI success
confirms transmission, not an FPGA mode acknowledgement. `FF` is BAD_ARGUMENT in
raw builds. In non-live demo builds, SET_MODE selects the demo driver and applies
the same BLE filter.

The MOSI selector is a separate mode-0, MSB-first, CS-low transaction of exactly
eight clocks with one byte `00`-`04`. Capture reads still begin with `5C` and keep
their existing control block/ACK/CRC. Older FPGA images ignore MOSI: matching FPGA
selector support is still required for a real hardware capture-source switch.

## Compatibility and examples

A one-byte write `00`-`04` on Command maps to SET_MODE, request ID zero. All replies
use the protocol above, including compatibility requests:

```text
SET_MODE CAN, request 8:  write 02 08 03  -> reply 82 08 00
Legacy CAN selector:     write 03        -> reply 82 00 00
Pause, request 9:        write 03 09 00  -> reply 83 09 00
GET_STATUS, request 10:  write 06 0A     -> reply 86 0A 00 <11 bytes>
GET_BAUD ch2, req 11:    write 05 0B 02  -> reply 85 0B 00 <baud LE32>
```

The reply is empty before the first command. The latest result remains readable
when notifications are disabled or fail. Notifications retry with flow control
for at most two seconds; the data sender reserves one available packet while a
reply is pending. Disconnect cancels queued old-session commands, clears replies,
and restores the no-protocol default. A command already executing may finish its
hardware transaction after disconnect, but cannot publish into the new session.

See [STATUS_TLV_PACKET_FORMAT.md](STATUS_TLV_PACKET_FORMAT.md) for data packets and
[BLE_CONTROL_FIRMWARE.md](BLE_CONTROL_FIRMWARE.md) for implementation and tests.
