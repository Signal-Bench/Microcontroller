# SignalBench BLE control protocol (frame v1, protocol v3 command set)

Protocol v3 changes (docs/PROTOCOL_V3_CONTRACT.md section 5): SET_MODE also sets the
FPGA probe_mode, SET_BAUD is real, GET_BAUD returns the live baud, new opcode `08`
SET_SPI_CFG, GET_STATUS reply grows from 11 to 13 bytes. The frame format is unchanged.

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

Request IDs are 1-255, chosen by the app. Writes have at most 20 bytes and replies
at most 16, so both fit the default ATT MTU. Prepared writes, nonzero offsets,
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
| `04` | SET_BAUD | channel 0-3, baud LE32 | none; OK once the FPGA echo confirms the new config, FAILED after 500 ms |
| `05` | GET_BAUD | channel 0-3 | live configured baud LE32; records builds only |
| `06` | GET_STATUS | none | Battery percent, voltage LE16, signed current LE16, power state, USB, charging, full, FPGA errors, MCU errors, cfg_gen, probe_mode_confirmed (13 bytes) |
| `07` | POWER_OFF | confirmation `A5` | Outcome: `00` off on battery, `01` looks off on USB, `02` already looks off |
| `08` | SET_SPI_CFG | cfg: bit0 CPHA, bit1 CPOL, bit2 LSB-first (other bits 0) | none; OK on echo confirm, FAILED after 500 ms; records builds only |

GET_INFO capability bits: `01` SET_MODE, `02` STREAM_ENABLE, `04` runtime SET_BAUD,
`08` POWER_OFF, `10` GET_STATUS, `20` GET_BAUD, `40` SET_SPI_CFG. This firmware reports
`7F`.

SET_BAUD: BAD_ARGUMENT when the channel is not 0-3 or the divisor round(12 000 000 / baud)
is outside 16..65535 (baud 184 ... about 774 000; 0 is invalid). The firmware writes the
divisor into the config block (`0xC3`, contract section 3) and replies OK when the FPGA
echoes that block's generation, FAILED after 500 ms without it (also when streaming is
paused or the FPGA task is not running: the echo arrives only in stream reads). The live
baud (GET_BAUD, UART TLV `50`) is the requested value of the last confirmed config;
before the first confirmation it is the FPGA reset default 9600/9600/9600/115200.

GET_STATUS bytes 11-12 (protocol v3): `cfg_gen` = generation of the config block the ESP
currently wants applied (1-255, wraps 255 -> 1); `probe_mode_confirmed` = the probe_mode
the FPGA echoed for that generation, `FF` while not confirmed. Receivers must accept both
the 11-byte (older firmware) and 13-byte replies.

Unavailable voltage is
`FFFF`, current `7FFF`, battery percent `FF`. Power state is `00` running or `01`
looks off. Firmware build ID is zero when not configured.

POWER_OFF queues the same board-task behavior as a short button press. The reply
is published before a 300 ms delay and the request; a stale BLE session cancels
the deferred action. On USB the board looks off; on battery it can disconnect and
cut its power. Sending the command requires the literal confirmation byte `A5`.
Pause persists across reconnects until resume or reboot.

## Selection and filtering

Protocol bytes: `00` I2C, `01` SPI, `02` DIO, `03` CAN, `04` UART.

SET_MODE also selects the FPGA probe_mode of the eight probes: SPI -> 2, I2C -> 3,
DIO -> 1 (DIO-8), UART -> 0 (probe UART on PROBE1 + PROBE2 edge counter); CAN and `FF`
(all) leave it unchanged. CAN and the RS-232/RS-485 UARTs are always captured. The reply
does not wait for the FPGA echo (GET_STATUS `probe_mode_confirmed` reports it); the
firmware keeps resending the config block every 100 ms until the echo matches and raises
FPGA error `08` after 10 unconfirmed tries.

On boot and a new connection, no selection has been received. Capture packets
keep their real protocol byte, length and payload, with MCU error `FF` ("no data type
protocol received"). A header-only heartbeat (protocol `FF`, `len` 0) is sent whenever
nothing else went out for about 1 s, selected or not; its MCU error is `FF` only while
nothing is selected.

A successful SET_MODE installs a forwarding filter. Only packets whose actual
source protocol matches are sent. Other packets/queued record kinds are consumed
without transmission, retry stalls, or fabricated loss reports. A failed command
retains the previous mode. Filtering happens before the no-protocol header mask
and before notification buffer checks. It never relabels SPI samples as CAN.

This firmware is the sniffer-records build: all five protocols are supported and
SET_MODE `FF` explicitly selects ALL. ALL emits each packet's actual protocol; it is
distinct internally from the initial no-protocol state. The ESP forwarding filter
selects what reaches BLE; the probe_mode selects what the probes decode.

The raw-payload and demo (synthetic stream) builds were removed with protocol v3. The
pure dispatcher keeps its raw-build branch (`records_build = false`: SET_MODE selects a
stream source, `FF` is BAD_ARGUMENT, GET_BAUD/SET_SPI_CFG NOT_SUPPORTED), covered by the
host tests only.

The probe_mode, SPI configuration and UART divisors travel in the 14-byte config block
`C3 gen probe_mode spi_cfg div0..div3 crc16`, sent as its own CS transaction (contract
section 3). It replaces the earlier unconfirmed one-byte MOSI selector. Capture reads
still begin with `5C` and keep their control block/ACK/CRC; the FPGA echoes
`{gen, probe_mode}` in MISO bytes 3-4 of every read frame. Pre-v3 gateware returns
`00 00` there, so the config never confirms on it (FPGA error `08` after about 1 s).

## Compatibility and examples

A one-byte write `00`-`04` on Command maps to SET_MODE, request ID zero. All replies
use the protocol above, including compatibility requests:

```text
SET_MODE CAN, request 8:  write 02 08 03  -> reply 82 08 00
Legacy CAN selector:     write 03        -> reply 82 00 00
Pause, request 9:        write 03 09 00  -> reply 83 09 00
GET_STATUS, request 10:  write 06 0A     -> reply 86 0A 00 <13 bytes>
GET_BAUD ch2, req 11:    write 05 0B 02  -> reply 85 0B 00 <baud LE32>
SET_BAUD ch0 115200:     write 04 0C 00 00 C2 01 00 -> reply 84 0C 00 (after the echo)
SET_BAUD ch0 1000000:    write 04 0D 00 40 42 0F 00 -> reply 84 0D 03 (divisor 12)
SET_SPI_CFG mode 3:      write 08 0E 03  -> reply 88 0E 00 (after the echo)
SET_MODE I2C:            write 02 0F 00  -> reply 82 0F 00 (probe_mode 3 requested)
```

The reply is empty before the first command. The latest result remains readable
when notifications are disabled or fail. Notifications retry with flow control
for at most two seconds; the data sender reserves one available packet while a
reply is pending. Disconnect cancels queued old-session commands, clears replies,
and restores the no-protocol default. A command already executing may finish its
hardware transaction after disconnect, but cannot publish into the new session.

See [STATUS_TLV_PACKET_FORMAT.md](STATUS_TLV_PACKET_FORMAT.md) for data packets and
[BLE_CONTROL_FIRMWARE.md](BLE_CONTROL_FIRMWARE.md) for implementation and tests.
