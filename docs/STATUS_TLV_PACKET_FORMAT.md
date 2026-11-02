# SignalBench five-byte header and protocol payload

Every BLE capture notification has the same five-byte header. Length remains
**one byte**. CAN and UART retain per-record metadata inside the payload so a
receiver can decode each record. V5 uses one TLV group per FPGA record for
CAN, UART, DIO, I2C and SPI. The FPGA SPI link is link v2 (CRC-16 big-endian,
register read/write in the control block).

```text
[battery %] [FPGA errors] [MCU errors] [protocol] [payload length] [payload...]
```

| Offset | Bytes | Meaning |
| --- | --- | --- |
| 0 | 1 | Battery percent 0-100 decimal; `FF` means unavailable |
| 1 | 1 | FPGA/link error flags |
| 2 | 1 | MCU error flags; whole-byte `FF` means no protocol received |
| 3 | 1 | `00` I2C, `01` SPI, `02` DIO, `03` CAN, `04` UART; initial `FF` unknown |
| 4 | 1 | Number of payload bytes following the header, 0-239 (`00`-`EF`) |
| 5+ | Length | Protocol payload, including any per-record TLV metadata |

Byte 4 must equal notification length minus five. It counts **all payload bytes**,
including record type/length tags and metadata, not just captured bus data. There
is no magic, version, sequence, wire checksum or inner Transport Type TLV.
One notification is one complete packet, at most 244 bytes and no larger than
ATT MTU minus three. Reject mismatched lengths and invalid battery percentages.
All multibyte metadata values are little-endian; captured data bytes are preserved.

## No-protocol default and selection

On boot and each connection, protocol and MCU error default to `FF`. Length and
payload still carry real input data while subscribed and the normal MTU/buffer
requirements are met. For example, four opaque input bytes at 95%:

```text
5F 00 FF FF 04 DE AD BE EF
```

MCU `FF` means **"no data type protocol received"**, not empty data or all error
bits. Do not choose a CAN/UART decoder when protocol is unknown. Metadata remains
in the payload if it came from a record adapter, but `FF` alone does not identify
the adapter. A header-only heartbeat `[battery] [FPGA errors] FF FF 00` also repeats
once per second while unselected, including at default ATT MTU.

SET_MODE on the single BLE Command characteristic selects a forwarding filter.
After success, only matching source packets are sent and their real protocol
code is retained. Filtered records are consumed without blocking capture/ACK.
A failed command leaves the previous selection unchanged. Disconnect restores
the no-protocol default. In the V5 build, SET_MODE `FF` selects no protocol (FPGA `PROTO_SEL` = `FF`).
The FPGA then decodes nothing. That is different from the initial unknown
header (protocol `FF` and MCU error `FF`) only in that it is an explicit choice.
The FPGA sends only the selected protocol, so the MCU does not filter records.
See [BLE_CONTROL_PROTOCOL.md](BLE_CONTROL_PROTOCOL.md) for commands/replies.

## CAN payload (`03`)

Each record starts at ID tag `40`. Repeat these groups within a packet:

| Tag | Value length | Meaning |
| --- | --- | --- |
| `40` | 4 | CAN ID, 29 bits right-justified, LE32 |
| `41` | 1 | DLC 0-8; classic DLC 9-15 is clamped to eight |
| `42` | DLC | Captured data; omitted for RTR or DLC zero |
| `43` | 2 | FPGA flags and loss status |
| `44` | 4 | Timestamp in microseconds, LE32 (resets when a capture starts) |

FPGA flags in `43` byte 0: bit7 IDE, bit6 RTR, bit5 overload, bit4 ACK OK,
bit3 CRC OK, bits0-2 capture error code. Byte 1: bit0 record dropped, bit1 link
dropped. The RTR bit distinguishes remote frames with nonzero DLC but no data.
An optional `03 02 <dropped-record count LE16>` Overflow TLV precedes groups.
DLC-zero/RTR records retain their ID/DLC/status/timestamp and remain decodable.
Whole record groups stay together when batching packets.

Example, 95%, ID `123`, DLC 8, data `11 22 33 44 55 66 77 88`, ACK/CRC OK,
timestamp `00012345`:

```text
5F 00 00 03 1D 40 04 23 01 00 00 41 01 08 42 08 11 22 33 44 55 66 77 88 43 02 18 00 44 04 45 23 01 00
```

Length `1D` counts all 29 bytes after the five-byte header; total size is 34.

## UART payload (`04`)

Each run starts at line tag `52`. A new group starts when the line changes
(RX/TX), a byte has a framing, break or parity flag (that byte ends the run;
`53` describes the last byte), bytes were lost before the run, or the packet
fills up:

| Tag | Value length | Meaning |
| --- | --- | --- |
| `52` | 1 | Line: `00` RX, `01` TX |
| `50` | 4 | Configured baud, LE32 |
| `54` | 4 | First byte's timestamp in microseconds, LE32 |
| `51` | variable | Data bits 7:0 for this run |
| `55` | ceil(n/8) | Optional. Bit k is data bit 8 of byte k. Present only when any bit is set |
| `53` | 1 | Optional, only when nonzero. Bit0 framing, bit1 break, bit2 prior loss, bit3 parity error |

The optional Overflow TLV is the same as CAN. RX and TX stay in separate groups.
A break carries data `00` plus the break flag on that last byte.

Example, 57%, channel 0, 115200 baud, timestamp 10000 us, ASCII `AT`:

```text
39 00 00 04 13 52 01 00 50 04 00 C2 01 00 54 04 10 27 00 00 51 02 41 54
```

## DIO payload (`02`)

Stream only. Each FPGA record is one 12-byte group. Bit *n* of the levels and
edge bytes is IDC*n*+1. Bit 1 is IDC2 (the PLL pin) and is always 0; the MCU
clears it even if a record sets it.

| Tag | Value length | Meaning |
| --- | --- | --- |
| `30` | 1 | Levels. Starts the group |
| `31` | 1 | Edge mask. Which channels changed. `00` is the starting snapshot |
| `32` | 4 | Timestamp in microseconds, LE32 |

The first record after a start or restart is the snapshot (edge mask 0).

## I2C payload (`00`)

| Tag | Value length | Meaning |
| --- | --- | --- |
| `20` | 1 | `(address << 1) \| R/W` (R/W is bit 0, 1 = read). Starts the group |
| `21` | n | Data bytes. Omitted when n is 0 |
| `22` | 2 | ACK mask, LE16. Bit 8 is the address ACK. Bit k is data byte k (1 = ACK) |
| `23` | 1 | Bit6 repeated START, bit5 STOP, bit4 timeout, bit3 prior loss, bit2 CONT |
| `24` | 4 | Timestamp at START, microseconds, LE32 |

The FPGA record stores data ACKs the other way (bit 7 = data byte 0 … bit 0 =
data byte 7, bit 8 still the address ACK). The MCU reverses those eight bits
into the mask above. A transaction longer than 8 data bytes arrives as several
groups; later groups set CONT.

## SPI payload (`01`)

| Tag | Value length | Meaning |
| --- | --- | --- |
| `60` | n | MOSI bytes. Always present and starts the group. n may be 0 |
| `61` | n | MISO bytes, same count |
| `62` | 1 | Bit7 CS ended, bit6 CONT, bit3 prior loss |
| `63` | 4 | Timestamp at CS assert, microseconds, LE32 |

## Unknown protocol

`FF`: opaque payload, or a header-only heartbeat. Preserve it; do not decode TLVs.

Standalone battery/link-statistics test packets are retired; production battery
and errors travel in the common header. Board monitoring/power control continue.

## Error indicators

The FPGA error byte is a bitmask. The MCU error byte is a bitmask except for the
special whole-byte code `FF` described above. For bitmasks, `00` means no indicated
errors and multiple errors are combined with bitwise OR. These are MCU-observed
FPGA/link errors, not a new FPGA register or a change to the SPI frame header.

| FPGA mask | Meaning |
| --- | --- |
| `01` | Bad link frame: sync, length or CRC |
| `02` | RATE_ERR: the SPI or I2C bus is faster than the rate set in the app |
| `04` | BUS_STUCK: a line held low for at least 10 ms |
| `08` | Bad control block or rejected acknowledgement |
| `10` | FPGA dropped samples/records, or a record reports prior loss |
| `20` | Link resynchronization or unexplained stream discontinuity |
| `40` | Capture error in this packet: CAN error, UART framing, break or parity |
| `80` | FPGA/link status unavailable (no good frame yet, or eight failed frames in a row) |

`01`, `08` and `20` stay set once seen since boot. `02`, `04` and `40` follow
the latest frame's capture status, as does `10` when it comes from
STATUS.DROPPED; `10` is also set when the FPGA drop count is nonzero.
RESTARTED is not reported: the app caused the restart.

| MCU/app mask | Meaning |
| --- | --- |
| `01` | ESP SPI-driver error |
| `02` | Record-parser resynchronization or record queue error |
| `04` | Records discarded by the ESP since this subscriber's stream became deliverable |
| `08` | BLE notification API failure |
| `10` | Battery gauge invalid/unavailable |
| `20` | Board-expander status unavailable or charger fault |
| `40` | This packet reports overflow or dropped data (including CAN/UART/DIO) |
| `80` | Reserved; currently zero |

These bit assignments integrate the supplied `message.txt` error tables. Its
six-byte envelope is superseded by the five-byte layout above.

MCU whole-byte error `FF`: **no data type protocol received**. Check this value
before decoding individual MCU bits.

FPGA link and MCU stream bits reflect nonzero cumulative counters since MCU boot
(the capture task is created once), so they can remain set after recovery.
Exception: MCU `04` counts only records discarded after the stream last became
deliverable (connected, data notifications enabled, MTU large enough for one
record). The ESP discards records only while no subscriber can receive them, so
the capture that runs from power-on until the app subscribes no longer sets `04`
for the whole session; the cumulative count stays in the console `REC` line
(`no_client`). BLE API failure history lasts until MCU reboot. Capture
errors and MCU packet-loss flags describe the packet; gauge/board validity
and charger fault describe the latest board snapshot. A shared send step adds
that snapshot to every transport while preserving packet-specific error bits.

The MCU cannot report errors occurring inside the receiving phone application
without an application feedback channel. The third byte currently describes
microcontroller/firmware errors observable on the PCB.

## Capacity and receiver compatibility

The header is still five bytes and payload capacity is 239 bytes. SPI uses even
chunks up to 238 sample bytes (243 total, ATT MTU >= 246). Eight DLC-8 CAN groups
fit in 237 bytes, or 241 with Overflow. A UART run without status can contain 222
data bytes plus 17 bytes of record metadata (244 total, ATT MTU >= 247).

The visualizer decodes CAN/UART records into their views and `can.csv`/`uart.csv`.
It also logs each complete current payload to `values.csv`, including unknown
protocol data and empty heartbeats. Those rows retain protocol, packet index and
header status, so CSV replay restores each packet exactly and avoids duplicating
its decoded metadata rows. The local packet index is not a wire sequence number.

Archived SB v1/v2 captures keep their original decoders. Automatic replay rejects
ambiguous packets valid as both old and current formats; use `--packet-format
legacy` for unlabelled archives or `--packet-format status` for current packets.
New captures label their format outside the wire bytes. Earlier values-only CAN
and UART captures need their matching old decoder: record metadata cannot be
reconstructed after it has been discarded.
