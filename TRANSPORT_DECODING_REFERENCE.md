# SignalBench Transport Decoding Reference

This document is the byte-level decoding reference for the app side.

**Current firmware: SignalBench protocol v3** ([contract](docs/PROTOCOL_V3_CONTRACT.md),
details in [STATUS_TLV_PACKET_FORMAT.md](docs/STATUS_TLV_PACKET_FORMAT.md)). Every
notification has a seven-byte header, then TLVs:

`[seq lo] [seq hi] [battery %] [FPGA err] [MCU err] [protocol] [len] | TLVs (len bytes)`

- `seq`: one u16 LE counter for every notification (all protocols and the heartbeat),
  advanced only when the BLE stack accepted the previous notification, reset to 0 on
  each connection. Gap = `(seq - last - 1) & 0xFFFF`; 1..0x7FFF = lost notifications.
- `protocol`: `00` I2C, `01` SPI, `02` DIO, `03` CAN, `04` UART, `FF` none. One protocol
  per notification. `len` = notification length - 7; total <= 244 bytes.
- TLVs are `type, length, value`; skip unknown types, reject TLV overrun or a wrong `len`.
- `03 02 <u16>` Overflow (records lost before framing), first TLV, any protocol.
- CAN `40`-`44` and UART `52 50 54 51 [53]` groups as in sections 7/8 below (UART `50`
  is now the live configured baud). New: I2C segments `14 [10] [11] 12 13` (address,
  data, ACK bitmap, status with start/rstart/stop/timeout/cont/dropped/partial), SPI
  segments `23 20 21 22 [24]` (MOSI/MISO per CS assertion, mode bits, nbits of a
  partial last byte), DIO-8 samples `30 07`, mode-0 PROBE2 counter `31 0A`.
- Error bytes: FPGA `01` sync `02` length `04` CRC `08` control/config unconfirmed
  `10` dropped `20` link other `40` capture `80` unknown; MCU `01` SPI `02` records
  `04` dropped `08` BLE `10` gauge `20` board `40` frame loss, whole-byte `FF` = no
  protocol selected.

Before selection, MCU error is `FF` (captured data is still forwarded with its real
protocol byte). A header-only heartbeat (protocol `FF`, `len` 0) goes out whenever nothing
else was sent for about 1 s, selected or not. Successful SET_MODE
filters what reaches BLE and also selects the FPGA probe_mode (SPI, I2C, DIO-8 or
UART-probe); SET_BAUD and SET_SPI_CFG change the FPGA config at run time. See
[BLE_CONTROL_PROTOCOL.md](docs/BLE_CONTROL_PROTOCOL.md). Golden vectors:
`main/fpga_spi_live/tests/vectors/v3_notifications.txt`.

The five-byte header (no seq) of the previous firmware, and the SB v1/v2 formats
described below, are archive-only. The CAN/UART payload tags in the historical tables
still describe the record groups. **The historical I2C/SPI/DIO tables (sections 4-6)
reuse type codes `10`-`14`, `20`-`24`, `30`-`32` with different meanings: decode v3
notifications only from STATUS_TLV_PACKET_FORMAT.md.**

The header tables and wire examples below describe **version 1 captures**.
They are retained for replay and compatibility. A version 1 frame has:

1. An 8-byte frame header
2. A sequence of TLVs
3. A required `Transport Type` TLV that tells the app which transport payload follows

Definitions come from [main/signalbench_stream_frame.h](C:/Users/Jason/SignalBench/main/signalbench_stream_frame.h), [main/signalbench_stream_frame.c](C:/Users/Jason/SignalBench/main/signalbench_stream_frame.c), and the transport generators in `main/`.

## 1. Frame Layout

Every frame starts with this 8-byte header:

| Offset | Size | Name | Meaning |
| --- | --- | --- | --- |
| 0 | 1 | Magic 0 | Always `0x53` (`'S'`) |
| 1 | 1 | Magic 1 | Always `0x42` (`'B'`) |
| 2 | 1 | Version | Currently `0x01` |
| 3 | 1 | Flags | Bitfield, see below |
| 4 | 1 | Sequence Low | Low byte of frame sequence number |
| 5 | 1 | Sequence High | High byte of frame sequence number |
| 6 | 1 | TLV Length Low | Low byte of total TLV byte count |
| 7 | 1 | TLV Length High | High byte of total TLV byte count |

Header byte 3 (`Flags`) uses these bits:

| Bit | Mask | Meaning |
| --- | --- | --- |
| 0 | `0x01` | Overflow occurred |
| 1 | `0x02` | Data was dropped |

Notes:

- Sequence number is little-endian: `seq = header[4] | (header[5] << 8)`.
- TLV length is little-endian: `tlv_len = header[6] | (header[7] << 8)`.
- The app should verify that the packet contains exactly `8 + tlv_len` bytes.

## 2. TLV Layout

Every TLV uses this structure:

| Offset Within TLV | Size | Name | Meaning |
| --- | --- | --- | --- |
| 0 | 1 | Type | TLV type ID |
| 1 | 1 | Length | Number of bytes in the value field |
| 2 | N | Value | TLV payload bytes |

Decoder loop:

1. Start at byte `8`
2. Read `type`
3. Read `length`
4. Read `length` value bytes
5. Advance by `2 + length`
6. Stop when `tlv_len` bytes have been consumed

## 3. Common TLVs

### `0x01` Transport Type

This TLV is required in every frame.

| Value Byte | Meaning |
| --- | --- |
| 0 | Transport enum |

Transport enum values:

| Value | Transport |
| --- | --- |
| `0x00` | I2C |
| `0x01` | SPI |
| `0x02` | DIO |
| `0x03` | CAN |
| `0x04` | UART |

Example:

```text
01 01 03
^  ^  ^
|  |  +-- CAN
|  +----- Length = 1
+-------- Type = Transport Type
```

### `0x03` Overflow

Present when the firmware reports dropped data. For CAN/UART sniffer frames (section 11)
the value is a count of dropped link **records**; the legacy synthetic generators counted
source bytes.

| Value Byte | Meaning |
| --- | --- |
| 0 | Dropped-count low byte |
| 1 | Dropped-count high byte |

Little-endian decode:

```text
dropped = value[0] | (value[1] << 8)
```

Example:

```text
03 02 2C 01
^  ^  ^  ^
|  |  |  +-- high byte
|  |  +----- low byte
|  +-------- length = 2
+----------- type = Overflow

dropped = 0x012C = 300
```

## 4. I2C TLVs

I2C type IDs:

| Type | Name |
| --- | --- |
| `0x10` | I2C Start |
| `0x11` | I2C Addr |
| `0x12` | I2C Data |
| `0x14` | I2C Stop |

### `0x10` I2C Start

Length is always `0`.

```text
10 00
```

### `0x11` I2C Addr

Length is always `1`.

| Value Byte | Meaning |
| --- | --- |
| 0 | 8-bit address byte currently generated as `(addr7 << 1)` |

Example:

```text
11 01 78
```

This means the firmware emitted the address byte `0x78`.

### `0x12` I2C Data

Length is variable.

| Value Bytes | Meaning |
| --- | --- |
| `0..N-1` | Raw I2C data bytes |

Example:

```text
12 04 AA BB CC DD
```

### `0x14` I2C Stop

Length is always `0`.

```text
14 00
```

### Full I2C Example

```text
53 42 01 00 34 12 0E 00  01 01 00  10 00  11 01 78  12 04 AA BB CC DD  14 00
```

Breakdown:

- `53 42`: magic
- `01`: version
- `00`: flags
- `34 12`: sequence = `0x1234`
- `0E 00`: 14 TLV bytes follow
- `01 01 00`: transport = I2C
- `10 00`: START
- `11 01 78`: address byte
- `12 04 AA BB CC DD`: 4 data bytes
- `14 00`: STOP

## 5. SPI TLVs

SPI type IDs:

| Type | Name |
| --- | --- |
| `0x20` | SPI Chip Select |
| `0x21` | SPI Mode |
| `0x22` | SPI Data |

### `0x20` SPI Chip Select

Length is always `1`.

| Value Byte | Meaning |
| --- | --- |
| 0 | Chip-select index |

Live FPGA bring-up value: `0` (`RT_CSn`).

### `0x21` SPI Mode

Length is always `1`.

| Value Byte | Meaning |
| --- | --- |
| 0 | SPI mode number |

Live FPGA bring-up value: `0`.

### `0x22` SPI Data

Length is variable.

| Value Bytes | Meaning |
| --- | --- |
| `0..N-1` | Raw SPI payload bytes |

In live FPGA mode this is the entire raw SPI read from the FPGA. The FPGA
sends no packet header, count, or ACK and requires no READ/ready/mode command.
The MCU preserves all received bytes, including `0x00`, `0xFF`, `0x2E`, `CR`,
`LF`, and header-like sequences. Idle `FF` is indistinguishable from binary
data without a data-ready signal and is not filtered out.

### Full SPI Example

```text
53 42 01 00 01 00 1B 00  01 01 01  20 01 01  21 01 02  22 10 A5 A8 AB AE B1 B4 B7 BA BD C0 C3 C6 C9 CC CF D2
```

Breakdown:

- Transport = SPI
- Chip select = `1`
- Mode = `2`
- Data length = `16`
- Data bytes = `A5 A8 AB AE B1 B4 B7 BA BD C0 C3 C6 C9 CC CF D2`

For a live FPGA SPI read containing `00 FF 0D 0A`, the complete frame is:

```text
53 42 01 00 00 00 0F 00  01 01 01  20 01 00  21 01 00  22 04 00 FF 0D 0A
```

This frame contains 15 TLV bytes, with chip select and mode both set to `0`.
The four received data bytes are preserved unchanged. Frame size is
`19 + read length`. A default 64-byte raw read produces an 83-byte frame
with the same TLV layout (ATT MTU at least 86).
ASCII views should render the SPI Data TLV value, not binary frame metadata;
never remove literal periods or nonprintable bytes from the protocol itself.

## 6. DIO TLVs

DIO type IDs:

| Type | Name |
| --- | --- |
| `0x30` | DIO Channel Mask |
| `0x31` | DIO State |
| `0x32` | DIO Pattern |

### `0x30` DIO Channel Mask

Length is always `1`.

| Value Byte | Meaning |
| --- | --- |
| 0 | One-hot mask of the selected DIO channel |

### `0x31` DIO State

Length is always `1`.

| Value Byte | Meaning |
| --- | --- |
| 0 | Current sampled/output state byte |

### `0x32` DIO Pattern

Length is always `4`.

| Value Byte | Meaning |
| --- | --- |
| 0 | State byte |
| 1 | Bitwise inverse of state |
| 2 | Frame counter low byte |
| 3 | Frame counter high byte |

Current generator behavior:

- `channel_mask = 1 << (frame_counter % 8)`
- `state = channel_mask` on even frames
- `state = ~channel_mask` on odd frames

### Full DIO Example

```text
53 42 01 00 22 00 0D 00  01 01 02  30 01 04  31 01 04  32 04 04 FB 02 00
```

Breakdown:

- Transport = DIO
- Channel mask = `0x04`
- State = `0x04`
- Pattern bytes:
  - `0x04` state
  - `0xFB` inverted state
  - `0x02 0x00` frame counter = 2

## 7. CAN TLVs

CAN type IDs:

| Type | Name |
| --- | --- |
| `0x40` | CAN ID |
| `0x41` | CAN DLC |
| `0x42` | CAN Data |

### `0x40` CAN ID

Length is always `4`.

| Value Byte | Meaning |
| --- | --- |
| 0 | CAN ID byte 0, least significant |
| 1 | CAN ID byte 1 |
| 2 | CAN ID byte 2 |
| 3 | CAN ID byte 3, most significant |

Decode as little-endian `uint32`.

Current generator:

```text
can_id = 0x500 + (frame_counter & 0x7F)
```

### `0x41` CAN DLC

Length is always `1`.

| Value Byte | Meaning |
| --- | --- |
| 0 | DLC |

Current generator value: `8`.

### `0x42` CAN Data

Length is currently `8`.

| Value Bytes | Meaning |
| --- | --- |
| `0..7` | CAN payload bytes |

Current generated pattern:

```text
value[i] = (frame_counter * 5) + i
```

### Full CAN Example

```text
53 42 01 00 09 00 14 00  01 01 03  40 04 09 05 00 00  41 01 08  42 08 2D 2E 2F 30 31 32 33 34
```

Breakdown:

- Transport = CAN
- CAN ID bytes = `09 05 00 00` => `0x00000509`
- DLC = `8`
- Data = `2D 2E 2F 30 31 32 33 34`

## 8. UART TLVs

UART type IDs:

| Type | Name |
| --- | --- |
| `0x50` | UART Baud |
| `0x51` | UART Data |

### `0x50` UART Baud

Length is always `4`.

| Value Byte | Meaning |
| --- | --- |
| 0 | Baud byte 0, least significant |
| 1 | Baud byte 1 |
| 2 | Baud byte 2 |
| 3 | Baud byte 3, most significant |

Decode as little-endian `uint32`.

Current generator value: `115200`, encoded as:

```text
00 C2 01 00
```

### `0x51` UART Data

Length is variable.

| Value Bytes | Meaning |
| --- | --- |
| `0..N-1` | ASCII UART payload |

Current string pattern:

```text
UART|%06lu|CHK%02lu
```

### Full UART Example

```text
53 42 01 00 07 00 1D 00  01 01 04  50 04 00 C2 01 00  51 14 55 41 52 54 7C 30 30 30 30 30 37 7C 43 48 4B 30 37
```

Breakdown:

- Transport = UART
- Baud = `115200`
- ASCII payload bytes decode to `UART|000007|CHK07`

## 9. Decoder Expectations

Recommended app-side decode flow:

1. Verify at least 8 bytes are present
2. Verify bytes `0` and `1` are `0x53 0x42`
3. Verify byte `2` is a supported version
4. Parse flags, sequence, and TLV length
5. Iterate through TLVs safely
6. Find and parse the `Transport Type` TLV first
7. Decode the remaining TLVs according to the transport type
8. Ignore unknown TLV types so future firmware additions do not break the app

Recommended behavior on unknown data:

- Reject frames with bad magic or truncated TLVs
- Accept unknown TLV types and skip them
- Accept extra TLVs after known ones
- Use the transport TLV as the primary dispatch key

## 10. Quick TLV Table

| Type | Name | Length | Value Meaning |
| --- | --- | --- | --- |
| `0x01` | Transport Type | 1 | Bus enum |
| `0x03` | Overflow | 2 | Dropped records, LE (section 11) |
| `0x10` | I2C Start | 0 | No value |
| `0x11` | I2C Addr | 1 | I2C address byte |
| `0x12` | I2C Data | Var | Raw I2C bytes |
| `0x14` | I2C Stop | 0 | No value |
| `0x20` | SPI Chip Select | 1 | CS index |
| `0x21` | SPI Mode | 1 | SPI mode |
| `0x22` | SPI Data | Var | SPI payload bytes |
| `0x30` | DIO Channel Mask | 1 | Selected channel mask |
| `0x31` | DIO State | 1 | DIO state byte |
| `0x32` | DIO Pattern | 4 | State, inverted state, frame counter LE |
| `0x33` | DIO Edge Counter | 10 | u32 rise LE, u32 ts_us LE, u8 glitch, u8 flags (section 11) |
| `0x40` | CAN ID | 4 | CAN ID, LE |
| `0x41` | CAN DLC | 1 | CAN DLC |
| `0x42` | CAN Data | Var | CAN payload bytes |
| `0x43` | CAN Status | 2 | FPGA flags, drop bits (section 11) |
| `0x44` | CAN Timestamp | 4 | Bit times, LE |
| `0x50` | UART Baud | 4 | Baud, LE |
| `0x51` | UART Data | Var | UART bytes (binary in sniffer runs) |
| `0x52` | UART Channel | 1 | 0 RS-232 RX, 1 RS-232 TX, 2 RS-485, 3 probe P1.9 |
| `0x53` | UART Status | 1 | Framing / break / dropped bits |
| `0x54` | UART Timestamp | 4 | us of the run's first byte, LE |
| `0xB0` | Battery Status | 16 | Transport 0x10, section 11 |
| `0xB2` | Link Stats | 24 | Transport 0x10, six u32 LE, section 11 |

## 11. Sniffer records over BLE (can-battery-test build)

Source of truth: `validation/battery_can_chain/CONTRACT.md` (SignalBench repo).
Built when `CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS=y`. Sequence numbers are
per transport (CAN, UART, DIO and System each count independently). Receivers must
skip unknown TLV types.

### CAN (Transport `0x03`): one or more record groups, each starting with `0x40`

| TLV | Len | Content |
| --- | --- | --- |
| `0x03` Overflow | 2 | after the transport TLV, only when nonzero: link records dropped since the previous SB frame, LE (ceil(dropped link samples / 10)) |
| `0x40` CAN ID | 4 | LE, 29-bit right-justified |
| `0x41` CAN DLC | 1 | 0..8 (wire DLC 9..15 reported as 8) |
| `0x42` CAN Data | dlc | omitted when DLC 0 or RTR |
| `0x43` CAN Status | 2 | byte0 = FPGA flags `{ide, rtr, overload, ack_ok, crc_ok, err[2:0]}`; byte1 bit0 = record dropped, bit1 = link dropped since previous SB frame |
| `0x44` CAN Timestamp | 4 | bit times since FPGA reset, LE |

Example (seq 7, ID 0x123, DLC 8):

```text
53 42 01 00 07 00 20 00  01 01 03  40 04 23 01 00 00  41 01 08
42 08 11 22 33 44 55 66 77 88  43 02 18 00  44 04 45 23 01 00
```

### UART (Transport `0x04`): one or more run groups, each starting with `0x52`

| TLV | Len | Content |
| --- | --- | --- |
| `0x03` Overflow | 2 | as for CAN |
| `0x52` UART Channel | 1 | 0 = RS-232 RX_IN (P1.7), 1 = RS-232 TX_IN (P1.8), 2 = RS-485 (P1.3/P1.4), 3 = probe UART P1.9 (CONTRACT.md 7.1, `CONFIG_SIGNALBENCH_FPGA_UART3_BAUD`, default 115200) |
| `0x50` UART Baud | 4 | LE, per channel (inside the group) |
| `0x54` UART Timestamp | 4 | us since FPGA reset of the run's first byte, LE |
| `0x51` UART Data | n | consecutive bytes of that channel |
| `0x53` UART Status | 1 | only when nonzero: bit0 framing error on last byte, bit1 break (last byte, 0x00), bit2 records dropped before the run |

A run ends on a channel change, a framing error or break, a dropped record,
a start-to-start gap > 11 byte times (idle > 10 byte times), 255 bytes, or a
full packet.

```text
53 42 01 00 05 00 3B 00  01 01 04
52 01 00  50 04 00 C2 01 00  54 04 E8 03 00 00  51 02 48 69
52 01 01  50 04 80 25 00 00  54 04 B0 04 00 00  51 02 4F 4B
52 01 00  50 04 00 C2 01 00  54 04 FC 08 00 00  51 01 21
```

### DIO (Transport `0x02`): P1.10 edge counter, one FPGA counter record every 100 ms

`0x30` DIO Channel Mask = `0x02` (PROBE2), then one or more `0x33` (receivers must
handle repeats). No Overflow TLV: drops are reported by CAN/UART frames and `0xB2`.

| TLV | Len | Content (LE) |
| --- | --- | --- |
| `0x33` DIO Edge Counter | 10 | u32 rise (filtered rising edges since FPGA configuration), u32 ts_us (since configuration), u8 glitch (rejected transitions since the previous record, saturating 255), u8 flags: bit0 level, bit1 record dropped, bit2 link dropped since previous DIO SB frame |

```text
53 42 01 02 09 00 12 00  01 01 02  30 01 02
33 0A E8 03 00 00  00 E1 F5 05  03  03
```

### System (Transport `0x10`): battery status, every 5 s and once before SOCF power-off

| TLV | Len | Content (LE) |
| --- | --- | --- |
| `0xB0` Battery Status | 16 | u32 uptime_ms, u16 vbat_mV, i16 current_mA (+ = charging), u8 soc_pct, u16 rm_mAh, u16 fcc_mAh, u16 gauge_flags, u8 state |

state: 0 normal, 1 SOC1 low, 2 SOCF shutting down now, 3 on USB, 0xFF gauge
invalid. Unreadable fields: 0xFFFF / 0x7FFF / 0xFF.

```text
53 42 01 00 02 00 15 00  01 01 10  B0 10
45 23 01 00  80 0E  06 FF  39  80 02  7E 04  89 01  00
```

Every Battery frame (including the final state-2 frame) also carries `0xB2` Link
Stats right after `0xB0` (frame 55 bytes, tlv_len 47), unless the ATT MTU is below
58, when `0xB0` goes alone. Six u32 LE, cumulative since ESP boot, `0xFFFFFFFF` =
no such counter:

| # | Field | Source |
| --- | --- | --- |
| 1 | spi_transactions | completed FPGA SPI reads |
| 2 | link_frames_ok | link frames that passed sync/len/CRC |
| 3 | link_errors | bad sync + bad len + bad CRC + FPGA ctrl_bad + link resyncs + record-parser resyncs + record queue overruns + SPI driver errors |
| 4 | fpga_records_dropped | sum of the FPGA header `dropped` (records, any type) deltas: FPGA buffer full, which is where BLE backpressure ends up |
| 5 | ble_frames_sent | notifications the BLE stack accepted, all transports (incl. System) |
| 6 | ble_failures_or_drops | `esp_ble_gatts_send_indicate` errors + records discarded on the ESP because no subscriber was ready. Flow-control refusals (no L2CAP buffer / congested) are NOT counted: the frame is retried and the FPGA keeps the unacked records |
