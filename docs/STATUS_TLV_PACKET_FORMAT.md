# SignalBench status bytes + TLV packets

Current ESP32 BLE packets use the layout below. This replaces the SB v1/v2
envelope. The FPGA-to-ESP32 SPI protocol and existing payload TLV values are
unchanged.

## Layout

```text
[battery %] [FPGA errors] [MCU/app errors] [01 01 transport] [type length value] ...
```

| Offset | Size | Meaning |
| --- | --- | --- |
| 0 | 1 | Remaining battery charge: decimal 0–100; `FF` means unavailable |
| 1 | 1 | FPGA/link error bitmask, defined below |
| 2 | 1 | Microcontroller/firmware error bitmask, defined below |
| 3 | 1 | `01`: Transport Type TLV |
| 4 | 1 | `01`: its value length |
| 5 | 1 | Transport: I2C `00`, SPI `01`, DIO `02`, CAN `03`, UART `04` |
| 6 onward | variable | Existing TLVs: one-byte type, one-byte value length, then value |

The requested status prefix is **3 bytes**. The required Transport TLV adds
another 3 bytes, making **6 common bytes** before transport-specific TLVs.
There is no magic, version, sequence, or total-length field. Internal firmware
send counters are not transmitted.

Battery percentage and errors are attached to every data packet. Standalone
battery (`B0`) and battery-plus-link-statistics (`B0` + `B2`, System `10`)
packets were test traffic and are no longer emitted. No periodic battery packet
or final battery shutdown packet is sent. With no data traffic there is no
separate battery notification. Board monitoring and low-battery power control
continue independently.

Each BLE notification contains exactly one complete packet, at most 244 bytes
and no larger than ATT MTU minus three. Receivers must preserve notification
boundaries and consume TLVs to that boundary. Reject invalid battery percentages,
missing/duplicate Transport TLVs, truncated TLV headers or values, and oversized
packets. Skip unknown TLV types by their lengths. Concatenated packets cannot
reliably be separated or detected without an external boundary.

## Error indicators

Both error bytes are bitmasks: `00` means no indicated errors, and multiple
errors are combined with bitwise OR. These are MCU-observed FPGA/link errors,
not a new FPGA register or a change to the SPI frame header.

| FPGA mask | Meaning |
| --- | --- |
| `01` | Bad SPI-link sync |
| `02` | Invalid SPI-link length |
| `04` | SPI-link CRC mismatch |
| `08` | Bad control block or rejected acknowledgement |
| `10` | FPGA dropped samples/records, or a record reports prior FPGA loss |
| `20` | Link resynchronization or unexplained stream discontinuity |
| `40` | Capture error in this packet: CAN error code, UART framing error or break |
| `80` | FPGA/link status snapshot unavailable |

| MCU/app mask | Meaning |
| --- | --- |
| `01` | ESP SPI-driver error |
| `02` | Record-parser resynchronization or record queue error |
| `04` | Records discarded by the ESP |
| `08` | BLE notification API failure |
| `10` | Battery gauge invalid/unavailable |
| `20` | Board-expander status unavailable or charger fault |
| `40` | Generic stream packet reports overflow/dropped data |
| `80` | Reserved; currently zero |

FPGA link and MCU stream bits reflect nonzero cumulative counters in the current
stream session, so they can remain set after recovery. Those counters reset when
the stream restarts. BLE API failure history lasts until MCU reboot. Capture
errors and generic packet-loss flags describe the packet; gauge/board validity
and charger fault describe the latest board snapshot. A shared send step adds
that snapshot to every transport while preserving packet-specific error bits.

The MCU cannot report errors occurring inside the receiving phone application
without an application feedback channel. The third byte currently describes
microcontroller/firmware errors observable on the PCB.

## Data example and packet sizes

SPI data at 57% charge, no indicated errors, chip select 0, mode 0, two
little-endian 16-bit samples `0x1234` and `0xABCD`:

```text
39 00 00   01 01 01   20 01 00   21 01 00   22 04 34 12 CD AB
```

This is 18 bytes total: three status bytes, three bytes for Transport Type,
three for chip select, three for mode, two for the data TLV header, and four
sample bytes. Existing multibyte TLV values retain their byte order and units.

| Packet | Complete size |
| --- | --- |
| SPI: CS + mode + data TLVs | 14 bytes + sample data; up to 230 sample bytes / 244 total |
| CAN: eight standard or extended DLC-8 records | 238 bytes; 242 with Overflow TLV |
| UART: one run, no status TLV | 23 bytes + data; up to 221 data bytes / 244 total |
| DIO: channel mask + one edge-counter record | 21 bytes |

SPI chunks stay even-sized to preserve 16-bit samples. Existing per-record
timestamps, status, and Overflow TLVs remain available; the old envelope flags
are represented by the error bytes and those TLVs.

## Receiver and capture compatibility

The bundled visualizer defaults to this format for live BLE. It also reads
archived v1/v2 captures. Because arbitrary status bytes can resemble old magic
bytes, automatic detection rejects ambiguous packets. Use
`--packet-format status` or `--packet-format legacy` for unlabelled captures
when needed. New captures record their packet format outside the wire bytes.

Current CSV rows include `packet_index`, `battery_pct`, `fpga_errors`, and
`mcu_errors`. `sb_seq` is empty for current packets, and no sequence-gap estimate
is made for them. `packet_index` is a receiver-local counter used to keep CSV
replay groups distinct; it cannot reveal packets lost before reception. Raw
capture remains the way to retain all received TLVs. The visualizer retains
the old battery-report decoder and battery test views for archived captures.
