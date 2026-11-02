# SignalBench protocol v3 notification format

Interface contract: [PROTOCOL_V3_CONTRACT.md](PROTOCOL_V3_CONTRACT.md) (copy of
`validation/PROTOCOL_V3_CONTRACT.md`, frozen). This page describes how this firmware
implements its section 4. Golden vectors: `main/fpga_spi_live/tests/vectors/v3_notifications.txt`
(also `validation/vectors/v3_notifications.txt`).

Every notification on the data characteristic (`...0011`) has the same seven-byte header,
then TLVs. The FPGA SPI read/ACK/CRC framing is unchanged.

```text
[seq lo] [seq hi] [battery %] [FPGA errors] [MCU errors] [protocol] [len] | TLVs ... (len bytes)
```

| Offset | Bytes | Meaning |
| --- | --- | --- |
| 0-1 | 2 | `seq`, u16 LE: one counter for every notification (all protocols and the heartbeat) |
| 2 | 1 | Battery percent 0-100; `FF` unknown |
| 3 | 1 | FPGA/link error flags |
| 4 | 1 | MCU error flags; whole-byte `FF` = no protocol selected |
| 5 | 1 | `00` I2C, `01` SPI, `02` DIO, `03` CAN, `04` UART, `FF` none |
| 6 | 1 | `len`: bytes after the header, 0-237 |
| 7+ | len | TLVs: `type u8, length u8, value` |

`len` must equal notification length minus 7; a notification is at most 244 bytes and no
larger than ATT MTU minus 3. One protocol per notification. Multibyte values are
little-endian. **Receivers skip unknown TLV types** (FSR-APP-001) and **reject** a
notification whose TLVs overrun `len` or whose `len` is wrong (FSR-APP-002).

## Sequence number

- The firmware stamps `seq` in the BLE send path (`sb_ble_send_data_stream`) after
  `sb_wire_prepare_notification`, for every notification, through one function
  (`sb_wire_send_with_seq`). It advances only when `esp_ble_gatts_send_indicate`
  returns `ESP_OK`; a refused notification keeps its number and is retried.
- The counter restarts at 0 on each new connection; receivers reset their tracker on
  connect.
- Gap = `(seq - last - 1) & 0xFFFF`: 1..0x7FFF = notifications lost in the air;
  otherwise reorder/duplicate.
- Encoders leave bytes 0-1 at 0. The FPGA task and the control worker (heartbeat) both
  send, so stamp + send + advance run under one mutex.

## Heartbeat and selection

A header-only heartbeat (protocol `FF`, `len` 0) is sent whenever no other notification
went out for about 1 s, whether or not a protocol is selected, so battery % and error bits
stay current on a quiet bus. Its MCU err byte is `FF` while nothing is selected
(`00 00 39 00 FF FF 00`), otherwise the current MCU error bits (`00 00 39 00 10 FF 00`).
It fits the default ATT MTU. Data notifications always carry their real protocol byte,
before any `SET_MODE` too; before selection only MCU err `FF` marks the unselected state.
After a successful `SET_MODE` (see [BLE_CONTROL_PROTOCOL.md](BLE_CONTROL_PROTOCOL.md)) only
matching protocols are forwarded (`FF` = all). Disconnect restores the unselected state.

## Overflow (any protocol)

`03 02 <u16 LE>`: records the FPGA lost before framing (growth of the frame header's
`dropped` count), first TLV, only when nonzero. The count is carried by the next
notification that is actually sent, whatever its protocol, and cleared only once that
notification is accepted. When drops are pending and nothing else is sent (no records
reached the ESP, or all were filtered), an overflow-only notification carries them:
header + `03 02 <u16>` only, protocol = the selected protocol, or `FF` while nothing or
"all" is selected. Loss from before the current subscriber became ready (drops and link
resync marks while nobody could receive) is not reported to it.

## CAN (`03`) — unchanged

Per frame, starting at `40`:

| Tag | Len | Meaning |
| --- | --- | --- |
| `40` | 4 | CAN ID, 29 bits right-justified, LE32 |
| `41` | 1 | DLC 0-8 (classic DLC 9-15 clamped to 8) |
| `42` | n | Data; omitted for RTR or DLC 0 |
| `43` | 2 | FPGA flags (bit7 IDE, bit6 RTR, bit5 overload, bit4 ACK OK, bit3 CRC OK, bits0-2 error code); status (bit0 record dropped, bit1 link dropped) |
| `44` | 4 | Timestamp in CAN bit times, LE32 |

Example, ID `123`, DLC 8, ACK/CRC OK, ts `00012345`, battery 57 %, seq 5:

```text
05 00 39 00 00 03 1D 40 04 23 01 00 00 41 01 08 42 08 11 22 33 44 55 66 77 88 43 02 18 00 44 04 45 23 01 00
```

## UART (`04`) — unchanged layout, live baud

Per run, starting at `52`: `52 01 chan` (0 RS-232 RX, 1 RS-232 TX, 2 RS-485, 3 probe UART
in probe_mode 0), `50 04 baud LE32` = **the live configured baud** (the config the FPGA
last confirmed; FPGA reset defaults 9600/9600/9600/115200 until the first confirmation),
`54 04 ts us LE32` (first byte), `51 n bytes`, [`53 01 status`: b0 framing error, b1 break,
b2 prior record loss]. A run ends at a channel change, a framing error/break (that byte is
the last), a record with its dropped bit, an idle gap > 10 byte times, 255 bytes, or a full
notification.

## I2C (`00`) — probe_mode 3

One group per transaction segment, starting at `14`:

| Tag | Len | Meaning |
| --- | --- | --- |
| `14` | 4 | ts us LE32 of the segment's first event |
| `10` | 1 | Address byte (addr<<1 \| R/W); only when the segment starts at a START / repeated START |
| `11` | n | Data bytes; omitted when there are none |
| `12` | k | ACK bitmap, k = ceil(nbytes/8); bit i of byte i/8 = byte i of the segment, address first; 1 = ACK |
| `13` | 1 | Status: b0 start, b1 rstart, b2 stop, b3 timeout, b4 cont_next, b5 dropped, b6 partial, b7 cont_prev |

A segment ends at STOP (after that record), a repeated START or START (before that
record), a bus timeout, a record with its dropped bit (before it), a partial byte, a full
notification, or **10 ms with no new I2C record** (idle flush, measured on the ESP clock).
A segment cut by a full notification or an idle flush while the transaction is still open
carries `cont_next`; the segment that continues it carries `cont_prev` and has no `10`.
Every `cont_next` is followed by exactly one `cont_prev` group: the continuation keeps
`cont_prev` when its first record has the dropped bit (`cont_prev | dropped`), bytes
captured without their START (capture began mid-transaction) still flush with
`cont_next`, and if a START / rSTART follows an idle-flushed open segment instead, an
empty closing group `14 04 <ts> 12 00 13 01 80` precedes the new segment.
A STOP with no pending byte is a record with `data_valid=0`: it adds no byte (`12 00`
when the segment has none). A partial byte (`partial`) is carried with the bits received
(MSB-aligned) and its ACK bit is 0.

Example: write `10 20 30` to 0x50, last byte NACK, STOP (ts 2,000,000 us):

```text
.. .. .. .. .. 00 14 14 04 80 84 1E 00 10 01 A0 11 03 10 20 30 12 01 07 13 01 05
```

## SPI (`01`) — probe_mode 2

One group per CS-assertion segment, starting at `23`: `23 04 ts us LE32`, `20 n MOSI`,
`21 n MISO` (same n), `22 01 status`, [`24 01 nbits` of the last byte, only when partial].
Status: b0 CPHA, b1 CPOL (from the live `spi_cfg`), b2 cs_start, b3 cs_end, b4 cont_next,
b5 dropped, b6 partial, b7 cont_prev. Same segment-end rules as I2C, with CS rise instead
of STOP. An end-only record (`data_valid=0, cs_end=1, nbits=0`) closes the segment without
a byte.

## DIO (`02`)

- probe_mode 1 (DIO-8): repeated `30 07 flags levels changed ts us LE32`; flags b0
  heartbeat (periodic 100 ms sample, `changed` = 0), b1 dropped; `levels` bit i = PROBE(i+1).
- probe_mode 0: PROBE2 edge counter as `31 0A flags glitch rise LE32 ts us LE32`; flags b0
  level, b1 dropped. (Replaces the earlier one-byte level value.)

## Error indicators

FPGA byte (bitmask):

| Bit | Meaning |
| --- | --- |
| `01` | Bad SPI-link sync |
| `02` | Invalid SPI-link length |
| `04` | SPI-link CRC mismatch |
| `08` | Bad control block, rejected ack, or **config block unconfirmed after 10 tries** |
| `10` | FPGA dropped records, or this notification reports loss |
| `20` | Link resynchronisation or unexplained discontinuity |
| `40` | Capture error in this notification: CAN error code, UART framing error / break |
| `80` | FPGA/link status snapshot unavailable |

MCU byte (bitmask, except whole-byte `FF` = no protocol selected; check `FF` first):

| Bit | Meaning |
| --- | --- |
| `01` | ESP SPI-driver error (reads or config-block transactions) |
| `02` | Record-parser resynchronisation or queue error |
| `04` | Records discarded since this subscriber's stream became deliverable |
| `08` | BLE notification API failure |
| `10` | Battery gauge invalid/unavailable |
| `20` | Board expander unavailable or charger fault |
| `40` | This notification reports overflow or dropped data |
| `80` | Reserved, 0 |

Link/stream bits reflect cumulative counters since boot (MCU `04` since the stream last
became deliverable). Per-notification loss (FPGA `10` + MCU `40`) is set when the
notification carries an Overflow TLV, a dropped record, or follows an FPGA drop / lossy
link resync not yet reported for that protocol. The FPGA drop count does not say which
record type was lost, so the next notification of every protocol carries the loss flags
once.

## Capacity

237 TLV bytes per notification at the 244-byte cap (ATT MTU >= 247). Eight DLC-8 CAN
groups (232 bytes) fit; a UART run carries up to 220 bytes; an I2C segment up to an
address and 196 data bytes; an SPI segment up to 112 bytes each way; 26 DIO-8 samples or
19 counter samples. The firmware refuses data notifications below ATT MTU 43 (one
worst-case CAN group with Overflow); the heartbeat always fits.

## Earlier formats

The five-byte header (no seq) and the SB v1/v2 formats are superseded; see
[SB_V2_PACKET_FORMAT.md](SB_V2_PACKET_FORMAT.md) for archived captures.
