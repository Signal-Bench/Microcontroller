# SignalBench compact SB v2 packets

**Archived format:** current firmware uses
[three status bytes followed by TLVs](STATUS_TLV_PACKET_FORMAT.md). This document
describes the earlier SB version 2 packets retained for capture replay. The
bundled visualizer accepts these as well as version 1 captures.

The version byte remains a dedicated byte so a receiver can distinguish these
layouts. Sequence numbers, flags, TLV types, measurements, units, and reporting
periods retain their meanings.

## Envelope

| Offset | Bytes | Meaning |
| --- | --- | --- |
| 0–1 | `53 42` | Magic, ASCII `SB` |
| 2 | `02` | Version 2 |
| 3 | metadata | Bits 0–4: transport; bit 5: overflow; bit 6: dropped; bit 7: reserved, zero |
| 4–5 | sequence | Unsigned 16-bit little-endian; independent counter per transport |
| 6 | TLV length | Unsigned one-byte count of all following TLV bytes |
| 7 onward | TLVs | One-byte type, one-byte value length, then that many value bytes |

The full frame must contain exactly `7 + frame[6]` bytes, with a maximum of
244 bytes. Thus the TLV body is at most 237 bytes. It must also fit the current
BLE ATT MTU minus three; the existing encoders pack groups to that limit.

Decode metadata with `transport = frame[3] & 0x1F` and
`flags = (frame[3] >> 5) & 0x03`. The resulting flags retain the old masks:
`0x01` overflow and `0x02` dropped. Reject reserved metadata bit 7.

| Transport | Value |
| --- | --- |
| I2C | `00` |
| SPI | `01` |
| DIO | `02` |
| CAN | `03` |
| UART | `04` |
| System (battery/link statistics) | `10` |

There is no Transport Type TLV (`01 01 xx`) in version 2: transport is in the
metadata byte. Reject a Transport Type TLV in a v2 body. Skip other unknown TLV
types using their lengths, and reject truncated TLV headers or values.

## Battery packets

A battery-only packet, sequence zero, begins with these **9 bytes**:

```text
53 42 02 10 00 00 12 B0 10
```

The 16 battery value bytes begin at offset 9. They are unchanged:

| Value offset | Size | Field |
| --- | --- | --- |
| 0 | 4 | Uptime, milliseconds |
| 4 | 2 | Battery voltage, mV |
| 6 | 2 | Signed current, mA; positive is charging |
| 8 | 1 | Charge percentage |
| 9 | 2 | Remaining capacity, mAh |
| 11 | 2 | Full-charge capacity, mAh |
| 13 | 2 | Gauge flags |
| 15 | 1 | State: 0 normal, 1 low, 2 shutting down, 3 USB, FF invalid |

All multibyte values are little-endian. Unreadable unsigned 16-bit, signed
16-bit, and one-byte readings retain sentinels `FFFF`, `7FFF`, and `FF`.
Battery reports are scheduled every five seconds and immediately before SOCF
shutdown. The gauge flags remain separate from the envelope flags.

Example: sequence 2, uptime `0x12345` ms, 3712 mV, −250 mA, 57%, remaining
640 mAh, full capacity 1150 mAh, gauge flags `0x0189`, normal state:

```text
53 42 02 10 02 00 12 B0 10
45 23 01 00 80 0E 06 FF 39 80 02 7E 04 89 01 00
```

With Link Stats (`B2 18` plus 24 value bytes), the prefix is instead:

```text
53 42 02 10 00 00 2C B0 10
```

The complete packet is **51 bytes**, including `B2 18` after the battery value.
The six link counters retain their order: SPI transactions, good link frames,
link errors, FPGA record drops, BLE frames accepted, BLE failures/drops.
Each is unsigned 32-bit little-endian; `FFFFFFFF` means unavailable. If the
ATT MTU cannot carry both TLVs, the battery-only packet is **25 bytes**.

## Size comparison

| Packet | Version 1 | Version 2 |
| --- | --- | --- |
| Envelope including transport | 11 bytes | 7 bytes |
| Prefix before battery values | 13 bytes | 9 bytes |
| Battery only | 29 bytes | 25 bytes |
| Battery + Link Stats | 55 bytes | 51 bytes |
| SPI packet before sample bytes | 19 bytes | 15 bytes |
| One CAN record with 8 data bytes | 40 bytes | 36 bytes |
| One DIO edge-counter record | 26 bytes | 22 bytes |

Every packet saves four envelope bytes. A 244-byte budget now holds eight
full CAN records plus an Overflow TLV (243 bytes); v1 held seven when overflow
was present. A continuous UART run holds 220 bytes instead of 216. Raw SPI
chunks hold 228 bytes instead of 224 while preserving 16-bit sample boundaries.

## Version 1 captures

V1 uses an eight-byte header: `53 42 01 flags seq_lo seq_hi len_lo len_hi`, then
a required Transport Type TLV. Its length is `8 + little_endian_u16(frame[6:8])`.
The visualizer selects the envelope from byte 2 and decodes the same TLV values
afterward. It can split a notification containing either version or a mixture
of complete v1 and v2 frames. Original raw capture bytes are preserved.

The older examples and payload definitions in
[`TRANSPORT_DECODING_REFERENCE.md`](../TRANSPORT_DECODING_REFERENCE.md) remain
useful for v1 captures. Current header encoding is shared by all firmware
senders in [`signalbench_wire_format.h`](../main/signalbench_wire_format.h).
