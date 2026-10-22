# SignalBench five-byte header and captured values

Each BLE data notification contains this fixed header followed by captured bus
bytes. It replaces the SB v1/v2 envelope and all inner TLV tags. The framed
FPGA-to-ESP32 SPI link remains unchanged; the MCU strips its link/record metadata
before building BLE values.

```text
[battery %] [FPGA errors] [MCU errors] [protocol] [value length] [captured bytes...]
```

| Offset | Bytes | Meaning |
| --- | --- | --- |
| 0 | 1 | Remaining battery charge: decimal 0?100; `FF` means unavailable |
| 1 | 1 | FPGA/link error bitmask, defined below |
| 2 | 1 | MCU error bitmask; `FF` is the special no-protocol error |
| 3 | 1 | I2C `00`, SPI `01`, DIO `02`, CAN `03`, UART `04`; unselected `FF` |
| 4 | 1 | Number of captured value bytes after this header: 0?239 (`00`?`EF`) |
| 5+ | Length | Only captured data bytes, verbatim |

The header is **5 bytes**; byte 4 equals the notification length minus 5.
There are no inner type/length bytes, IDs, DLCs, channel IDs, baud rates,
timestamps, SPI settings, overflow counts, magic, version, sequence, or checksum.
A captured byte may have any value, including `00`, `FF`, or bytes resembling
old TLV tags. Do not scan or skip tags inside this payload.

Each notification contains one complete packet of at most 244 bytes and no
larger than ATT MTU minus three. Preserve notification boundaries and reject
invalid battery percentages, mismatched lengths and oversized packets. Captured
byte order is preserved; the envelope imposes no numeric endianness on values.

## Default before protocol selection

On boot and each new BLE connection, protocol defaults to **`FF`**. Captured
values still stream while subscribed and the normal payload/MTU requirements
are met. Protocol and MCU error remain `FF`, with a real length and values:

```text
[battery %] [FPGA errors] FF FF [length] [captured bytes...]
```

For example, four captured bytes at 95% battery and no FPGA errors:

```text
5F 00 FF FF 04 DE AD BE EF
```

MCU `FF` means **"no data type protocol received"**. It does not mean that values
are absent. Check the whole-byte sentinel before decoding error bits; it does
not mean all individual errors or packet loss. Battery and FPGA status remain
meaningful. The receiver may display/log these opaque bytes, but must not assign
them a bus decoder from protocol `FF` alone.

An additional header-only heartbeat repeats once per second while unselected,
including at the default ATT MTU: `[battery %] [FPGA errors] FF FF 00`. No padding
follows that heartbeat. Captured data is never synthesized to fill an empty
packet. Nonempty capture packets still require the normal MTU and buffer space.

A valid `00`-`04` command is sent on MOSI. Once its transfer succeeds, subsequent
capture packets retain the encoder's actual protocol code. The sender does not
blindly relabel a raw SPI payload as CAN or UART. A failed command leaves the
previous selection unchanged; disconnect resets selection to `FF` without
requiring future capture values to be empty. Command `FF` remains invalid. See
[BLE_CONTROL_PROTOCOL.md](BLE_CONTROL_PROTOCOL.md) for writes and results.

Standalone battery/link-statistics test packets are retired. Production sends
battery capacity and errors in the header. Board monitoring and power control
continue independently.

## Captured values by protocol

| Protocol | Value bytes |
| --- | --- |
| Unselected `FF` | Captured values from the active source; protocol identity has not been received |
| I2C `00` | Captured data bytes; compact START/address/STOP tokens are consumed internally |
| SPI `01` | Raw sample bytes, with no chip-select or mode fields |
| DIO `02` | Sampled digital state; the current P1.10 record adapter sends `02` for high, `00` for low (bit 1), without edge counts/timestamps |
| CAN `03` | Concatenated data fields in record order; classic DLC is clamped to eight bytes; RTR and DLC-zero records contribute no bytes |
| UART `04` | Received bytes in arrival order across channels, including the received `00` for break |

Record adapters still inspect FPGA metadata internally for parsing and error
flags. CAN IDs, record boundaries, UART channel identity, baud and device timing
cannot be recovered from this values-only format. Packet boundaries are batching
boundaries and do not identify CAN frames or UART messages. Empty CAN records
can produce a selected-protocol header with length zero; errors still apply.

After selection, the current raw FPGA build labels its samples as SPI. Changing the app selector
sends a command; it does not prove the FPGA switched or define another raw decoder.
A records build recognizes CAN/UART/DIO input records and emits their captured
values with the matching protocol code. Matching FPGA selector support is required.

## Error indicators

The FPGA error byte is a bitmask. The MCU error byte is a bitmask except for the
special whole-byte code `FF` described above. For bitmasks, `00` means no indicated
errors and multiple errors are combined with bitwise OR. These are MCU-observed
FPGA/link errors, not a new FPGA register or a change to the SPI frame header.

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
| `40` | This packet reports overflow or dropped data (including CAN/UART/DIO) |
| `80` | Reserved; currently zero |

These bit assignments integrate the supplied `message.txt` error tables. Its
six-byte header and inner-TLV description is superseded by the five-byte layout above.

MCU whole-byte error `FF`: **no data type protocol received**. Check this value
before decoding individual MCU bits.

FPGA link and MCU stream bits reflect nonzero cumulative counters in the current
stream session, so they can remain set after recovery. Those counters reset when
the stream restarts. BLE API failure history lasts until MCU reboot. Capture
errors and MCU packet-loss flags describe the packet; gauge/board validity
and charger fault describe the latest board snapshot. A shared send step adds
that snapshot to every transport while preserving packet-specific error bits.

The MCU cannot report errors occurring inside the receiving phone application
without an application feedback channel. The third byte currently describes
microcontroller/firmware errors observable on the PCB.

## Examples and sizes

SPI at 57%, no errors, captured bytes `34 12 CD AB`:

```text
39 00 00 01 04 34 12 CD AB
```

CAN at 95%, no errors, eight captured data bytes:

```text
5F 00 00 03 08 11 22 33 44 55 66 77 88
```

UART at 57%, FPGA CRC error `04`, MCU BLE failure `08`, received ASCII `AT`:

```text
39 04 08 04 02 41 54
```

All packets are **5 + value length** bytes. Capacity is 239 value bytes. The raw
SPI path uses even chunks of at most 238 bytes to keep 16-bit samples together
(243 bytes total, requiring ATT MTU at least 246). CAN batching preserves whole
data fields: 29 eight-byte fields fit in 237 bytes. UART can fill all 239 bytes.

## Receiver and capture compatibility

The bundled visualizer uses this format for live BLE, displays captured values
in hex/ASCII, and logs one row per current packet to `values.csv`, including
empty defaults. Rows retain protocol, raw values, packet index and all header
status fields; `csv2replay.py` rebuilds these packets byte for byte. The packet
index is local to the receiver and cannot detect loss before reception.

Archived SB v1/v2 captures retain their TLV decoders and metadata views. They
start with `53 42`; current packets may coincidentally start with those bytes.
Automatic replay refuses packets valid in both formats. Use `--packet-format
legacy` for old unlabelled archives or `--packet-format status` for current raw
packets. New raw captures label their format outside the wire bytes. Existing
captures made with the superseded six-byte or five-byte-plus-inner-TLV formats
must be converted or opened with their matching old decoder; they are not the
current values-only format.
