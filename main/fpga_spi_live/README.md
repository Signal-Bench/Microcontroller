# SignalBench FPGA SPI Live Bring-up

This folder reads the FPGA's sample stream over SPI and forwards it to BLE.
The FPGA side is `spi_frame_stream/` in the fpga-code repo. Its
[`README.md`](https://github.com/Signal-Bench/fpga-code/blob/feat/spi-frame-stream/spi_frame_stream/README.md)
is the protocol spec; `signalbench_fpga_link.c` implements the MCU half of it.
The goal is **1 Mbps of payload, FPGA to MCU, with nothing lost**.

## Electrical Contract

The ESP32-H2 is the SPI master and the FPGA is the SPI slave.

### SignalBench Board Profile

| Net | ESP32-H2 GPIO | Direction | Notes |
| --- | --- | --- | --- |
| `RT_SCK` | `GPIO10` | MCU to FPGA | Shared with LCD, Mode 0 |
| `RT_MOSI` | `GPIO26` | MCU to FPGA | USB D- pad; live SPI requires explicit USB pad reclaim |
| `RT_MISO` | `GPIO11` | FPGA to MCU | FPGA-exclusive |
| `RT_CSn` | `GPIO27` | MCU to FPGA | Active low; USB D+ pad; live SPI requires explicit USB pad reclaim |

Mode is `0` (`CPOL=0`, `CPHA=0`), MSB first, with CS framing a complete
transaction. The default speed is `2 MHz`. The FPGA's fabric SPI slave
oversamples SCK at 24 MHz and supports up to `3 MHz`.

On ESP32-H2, `GPIO26` and `GPIO27` are the built-in USB Serial/JTAG D-/D+
pads. The firmware leaves those pads alone by default so the board remains
visible as a USB COM port. To run this exact SPI pin map, enable
`CONFIG_SIGNALBENCH_FPGA_SPI_ALLOW_USB_PAD_RECLAIM`; after that, the USB COM
port will disappear when the app starts because those pads are being used for
FPGA SPI. Use a UART bridge or bootloader recovery mode for flashing/monitoring
while that option is enabled.

### ESP32-H2-DevKitM-1 Jumper Profile

Set `CONFIG_SIGNALBENCH_FPGA_SPI_PIN_PROFILE_DEVKIT=y` to use this profile.
It keeps `GPIO26/GPIO27` free for USB Serial/JTAG.

| Net | ESP32-H2 DevKit GPIO | Header Pin | Direction |
| --- | --- | --- | --- |
| `RT_SCK` | `GPIO10` | `J3-4` | MCU to FPGA |
| `RT_MOSI` | `GPIO12` | `J3-7` | MCU to FPGA |
| `RT_MISO` | `GPIO11` | `J3-5` | FPGA to MCU |
| `RT_CSn` | `GPIO22` | `J3-9` | MCU to FPGA, active low |

## Framed FPGA SPI Flow

Every capture-read transfer is one frame (`CONFIG_SIGNALBENCH_FPGA_SPI_READ_BYTES`,
default 2048 bytes):

1. The MCU builds a 10-byte control block at the start of MOSI: magic `5C`,
   **ack** (offset of the next sample it needs), read length, flags, CRC-16.
   The rest of MOSI is zero.
2. The FPGA answers on MISO in the same transfer: `A5 5A 01`, start offset,
   sample count, cumulative drop count, status, the samples, CRC-16, then
   `FF` padding.
3. The FPGA frees samples only when an ack covers them. A frame that fails
   the sync, length or CRC check is ignored: the MCU changes nothing, sends
   the same ack again, and the FPGA resends. Resent samples the MCU already
   has are skipped by offset.
4. If the frame filled the read, the FPGA probably has more buffered, so the
   reader reads again immediately. Otherwise it waits for the next poll
   period (`POLL_PERIOD_MS`, default 10 ms).

The only way to lose data is the FPGA's 128 KB buffer filling up, about one
second at 1 Mbps. Those drops are counted by the FPGA and reported in every
frame.

With the FPGA's fake sensor (an incrementing 16-bit counter) and
`CONFIG_SIGNALBENCH_FPGA_SPI_CHECK_COUNTER=y`, the reader checks every sample.
Any gap the FPGA did not report as a drop counts as `unexplained`.

Throughput at 2 MHz with 2048-byte reads: 2024 payload bytes per 8.2 ms
transfer, a **1.98 Mbps** ceiling, about 2x the 1 Mbps the sensor produces.

### DMA and cache

Reads above 64 bytes need DMA, so the bus is initialised with
`SPI_DMA_CH_AUTO`. Both buffers come from `spi_bus_dma_memory_alloc()`, which
returns DMA-capable internal RAM with the alignment the driver needs, and
their lengths are a multiple of 4. Transfers set
`SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL`, so if a buffer were ever unsuitable the
driver returns an error instead of silently copying through a bounce buffer.
The ESP32-H2 has no cache in front of internal RAM and no PSRAM, so there is
no cache to write back or invalidate. On a chip that does have one, the
driver handles it for buffers from `spi_bus_dma_memory_alloc()`. The CPU only
touches a buffer before `spi_device_transmit()` starts or after it returns,
never while DMA owns it.

### Output Shape

New samples are wrapped in SignalBench packets (five-byte battery/FPGA-error/
MCU-error/protocol/length header followed only by captured sample bytes), in chunks of up
to 238 bytes, so a chunk never splits a 16-bit sample. A frame is
`5 + chunk` bytes; the phone must negotiate ATT MTU of at least 246
for full chunks. Only new samples are forwarded: the header, CRC and padding
are stripped, and duplicates from resends are dropped.

If BLE rejects a chunk, the reader keeps it and retries it with the same
internal counter before reading new data. The counter is not sent over BLE;
the three status bytes are refreshed on each send attempt. The FPGA keeps buffering meanwhile.
BOOT switching remains removed. App commands use PR #3 SET_MODE (with one-byte compatibility writes) on UUID 0012; see
[`BLE_CONTROL_PROTOCOL.md`](../../docs/BLE_CONTROL_PROTOCOL.md): a raw selector
`00` through `04` is sent on MOSI in raw builds in a separate CS-low, eight-clock transaction.
The command task shares the capture task's SPI mutex. The existing `5C` read/ACK
block and all data framing are unchanged. FPGA gateware must decode that short
transaction; older images ignore MOSI or do not implement selector commands.
SPI success confirms transmission, not a mode change inside the FPGA.
Before a valid selector is transmitted for the current BLE connection, captured
values still stream with protocol and MCU error `FF`:
`[battery] [FPGA errors] FF FF [length] [captured bytes...]`.
Length counts the entire payload, including CAN/UART record TLVs; the MCU `FF` sentinel does not imply
an empty payload. An additional five-byte heartbeat repeats once per second
while unselected: `[battery] [FPGA errors] FF FF 00`. Nonempty packets require
the normal negotiated MTU and BLE flow-control capacity.

## Diagnostics

The console prints a stats line on the first read and every five seconds:

```text
FPGA link: 1000 kbps, samples=312500 dup=0 | frames ok=2480 bad sync/len/crc=0/0/0 | fpga_dropped=0 missing=0 unexplained=0 | ctrl_bad=0 ack_rej=0 resync=0 | reads=2480 spi_err=0 | BLE frames=0 ready=0 tx_fail=0 skipped=1395
```

| Field | Meaning |
|---|---|
| `kbps` | new payload over the last interval; ~1000 when keeping up with the fake sensor |
| `samples`, `dup` | new samples received; resent ones skipped |
| `bad sync/len/crc` | frames rejected and re-requested. `bad sync` climbing every read: wiring, wrong FPGA image, or FPGA not running. `bad crc`: signal integrity; try a lower clock |
| `fpga_dropped` | samples the FPGA dropped because its buffer was full: the MCU fell behind |
| `missing`, `unexplained` | counter check only. `unexplained` must stay 0; anything else is a real bug |
| `ctrl_bad`, `ack_rej`, `resync` | FPGA saw a corrupt control block / an ack it could not accept / reader resynchronised (e.g. FPGA reflashed) |
| `BLE frames`, `ready`, `tx_fail`, `skipped` | as before: accepted BLE frames, subscriber ready, rejected sends, chunks discarded with no subscriber |

Select `CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX` or `..._RAW_BINARY`
to dump each raw transfer. Frames are still processed so acks keep going out.
`CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX` keeps BLE and also
prints raw reads. Hex dumps of 2 KB reads are slow and will cut throughput.

## Testing 1 Mbps

1. FPGA: `make build flash` in `spi_frame_stream/`. Green LED steady, blue
   flickering, red dark once the MCU is reading.
2. MCU: `idf.py build flash monitor` with the defaults (2 MHz, 2048-byte
   reads, counter check on).
3. Leave the phone **unsubscribed**, so BLE does not limit the rate. The
   stats line should show about 1000 kbps, `fpga_dropped=0` and
   `unexplained=0`.
4. Optional stress: raise `CLOCK_HZ` to 3 MHz and watch `bad crc`; lower
   `READ_BYTES` to 256 and check the rate still holds.

## BLE notes (not changed in this branch)

This branch only makes FPGA -> MCU lossless. Things found on the BLE side,
left for later:

- **BLE cannot carry 1 Mbps.** With a phone subscribed the reader stalls on
  BLE, the FPGA buffer fills in about a second, and drops are counted. That
  is expected until the items below are done; check `fpga_dropped`.
- **Silent discard.** `sb_frame_send()` discards and returns true when the
  output is not ready (no subscriber or MTU too small), so those chunks are
  counted as `skipped` and are gone.
- **What the ack covers.** The ack rides on the next read, and the next
  read waits until every chunk was accepted by the output, so BLE congestion
  already backs up into the FPGA buffer. Two gaps remain: the silent discard
  above, and "accepted" means queued in the BLE stack, not received by the
  phone. Closing both means waiting for subscriber-ready instead of
  discarding, and using indications or an app-level ack if the phone side
  must be guaranteed.
- **Connection interval** is min 0x10 / max 0x20 (20–40 ms). Request 7.5 ms,
  the 2M PHY and data length extension, then measure what the phone actually
  grants.
- **Chunk size.** The current format fits 238 sample bytes in a 243-byte packet,
  preserving sample boundaries. See [the packet format](../../docs/STATUS_TLV_PACKET_FORMAT.md).
- Reads are paced by the poll timer, not by BLE readiness. Once BLE can keep
  up, pacing reads by BLE credit would be simpler.

## Build And Test

Run `idf.py build` in the project root. On a Linux host with GCC, run
`make -C main/fpga_spi_live/tests test` for sanitizer-enabled tests:

- `test_spi_frame`: the five-byte-header BLE values packager, bounds, status overlay, and retry behavior.
- `test_fpga_link`: CRC, control block, bad-frame rejection, resend overlap,
  resync, 32-bit offset wrap, counter accounting, and a replay of
  `tests/vectors/fpga_frames.txt`. That file holds real transfers from the
  FPGA testbench (`make vectors` in `spi_frame_stream/`); the replay checks
  that this parser's control blocks match the testbench's byte for byte.
  Regenerate it whenever the FPGA protocol changes.

Program both the FPGA image and the ESP32 firmware; building alone does not
update either device.

CAN/UART record builds preserve CAN ID/DLC/status/timestamp and UART channel/
baud/timestamp/data/status TLVs inside the payload. SET_MODE selects which
record types reach BLE; non-selected queues are consumed before encoding, and
the BLE boundary repeats the filter before sending. In raw builds, selecting
CAN cannot relabel SPI samples: only actual matching packets pass. Explicit
ALL mode is supported in records builds; initial FF remains the no-protocol
state. See the packet/control documents for exact wire tables and replies.
