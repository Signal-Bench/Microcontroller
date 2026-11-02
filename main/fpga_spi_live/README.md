# SignalBench FPGA SPI Live Bring-up

This folder reads the FPGA's sniffer records over SPI and forwards them to BLE as
SignalBench protocol v3 notifications ([contract](../../docs/PROTOCOL_V3_CONTRACT.md)).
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
2. The FPGA answers on MISO in the same transfer: `A5 5A 01`, the config echo
   `gen probe_mode` (bytes 3-4, protocol v3; `00 00` on older gateware), six `00`,
   start offset, sample count, cumulative drop count, status, the samples, CRC-16,
   then `FF` padding. The parser does not check bytes 3-10; the CRC covers them.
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

The only loss on the link itself is the FPGA buffer filling up; those drops are
counted by the FPGA (in records, for the sniffer gateware) and reported in every frame.
They become the Overflow TLV `03` of the next notification.

At 1 MHz SCK (the board profile) a 2048-byte read carries 2024 payload bytes in
about 16.4 ms.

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

## Records and notifications (protocol v3)

The link payload is a stream of fixed-length records, demultiplexed by start byte
(`signalbench_link_records.c`, contract section 2):

| Start | Len | End | Record | Notification (protocol) |
|---|---|---|---|---|
| `AA` | 20 | `55` | CAN | `40`-`44` groups (03) |
| `C5` | 8 | `5A` | UART ch0-3 | `52 50 54 51 [53]` runs (04), `50` = live baud |
| `E7` | 12 | `7E` | PROBE2 counter, probe_mode 0 | `31` (02) |
| `1C` | 8 | `C1` | I2C event, probe_mode 3 | `14 [10] [11] 12 13` segments (00) |
| `5B` | 10 | `B5` | SPI byte, probe_mode 2 | `23 20 21 22 [24]` segments (01) |
| `D1` | 10 | `1D` | DIO-8 sample, probe_mode 1 | `30` (02) |

`signalbench_rec_pipeline.c` holds the per-read path: parse into per-type queues,
then encode in the order CAN, UART, DIO-8, counter, I2C, SPI, one protocol per
notification, as many groups as the MTU allows (at most 244 bytes). I2C and SPI keep
an open segment between reads (`signalbench_seg_encoder.c`); it is written at
STOP/CS rise, rSTART, timeout, a dropped record, a full notification (with
`cont_next`/`cont_prev`) or after 10 ms without a new record of that type; every
`cont_next` gets exactly one `cont_prev` (an empty closing group when a START follows an
idle-flushed open segment). A confirmed CPOL/CPHA change writes the open SPI segment
with its old mode first. FPGA drops with nothing to ride on go out as an overflow-only
notification. The pipeline is pure C and the host tests and the vector generator run the
same code.

While the stream is disabled the SPI task still sends the config block and does one
32-byte 0x5C read per 20 ms cycle, peeked (`sb_fpga_link_peek`): the echo confirms
SET_BAUD / SET_SPI_CFG, but the link position does not move, so nothing is acked that was
not delivered and the FPGA resends those samples once the stream is enabled.

Backpressure: the next SPI read - and with it the ack that lets the FPGA free these
records - is issued only when BLE has accepted every queued record; a refused
notification is retried unchanged (the I2C/SPI assembler state is committed only on
acceptance). With no subscriber, records are decoded and discarded (`no_client`).

The BLE send path in `main.c` applies battery/error status and stamps the global
u16 `seq` (advanced only on `ESP_OK`, reset per connection). See
[the notification format](../../docs/STATUS_TLV_PACKET_FORMAT.md).

## Config block (protocol v3)

`signalbench_fpga_cfg.c` keeps the configuration the ESP wants (`gen`, `probe_mode`,
`spi_cfg`, four UART divisors) and what the FPGA confirmed. The SPI task sends the
14-byte block `C3 gen probe_mode spi_cfg div0..3 (LE) crc16 (BE)` as its own CS
transaction (`sb_fpga_spi_send_config`: TX only, from the DMA TX buffer, same mutex
as the reads):

- after every link (re)sync and on every change (SET_MODE, SET_BAUD, SET_SPI_CFG);
- again every 100 ms until the echo in MISO bytes 3-4 equals `{gen, probe_mode}`;
- after 10 unconfirmed tries FPGA error `08` is raised until the echo matches;
- if a confirmed echo later changes (FPGA reset), it is resent at once.

`gen` wraps 255 -> 1 (never 0: the FPGA reset value and the pre-v3 echo). Boot bauds
come from `CONFIG_SIGNALBENCH_FPGA_UARTn_BAUD`; the FPGA reset defaults are
9600/9600/9600/115200, probe_mode 0, spi_cfg 0.

## Diagnostics

The console prints a `REC:` stats line every five seconds: per-type decoded/sent
record counts (can, uart, dio, ctr, i2c, spi), `filtered` (SET_MODE filter),
`no_client`, `overrun` (must stay 0), `mtu_small`, parser `resync`/`skipped`,
`fpga_dropped`, link frame counters, SPI reads/errors, config `gen`/confirmed
`mode`/`sent`/`err`, and BLE frames/tx failures.

Select `CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX` or `..._RAW_BINARY`
to dump each raw transfer. Frames are still processed so acks keep going out.
`CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX` keeps BLE and also
prints raw reads. Hex dumps of 2 KB reads are slow and will cut throughput.

The raw-sample payload (spi_frame_stream's test counter forwarded as SPI values) and
its counter check were removed with protocol v3; `test_fpga_link` still replays the
counter-stream RTL vectors to verify the link layer.

## BLE notes

- **BLE cannot carry the probe rates.** Continuous 1 MHz SPI or a busy 115200 probe
  UART exceeds the BLE notification rate; the reader then stalls on BLE, the FPGA
  buffer fills, and drops are reported as Overflow (`03`) and FPGA error `10`.
- **"Accepted" means queued in the BLE stack**, not received by the phone; the seq
  number lets the receiver count notifications lost after that.
- **Connection interval** is min 0x10 / max 0x20 (20-40 ms); data length extension
  (251-byte LL payload) is requested on connect.

## Build And Test

Build with the records overlay (protocol v3 supports only the records payload):

```sh
idf.py -B build_v3 -D IDF_TARGET=esp32h2 -D SDKCONFIG=$PWD/build_v3/sdkconfig \
       -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.can-battery-test.defaults" build
```

On a Linux host with GCC, `make -C main/fpga_spi_live/tests test` (ASan/UBSan):

- `test_fpga_link`: CRC, control block, bad-frame rejection, resend overlap, resync,
  32-bit offset wrap, counter accounting, replay of `tests/vectors/fpga_frames.txt`.
- `test_fpga_cfg`: config block bytes + CRC, divisor range, resend/echo/10-try error,
  gen wrap, echo bytes in the link frame.
- `test_link_records`: record decoders, start-byte demux and resync, every encoder
  (golden bytes on the seven-byte header), I2C/SPI segments, the pipeline (order,
  Overflow, refusal, filter, idle flush), the seq rule; replays
  `tests/vectors/v3_records_esp.txt`, `validation/vectors/v3_records.txt` (FPGA
  testbench, when present) and the older `frames_vectors_esp.txt` (when present).
- `gen_v3_notifications --check`: regenerates `tests/vectors/v3_notifications.txt`
  from `v3_records_esp.txt` through the pipeline and requires it to be unchanged.
  `make vectors` rewrites it (`NOTIF_RECORDS=...` to use the FPGA testbench records);
  copy the result to `validation/vectors/v3_notifications.txt`.
  `tests/vectors/mk_v3_records_esp.py` regenerates `v3_records_esp.txt`.

Program both the FPGA image and the ESP32 firmware; building alone does not update
either device.
