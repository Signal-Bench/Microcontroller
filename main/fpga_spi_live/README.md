# SignalBench FPGA SPI Live Bring-up

This folder is the hardware-facing path for the first FPGA-to-MCU SPI wire test.
It replaces the old generated SPI payload with bytes clocked from the iCE40UP5K
over the board's real-time SPI link.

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
transaction. The default devkit speed is `1 MHz`, with a supported maximum
of `2 MHz` for the FPGA's 24 MHz fabric transmitter.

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

## Raw FPGA SPI Flow

The ESP32-H2 is the master; both FPGA stream images are slaves. The FPGA
continuously queues data and sends raw bytes when the MCU asserts CS and
supplies SCK. The MCU performs one transfer with zero-filled MOSI bytes per
poll. There are no READ requests, ready handshakes, mode commands, headers,
valid-byte counts, ACKs, or command-turnaround waits.

The counter image sends ascending printable ASCII from space through `~`,
then LF. The fixed-message image sends repeating `Hello World!`. Both queue
up to 3 kB/s and pause the synthetic source when the FIFO is full. See
[`SPI_RAW_STREAM.md`](https://github.com/Signal-Bench/fpga-code/blob/fix/spi-stream-reliability/SPI_RAW_STREAM.md).

The default reader uses 1 MHz, 64 bytes every 10 ms (6.4 kB/s of wire clocks).
It retains the ESP32 default sample point and uses two clocks of CS setup/hold.
A mutex protects each SPI transfer. Both FPGA images use the shared fabric
transmitter in `common/spi_raw_tx.v`, which commits FIFO bytes at the eighth
rising SCK edge and loads the next byte only at a byte boundary.

## Byte Preservation

Every received byte is wrapped unchanged, including `00`, `FF`, `2E`
(a period), CR, LF, and sequences resembling the removed packet header.
Nothing is parsed, stripped, or rejected based on byte contents.

When the source FIFO is empty at a byte boundary, the FPGA returns `FF`. Without a
data-ready signal or an agreed frame boundary, idle `FF` cannot be
distinguished from legitimate binary `FF`. Both are retained. Padding dots
can therefore remain in an ASCII view; deleting periods or filtering `FF`
would corrupt general binary data. No new data-ready wiring is added.

If BLE rejects a send, the reader retains that raw read and retries the same
frame and sequence before clocking new data. Congestion therefore stalls the
synthetic FPGA source rather than losing already-read bytes. Output readiness
waits for notifications and a sufficient MTU; disconnected or unready reads
are still drained and counted as `skipped`. This is enqueue retry, not a
phone acknowledgement or recovery from physical MISO errors.

## Output Shape

Each successful SPI read becomes a complete SignalBench frame:

- Eight-byte frame header with an incrementing sequence.
- Transport Type = SPI (`01 01 01`).
- SPI Chip Select = 0 (`20 01 00`).
- SPI Mode = 0 (`21 01 00`).
- SPI Data = the entire raw read (`22 <length> <bytes>`).

Frame size is `19 + read length`: the default 64-byte read produces 83 bytes.
The phone must enable notifications and negotiate ATT MTU at least 86.
MTU and congestion state reset on every connection so a previous peer's MTU
cannot make a new connection appear ready prematurely.
ASCII views should render the SPI Data TLV, not binary frame metadata.

The frame sequence advances after an accepted send or an unready read that
is deliberately discarded. Rejected sends retain the sequence for retry.
It wraps at 65535 and resets on stream restart. Reads are not buffered for
later connections.
BOOT switching remains removed, and changing the active MCU stream sends no
FPGA control traffic. The compatibility API `sb_fpga_spi_live_send_mode()`
returns `ESP_ERR_NOT_SUPPORTED` for valid types without transmitting anything.

## Diagnostics

The console prints RX status on the first successful read and every five
seconds, independently of the phone:

```text
RX reads=1 bytes=64 BLE_frames=0 output_ready=0 spi_err=0 tx_fail=0 skipped=1 sample=20 21 22 23 24 25 26 27
```

`reads` and `bytes` count completed raw SPI transfers. `sample` shows the
first eight bytes of the latest read. `BLE_frames` counts accepted output
frames; `output_ready` indicates a subscriber with sufficient MTU. `tx_fail`
counts rejected enqueue attempts; `skipped` counts reads discarded while the
output is unready. Successful transfers
do not prove that meaningful source data arrived: all-`FF` reads may reflect
an empty transmit path or a wiring/FPGA problem.

Select `CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX` or
`CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY` to bypass BLE packaging
and dump each raw read. Raw binary output is not terminal-friendly.
Enable `CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX` to retain BLE frames
and also print raw reads. Verbose outgoing frame dumps require
`CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS`.

The deprecated ASCII-line, partial-line, ready-handshake, and raw-control
settings are retained for sdkconfig compatibility only and are ignored.

## Build And Test

Run `idf.py build` in the project root. On a Linux/WSL host with GCC, run
`make -C main/fpga_spi_live/tests test` for sanitizer-enabled raw SPI TLV tests.
Tests exercise the production SPI packager with all byte values, all supported
read sizes, all-zero/all-FF reads, sequence wrap, disconnected output, identical
retries after callback failure, size limits, and invalid TLV rejection.

Run `make sim` and `make build` in each FPGA stream directory. Program both
the rebuilt FPGA image and ESP32 firmware to replace the counted protocol;
building alone does not update either device.
