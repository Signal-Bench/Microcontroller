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
transaction. The current devkit bring-up speed is `4 MHz`.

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

## Tomorrow's Line Protocol

The bring-up reader assumes the FPGA returns an ASCII byte stream while the MCU
clocks reads. A line is emitted when the MCU sees `LF` or `CR`; if no newline
arrives, a partial line is emitted after the idle flush timeout.

Idle fill bytes are ignored:

- `0x00`
- `0xFF`

The MCU performs an explicit ready handshake before reading. Commands and
responses use separate SPI transactions because the slave cannot answer a byte
before it has received it:

```text
MCU -> FPGA: 53 42 A5 5A
FPGA -> MCU: 53 42 4F 4B
```

That response decodes as `SBOK`. For bring-up, the handshake is tolerant by
default: if the response is absent or different, firmware logs it and continues
reading raw line bytes. Set `CONFIG_SIGNALBENCH_FPGA_SPI_REQUIRE_HANDSHAKE=y` to
make the reader wait until the FPGA acknowledges readiness.

The default SPI clock is 2 MHz. The iCE40 hard-SPI bring-up designs route the
hard block through general-fabric pins and recommend validating at 1-2 MHz
before increasing the clock toward the 10 MHz integration limit.

On ESP32-H2, the SPI device uses the driver's default receive sample point and
one clock of CS setup/hold time. An explicit phase-1 override was tested and
removed after hardware captures showed substantially more one-to-zero MISO
errors. Reads run every 10 ms, giving the 64-byte reader 6.4 kB/s of nominal
capacity and comfortable headroom over the 3 kB/s FPGA test source.

Optional capture mode command:

```text
MCU -> FPGA: 53 42 4D <transport>
FPGA -> MCU: 53 42 41 <transport>
```

The current `spi_counter_stream` bring-up image temporarily maps `SPI` (`01`)
to ascending printable ASCII and `DIO` (`02`) to `Hello World!`. Mode selection
succeeds only when the matching ACK is found in the follow-up response read.
The MCU leaves a short turnaround interval between the command and response
transactions and retries a mode command up to three times.

For temporary bring-up, each debounced BOOT-button press toggles between those
two test patterns without changing the active ESP-side SPI stream. Replace this
hook with the production five-protocol selector when those capture engines are
implemented in the FPGA.

## Raw Console Dump

Set `CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_HEX=y` to print each SPI
read directly to the console as hexadecimal bytes. This is a diagnostic
bring-up setting; it emits all MISO bytes from each 64-byte read every `10 ms`,
including idle values like `00` and `FF`, and skips the optional ready/mode
control transfers.

For capture tooling, `CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_OUTPUT_RAW_BINARY=y`
writes the SPI RX bytes directly to stdout. Binary mode is intentionally not
terminal-friendly.

## Output Shape

Each completed line becomes the existing SignalBench BLE frame:

- `Transport Type` = `SPI`
- `SPI Chip Select` = `0`
- `SPI Mode` = `0`
- `SPI Data` = the ASCII line bytes, without the newline

The app-side decoder can continue using `TRANSPORT_DECODING_REFERENCE.md`; the
only practical change is that `SPI Data` is now live line data instead of the old
synthetic pattern.

The production configuration uses decoded output without raw console mirroring.
The line decoder packages SPI data into BLE notification frames without
converting every SPI read or outgoing frame to hex. Enable
`CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS` only when periodic statistics and
outgoing frame hex dumps are needed during development.

`CONFIG_SIGNALBENCH_FPGA_SPI_PRINT_ASCII` prints completed FPGA ASCII lines in
decoded mode without enabling raw hex conversion, frame dumps, or statistics.

When raw console dump mode is selected, the line decoder and BLE SPI frames are
bypassed so the terminal output is just the SPI read data after app startup.

Set `CONFIG_SIGNALBENCH_FPGA_SPI_CONSOLE_MIRROR_RAW_HEX=y` with decoded output
to keep BLE notification frames enabled while also printing every raw SPI RX
read to the terminal as hexadecimal bytes.
