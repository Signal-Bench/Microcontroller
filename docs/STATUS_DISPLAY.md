# SignalBench status TFT

The display is the existing **NHD-2.4-240320CF-BSXV-F Rev1A**, a 240x320
ST7789VI TFT. Use **4-wire, 8-bit SPI**: panel IM0 (pin 14) must be LOW and
IM1 (pin 15) HIGH. Backlight control uses the existing board circuit.
Panel reference: [Newhaven datasheet](https://newhavendisplay.com/content/specs/NHD-2.4-240320CF-BSXV-F.pdf).

```text
+------------------------------+
| BAT:95%            CONNECTED |
|                              |
|           PROTOCOL           |
|                              |
|             CAN              |
|                              |
| FPGA:0X00           MCU:0X00 |
+------------------------------+
```

- Top left: current fuel-gauge percentage; `BAT:--%` when unavailable. At 20%
  and below the value is amber.
- Top right: `CONNECTED` for an active BLE connection, otherwise `OFFLINE`.
  Notification subscription is independent of this indicator.
- Center: the app-selected I2C, SPI, DIO, CAN or UART protocol, or `NONE` before
  selection. A protocol retained by the FPGA across a BLE reconnect stays shown.
- Bottom corners: FPGA and MCU error bytes in hexadecimal, green for zero and
  amber otherwise. Values come from the same status snapshot as BLE packets.
  MCU `FF` means no protocol selected; unknown FPGA status uses its existing
  `80` flag. These values are not fabricated healthy status.

## Board wiring and repaired MOSI path

`main/fpga_spi_live/signalbench_board_pins.h` is the source of truth. No GPIO
numbers from an external pin table are substituted. LCD CS, DC, reset and
backlight use `SB_PIN_LCD_CS`, `SB_PIN_LCD_DC`, `SB_PIN_LCD_RST` and
`SB_PIN_LCD_BL`. Clock and data use the FPGA's existing SPI host and routing.

The BOARD profile keeps MCU MOSI on GPIO22 and leaves GPIO26 as the existing
input with a pull-down. The display driver does not reconfigure GPIO26. On the
F1 repair, the loaded FPGA gateware must forward MOSI onto the LCD data net at
J5.8 **while FPGA CS is HIGH**, including display commands and pixel transfers.
The MCU cannot verify this electrical path through its write-only LCD driver.
An FPGA image that gates forwarding on its own CS will not work for the TFT.

Panel pins are 8 MOSI, 10 SCLK, 11 D/C, 12 /CS and 13 /RES. Panel MISO is not
used; no display reads are issued onto the FPGA's MISO connection. Backlight
control uses the existing transistor through `SB_PIN_LCD_BL`, not a GPIO
supplying LED current. The panel's backlight rating is 100 mA nominal.

## Configuration and startup

The status display defaults on for the BOARD profile on ESP32-H2; the tracked
`sdkconfig.defaults.esp32h2` also enables it. Existing ignored `sdkconfig` files
retain their previous settings: use `idf.py menuconfig` to select the intended
FPGA pin profile and enable **SignalBench status display**.

The local DEVKIT profile is incompatible: its FPGA MOSI pin overlaps LCD_BL.
If display support is explicitly enabled with a conflicting profile, startup
rejects the display before touching those GPIOs; BLE/FPGA setup continues.
BOARD also requires the existing USB-pad reclaim setting and UART console.

- `CONFIG_SIGNALBENCH_DISPLAY_ENABLE`: start the display task.
- `CONFIG_SIGNALBENCH_DISPLAY_SPI_CLOCK_HZ`: defaults to 1 MHz for the FPGA
  forwarding path.
- `CONFIG_SIGNALBENCH_DISPLAY_REFRESH_MS`: defaults to 500 ms between snapshots.
  Drawing time is additional. Updates continue without captured packets.
- `CONFIG_SIGNALBENCH_DISPLAY_ROTATE_180`: rotate the portrait screen if needed.

The shared bus is initialized before the FPGA task starts. The display is a
separate SPI device with its own CS, using ESP-IDF's ST7789 and SPI panel driver.
The low-priority display task sends at most one scanline (480 bytes) at a time,
waits for DMA completion before reusing the buffer, releases the bus and yields
between rows. After the initial screen clear, it only redraws fields whose text
or color changed. A failed update is retried without advancing the cached state.
Backlight stays off until the first complete screen has been drawn.

No full framebuffer, LVGL dependency or changes to the BLE packet/heartbeat
format are required. Drawing uses a built-in text font and one 480-byte scanline.

## Verification

```shell
python main/display_tests/run_tests.py --preview build/display-preview.png
idf.py build
```

To build the tracked BOARD defaults without changing an existing local
`sdkconfig`, use a separate configuration and build directory:

```shell
idf.py -B build/display_check -DSDKCONFIG=build/display_check/sdkconfig build
```

The host test exercises the production renderer: field positions, wire byte
order, all protocols, missing battery data, incremental updates, text erasure,
unchanged frames and recovery after transfer failure. The PNG is generated from
that renderer's RGB565 output, without a separate mock layout.

On hardware, confirm mode straps and MOSI forwarding, then check battery updates
with no FPGA records, BLE connect/disconnect, protocol selection, error changes,
orientation and FPGA stream integrity during screen updates. A successful SPI
write cannot prove that a disconnected or incorrectly strapped panel received it.
