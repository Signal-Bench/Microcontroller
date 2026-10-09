# signalbench_board (Charles)

Board support for the SignalBench ESP32-H2 board: LTC2954-1 power button and kill,
BQ24232 charger status, the two status LEDs on the TCA9534 expander, and the BQ27411-G1
fuel gauge. It does not touch BLE, the FPGA link, the LCD or GPIO9 (BOOT).

## Integration (all changes to the application)

* `main/CMakeLists.txt`: `signalbench_board` is added to `PRIV_REQUIRES`.
* `main/main.c`: adds `#include "sbb.h"` and calls `(void)sbb_init();` as the first line of
  `app_main()`, before the console setup and BLE init. Board power and LED safety then
  work even if BLE init fails and returns early.
* **Existing build dirs:** `sdkconfig` is gitignored and the defaults file below is only applied when `sdkconfig` is generated fresh. Anyone with an existing local `sdkconfig` must delete it once (or run `idf.py fullclean`) so the 4 MB flash / large-app partition / console settings take effect.
* `sdkconfig.defaults.esp32h2` (new) sets:
  * 4 MB flash and the 1.5 MB single-app partition table.
  * UART0 as the console, with no secondary USB-Serial-JTAG console.
  * The internal RC as the RTC clock and the main XTAL as the BLE low-power clock. Never
    use an external 32 kHz source: GPIO13/14 carry PB_INT and KILL.
  * Bluedroid.

**The FPGA reader will not start on the real board** until
`CONFIG_SIGNALBENCH_FPGA_SPI_ALLOW_USB_PAD_RECLAIM=y` is set. The board routes the FPGA
SPI pins to GPIO26/27, which are the USB pads. That option belongs to the FPGA owner and
this component leaves it unchanged.

## Pins owned

| GPIO | Net | Use |
|---|---|---|
| 0 / 1 | I2C0 SCL / SDA | 100 kHz, 5.1k external pull-ups. Other users must hold `sbb_i2c_lock()`. |
| 2 | BQ27411 PROG (net BAT_LOW) | Input, no pulls, never driven. |
| 13 | LTC2954 PB_INT | Falling-edge ISR, which only notifies `sbb_task`. |
| 14 | LTC2954 KILL | Input, no pulls (100k pull-up). Driven low only in the power-off path. |

## Behaviour

* **LEDs.** The defaults are P0 = LED_G and P1 = LED_A. Set `CONFIG_SBB_LED_SWAP` if they
  turn out to be reversed on J6.
  * LED_G is solid while running and blinks at 1 Hz in charge-display mode.
  * LED_A follows a priority order:
    1. Charger safety-timer fault (/CHG flashing at about 2 Hz): blinks at 4 Hz.
    2. Charging: solid.
    3. Gauge SOC1 flag set (low battery): blinks at 1 Hz.
    4. Otherwise: off.
* **Short press with USB present.** The board enters charge-display mode (CHGDISP) and does
  not power off. With `CONFIG_SBB_CHGDISP_POWEROFF_ON_USB_OUT` (default y), unplugging USB
  then powers it off.
* **Short press with USB absent.** The board logs `POWEROFF`, blinks LED_G 3 times
  (600 ms), turns the LEDs off and checks USB once more. It then drives KILL low.
  * If the board is still alive after 3 s, KILL is released and the board resumes. This
    happens when it is powered from a bench supply or debugger.
  * Holding the button for about 3 s always forces power off in hardware.
* **Presses that are never seen.** The LTC2954 asserts PB_INT only while its controller is
  ON. A board cold-started from USB alone produces no interrupt on a short press; a hold of
  1 s or more silently turns the controller on. So "short press with USB present → CHGDISP"
  only happens after the board was turned on with the button. Presses within 1 s of boot are
  also ignored, which covers the LTC2954 turn-on blanking window.
* **No cell temperature sensor.** The OT/UT flags and TDIE come from the gauge **die**
  sensor.
* **Gauge absent / phantom cell.** U3's BAT pin is on the cell node (J2.2), which R13 joins to the
  BQ24232 BAT output. So:
  * **No cell, no USB:** the gauge is unpowered and NACKs; this is a normal state. The status line
    prints `NA` for all gauge fields.
  * **No cell, USB present:** the charger's no-battery detection loop (BQ24232 §8.4.1.2) sawtooths
    the cell node between about VLOWV and VRCH, so the gauge **powers up and reports a phantom cell**:
    `BOOT gauge_cfg=WRITTEN`, a wandering VBAT of ~3.0–4.1 V and a meaningless SOC. If the sawtooth
    browns the gauge out, expect `EVT GAUGE_RESET` and reconfiguration, and /CHG edges may trip
    `CHG_FAULT`. None of these readings mean anything without a cell.
  * `I2C_ERR dev=GAUGE` is printed once per state change.
  * Detection is retried every `CONFIG_SBB_GAUGE_RETRY_MS` (5 s). A gauge that appears gets
    its full configuration download.

* **Gauge self-reset while running.** If a poll sees Flags[ITPOR]=1 (and the last configuration
  succeeded), the gauge has reset itself and lost its RAM configuration. The firmware prints
  `SBB EVT GAUGE_RESET flags=0x....`, then re-identifies and reconfigures (a new `BOOT` line).
  A gauge found in CONFIG UPDATE at boot gets a SOFT_RESET first.

## Gauge configuration

The gauge's OTP is unprogrammed, so after a gauge POR its RAM configuration is mostly zero
(SLUUAS7B §6.3). The configuration is written when any of these hold:

* Flags[ITPOR] = 1.
* DesignCapacity() differs from `CONFIG_SBB_GAUGE_DESIGN_CAPACITY_MAH`. The block holding
  Design Capacity is written last, so this also catches a download that a power-off
  interrupted.
* `CONFIG_SBB_GAUGE_FORCE_RECONFIG` is set.

Each 32-byte block is read, patched, written and verified by reading it back. Learned
values (Qmax, Avg I/P Last Run and Delta Voltage) are only written after a fresh POR or while
they are still zero. Every value and its TRM source is listed in `src/sbb_gauge.c`.

**Taper Rate is 260, not TI's typical 100.** This gives a taper current of
1200 mAh / 26 h ≈ 46 mA, which is above the BQ24232 termination current of 41.5 mA max.
Without that, Flags[FC] could never set. A build-time `_Static_assert` enforces it.

## Console contract (do not change; a test procedure parses it)

All of these lines are written with `printf`, so they still appear after
`esp_log_level_set("*", ESP_LOG_NONE)`.

```
SBB t=<s> VBAT=<mV>mV I=<mA>mA SOC=<%>% RM=<mAh>mAh FCC=<mAh>mAh TDIE=<C.d>C CHG=<0|1> USB=<0|1> FLAGS=0x<HHHH> MODE=<RUN|CHGDISP>
SBB t=<s> VBAT=NAmV I=NAmA SOC=NA% RM=NAmAh FCC=NAmAh TDIE=NAC CHG=<0|1> USB=<0|1> FLAGS=0xNA MODE=<..>   (gauge absent)
SBB EVT BOOT gauge_cfg=<WRITTEN|KEPT|FAILED> devtype=0x<HHHH> chem=0x<HHHH> dm=0x<HH> dcap=<mAh>
SBB EVT BTN press | POWEROFF | CHGDISP | CHG_START | CHG_DONE | CHG_FAULT | USB_IN | USB_OUT
SBB EVT I2C_ERR dev=<GAUGE|EXP> err=<esp_err name>
```

* Hex digits are upper-case.
* The status line is printed every `CONFIG_SBB_STATUS_PERIOD_MS` (2 s).
* At boot, an already-present USB or an active charge is reported as `USB_IN` / `CHG_START`.
* `BOOT` is printed once at boot, and again whenever the gauge is (re)detected.
* In Jason's raw hex/binary FPGA console modes, these lines are interleaved with the raw
  dump.

## Host unit test

```
cd test_host && gcc -std=c11 -Wall -Wextra -Werror -I../src test_dm.c ../src/sbb_dm.c -o /tmp/test_dm && /tmp/test_dm
```
