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

* **States.** Charles's scheme (2026-10-10):
  * **Battery only, off:** both LEDs dark (no +3V3 without the LTC2954).
  * **RUN:** button ring (LED_G) solid.
  * **CHGDISP = "looks off" on USB:** ring dark. USB5V turns Q8 on, which holds the
    system rail up in parallel with the LTC2954 (R67 → Q8 → GATE_DRV → Q6), so with
    USB in the board can never really be off. The firmware presents off instead.
  * **Boot with USB present** starts in CHGDISP: the rail came up from USB, not the button.
    If USB has gone by the first expander poll and the board is still alive, it switches to RUN.
* **Amber (LED_A), same in RUN and CHGDISP:**
  1. Charger safety-timer fault (/CHG flashing at about 2 Hz): blinks at 4 Hz.
  2. USB in, charging: blinks at 1 Hz.
  3. USB in, charge complete: solid (`CHG_DONE`, printed once per latch). Set by the /CHG
     release at termination, or from the gauge (VBAT ≥ 4.05 V) once USB and /CHG-high have
     both been stable for 10 s, which covers a reset with USB long in. A /CHG release only
     counts if the gauge agrees (VBAT ≥ 4.10 V, I ≤ 100 mA): pulling the cell mid-charge also
     releases /CHG with USB in. A silent gauge (no cell) clears it. /CHG does not
     re-assert on a top-up recharge (SLUS821J Table 4), so it clears only on USB out, a
     charger fault, or VBAT < 3.9 V. A "full" cell below 3.9 V on USB is the no-cell phantom,
     so the gauge is then ignored for this until USB out.
  4. Battery only, gauge SOC1 (low battery): blinks at 2 Hz (faster than charging, slower than a fault).
  5. Otherwise: off.
* **Button.** PB_INT falls 32 ms into every press and follows the button until release or
  the LTC2954 forced off (~3.1 s: 64 ms + C55 470 nF × 6.4 s/µF). The edge only starts a
  press; it is **classified on release**, so a hold is never mistaken for a tap.
  * **Tap (released before 2 s):**
    * CHGDISP → `WAKE`, RUN, ring solid.
    * RUN, USB absent → `POWEROFF`, ring blinks 3 times (600 ms), then KILL once USB has been
      absent for 1 s. If the board is still alive 3 s later, KILL is released and it resumes
      (looks off if USB is what kept it alive, RUN otherwise).
    * RUN, USB present → `POWEROFF`, ring blinks 3 times, then `CHGDISP`. KILL is not asserted,
      so the LTC2954 stays on and the next tap still produces PB_INT.
    * Presses during the blink or the kill wait are discarded.
  * **Remote (BLE `POWER_OFF`, `sbb_request_power_off()`):** `BTN REMOTE_OFF`, then exactly
    the RUN-mode tap path above, whatever `CONFIG_SBB_POWEROFF_ON_SHORT_PRESS` says. In
    CHGDISP it does nothing. It is picked up by `sbb_task` from its top-level loop (within 50 ms,
    or after a running gauge sequence finishes, never in the middle of one). A request while
    one is pending or running, or while any power-off path (tap, hold, SOCF, USB-out) is in
    progress, gets `ESP_ERR_NOT_FINISHED`.
  * **Hold (still pressed at 2 s), RUN:** `HOLD_OFF`, ring off immediately, no blink. USB
    present → `CHGDISP`; battery → KILL. In CHGDISP a hold does nothing.
  * **CHGDISP, USB unplugged:** `POWEROFF` and KILL (after the same 1 s confirmation), no
    second blink.
  * Turn-on from battery needs a hold of ~0.56 s (32 ms + C54 82 nF × 6.4 s/µF ≈ 557 ms).
* **Presses that are never seen.** The LTC2954 asserts PB_INT only while its controller is
  ON. Two ways to end up looking off with it OFF: USB plugged into an off board, and a
  ≥ 3.1 s hold while on USB. There the first press is invisible: a tap does nothing, and a
  ~0.56 s hold turns the controller on silently. **To wake from looking off: tap; if nothing
  happens, hold ~0.6 s, release, then tap** (accepted 2026-10-10). Presses within 1 s of boot
  are ignored (LTC2954 turn-on blanking). Any reset while on USB (flash, panic, watchdog,
  brown-out) comes back looking off.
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

Those three exit with SOFT_RESET (initial OCV + resimulation). Otherwise every block is read
back and diffed against the table at boot; any difference ("drift", e.g. a firmware update
that changed a threshold) is rewritten in place and exits with **EXIT_RESIM (0x0044)**: no new
OCV measurement, so a settings change neither takes an OCV under load nor disturbs learning.

Each 32-byte block is read, patched, written and verified by reading it back. Learned
values (Avg I/P Last Run and Delta Voltage) are only written after a fresh POR or while
they are still zero. **Qmax** follows the same rule: it is seeded with
`CONFIG_SBB_GAUGE_QMAX_SEED_MAH` (950 mAh) only after a gauge POR or while zero, so a learned
Qmax is never overwritten. (Update Status bit 0 is not used: it can stay 0 after a Qmax update,
and reseeding on it reverted learned Qmax at every boot - fixed 2026-10-13.) Every value and its TRM source is listed in
`src/sbb_gauge.c`.

**R_a RAM is seeded with TI's -G1A table** (102,102,99,107,72,59,62,63,53,47,60,70,140,369,588
mOhm, SLUUAC9A p.48, x `CONFIG_SBB_GAUGE_RA_SEED_PCT`). This part's OTP has no R_a default, so
R_a RAM reads all zero, and Ra cannot learn up from zero (New Ra <= Ra_old x Max Res Factor / 10,
SLUUAS7B p.40). Entries are written only while zero. R_a NVM (88) rejects RAM-mode writes, and a
SOFT_RESET reloads RAM from it, so every full configuration is followed by one in-place
EXIT_RESIM pass that re-seeds the table.

**Current thresholds are set for this board's light load** (Kconfig, 0.1 h rate units):
Dsg 600 and Chg 600 (20 mA at 1200 mAh), Quit 1000 (12 mA). TI's Typical 167/100/250
(72/120/48 mA) sit above the 39-42 mA the board draws in RUN, so on 2026-10-12 the gauge
never detected the discharge, took OCVs under load and learned nothing, and the charge taper
dropped into RELAX before Flags[FC] could set. Build-time asserts keep Quit below the Dsg/Chg
thresholds and the taper current, and above the 5 mA deadband.

**Taper Rate is 260, not TI's typical 100.** This gives a taper current of
1200 mAh / 26 h ≈ 46 mA, which is above the BQ24232 termination current of 41.5 mA max.
Without that, Flags[FC] could never set. A build-time `_Static_assert` enforces it.

## Console contract (do not change; a test procedure parses it)

All of these lines are written with `printf`, so they still appear after
`esp_log_level_set("*", ESP_LOG_NONE)`.

```
SBB t=<s> VBAT=<mV>mV I=<mA>mA SOC=<%>% RM=<mAh>mAh FCC=<mAh>mAh TDIE=<C.d>C CHG=<0|1> USB=<0|1> FLAGS=0x<HHHH> MODE=<RUN|CHGDISP>
SBB t=<s> VBAT=NAmV I=NAmA SOC=NA% RM=NAmAh FCC=NAmAh TDIE=NAC CHG=<0|1> USB=<0|1> FLAGS=0xNA MODE=<..>   (gauge absent)
SBB EVT BOOT gauge_cfg=<WRITTEN|KEPT|FAILED> devtype=0x<HHHH> chem=0x<HHHH> dm=0x<HH> dcap=<mAh> why=<por|marker|force|drift|none>
SBB EVT LEARN upd=0x<HH> qmax=<raw> qmax_mah=<mAh> ctrl=0x<HHHH> qmax_up=<0|1> res_up=<0|1> vok=<0|1> rup_dis=<0|1>
SBB EVT LEARN_RA <r0>,...,<r14>             (R_a RAM, 2^-10 ohm; both at gauge boot and every CONFIG_SBB_GAUGE_LEARN_DUMP_S, default 300 s)
SBB EVT LEARN read_failed err=<esp_err name>
SBB EVT BTN press | POWEROFF | CHGDISP | WAKE | HOLD_OFF | CHG_START | CHG_DONE | CHG_FAULT | USB_IN | USB_OUT
SBB EVT BTN REMOTE_OFF                      (BLE POWER_OFF command, sbb_request_power_off(); then the same lines as a
                                             RUN-mode tap: POWEROFF, then CHGDISP on USB; nothing more in CHGDISP)
SBB EVT I2C_ERR dev=<GAUGE|EXP> err=<esp_err name>
SBB EVT SOCF_SHUTDOWN vbat=<mV> soc=<%>      (battery only: Flags[SOCF] on 2 consecutive valid reads;
                                             kill_power(); an optional test sink can send a final report)
SBB EVT SOCF_USB vbat=<mV> soc=<%> - USB present, not powering off   (once per SOCF episode)
```

* Hex digits are upper-case.
* The status line is printed every `CONFIG_SBB_STATUS_PERIOD_MS` (2 s).
* At boot, an already-present USB or an active charge is reported as `USB_IN` / `CHG_START`,
  and a USB boot as `CHGDISP`.
* `BOOT` is printed once at boot, and again whenever the gauge is (re)detected.
* In Jason's raw hex/binary FPGA console modes, these lines are interleaved with the raw
  dump.

## Host unit test

```
cd test_host && gcc -std=c11 -Wall -Wextra -Werror -I../src test_dm.c ../src/sbb_dm.c -o /tmp/test_dm && /tmp/test_dm
```
