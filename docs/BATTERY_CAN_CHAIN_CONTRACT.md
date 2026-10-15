# Battery-life + CAN chain — interface contract (2026-10-11)

**BLE envelope amendment (2026-10-15):** firmware now emits battery percentage,
FPGA errors, and MCU/app errors as three bytes, followed by the existing TLVs.
See [STATUS_TLV_PACKET_FORMAT.md](STATUS_TLV_PACKET_FORMAT.md). Transport Type
is the first TLV; magic/version/sequence/total length are removed. This supersedes
the v1 envelope below. Data TLV values, timestamps, and FPGA SPI framing remain
unchanged. Standalone battery/link-statistics packets and final shutdown battery
reports were test traffic and are no longer sent. Battery capacity is carried
only in data-packet prefixes. The battery-life reporting sections below describe
the retired test workflow; the visualizer still reads its archived captures.

Chain: CAN bus → P1.1/P1.2 → U15 TCAN330 (receive-only) → FPGA_CAN_RX (U7 pin 27)
→ FPGA CAN decoder → framed SPI link → ESP32-H2 → BLE "BenchTop" → Windows visualizer.
Purpose: decoded-CAN streaming load during a battery run-down test that ends with a
firmware SOCF shutdown. All work is LOCAL (no git push, no flashing without Charles).

## 1. FPGA (iCE40UP5K-SG48, U7) — board pins (live netlist, altium_audit/LIVE/netlist.csv)

| Signal | FPGA pin | Notes |
|---|---|---|
| clk_12 | 44 (IOB_3b_G6, global) | Y1 12 MHz osc via U4 2Y; measured 12.000 MHz at bring-up |
| can_rx | 27 (IOT_38b) | FPGA_CAN_RX from U15 RXD. Input only |
| spi_sck | 20 (RT_SCK) | from ESP GPIO10 (shared with LCD SCK). Input |
| spi_cs | 47 (RT_CSn) | from ESP GPIO27, active low. Input |
| spi_mosi | **48** (FPGA_IRQn) | defect F1 workaround: pad 18 (RT_MOSI) is dead; ESP drives GPIO22 → pin 48. Input |
| spi_miso | 46 (RT_MISO) | to ESP GPIO11. The ONLY output the design drives besides RGB0-2 (39/40/41, unconnected) |

Every other pin: leave unused (no drive). Pin 16 (FT_SSn) must NOT be driven.

Design = partner `Signal-Bench/fpga-code`:
- `can_sniffer/` (main): can_bit_timing.v, can_crc15.v, can_frame_fsm.v, record packer
  → 20-byte record (format below). 12 MHz, 12 tq/bit, BRP=0 → 1 Mbit/s (`1 MHz/(BRP+1)`).
- `spi_frame_stream/` (branch feat/spi-frame-stream): logic SPI slave, framed + acked +
  CRC-16 link, SPRAM buffer. Replace its fake sensor with the CAN record stream.
  Each 20-byte record = 10 × u16 samples, sample k = record[2k] | (record[2k+1] << 8).
  The link sends samples little-endian, so the record bytes appear on MISO in their
  original order (0xAA first).
  A record is pushed atomically (all 10 samples or none; drop whole records when full).
  Link protocol unchanged from spi_frame_stream/README.md (A5 5A 01 frame, 0x5C control
  block, CRC-16/CCITT-FALSE).

### CAN record (20 bytes, from can_sniffer.md)
```
0      0xAA
1      flags {ide, rtr, overload, ack_ok, crc_ok, err[2:0]}  (bit7..bit0)
2-5    identifier, 29 bits right-justified, BIG-endian
6      {dropped, 3'b000, dlc[3:0]}
7-14   data[0..7] left-justified
15-18  timestamp, bit times since FPGA reset, BIG-endian, latched at SOF
19     0x55
```
err: 0 none, 1 stuff, 2 crc, 3 form, 4 ack, 5 unattributed, 6 stuck-dominant.

## 2. ESP32 → BLE

Unchanged: device "BenchTop", existing service/characteristic UUIDs in main/main.c, SB
frame = 8-byte header (0x53 0x42, ver 0x01, flags, seq, TLV length) + TLVs
(TRANSPORT_DECODING_REFERENCE.md). Unknown TLV types MUST be skipped by receivers.

### Decoded CAN SB frame
TLV 0x01 Transport = 0x03 (CAN), then one or more record groups, each starting with 0x40:

| TLV | Len | Content |
|---|---|---|
| 0x40 CAN ID | 4 | identifier, **little-endian** (existing spec) |
| 0x41 CAN DLC | 1 | 0..8 |
| 0x42 CAN Data | dlc | payload bytes (omitted if dlc = 0 or RTR) |
| 0x43 CAN Status (NEW) | 2 | byte0 = FPGA flags byte verbatim; byte1 bit0 = record `dropped`, bit1 = link dropped since previous SB frame |
| 0x44 CAN Timestamp (NEW) | 4 | FPGA timestamp, bit times, little-endian |
| 0x03 Overflow | 2 | (existing) records dropped, LE, when nonzero |

### Battery SB frame (NEW), every 5 s and once more immediately before SOCF shutdown
TLV 0x01 Transport = 0x10 (System, NEW), then:

| TLV | Len | Content (all little-endian) |
|---|---|---|
| 0xB0 Battery Status | 16 | u32 uptime_ms, u16 vbat_mV, i16 current_mA (+ = charging), u8 soc_pct, u16 rm_mAh, u16 fcc_mAh, u16 gauge_flags, u8 state |

state: 0 normal, 1 SOC1 low, 2 SOCF → shutting down now, 3 on USB, 0xFF gauge invalid.
Fields the gauge could not read: 0xFFFF / 0x7FFF / 0xFF.

### SOCF shutdown (signalbench_board)
On battery only (USB absent): Flags[SOCF] set on 2 consecutive valid gauge reads →
`EVT SOCF_SHUTDOWN vbat=... soc=...` on console, send Battery frame with state 2, wait
up to 1 s for BLE to flush, then kill_power(). With USB present: never kill; log only.

## 3. Windows visualizer
Python 3 + bleak on the Windows host (WSL has no Bluetooth). Scan "BenchTop", subscribe,
parse SB frames, live plots (VBAT, I, SOC vs time; CAN frames/s, error counts, drops;
latest frames table), continuous CSV logs (battery.csv, can.csv) flushed per row,
auto-reconnect, records the time of the final state-2 frame and of BLE loss. Replay mode
from a captured file for testing without hardware.

## 4. UART sniffer (added 2026-10-11) — runs IN THE SAME bitstream as CAN

Front end: U13 dual RS-232 receiver (receive-only, output is normal TTL UART polarity,
idle high). Two channels sniff both directions of one serial link:

| Channel | Connector | FPGA pin | Net |
|---|---|---|---|
| 0 | P1.7 RS232_RX_IN  | 23 (IOT_37a) | FPGA_RS232_RX_OUT |
| 1 | P1.8 RS232_TX_IN  | 25 (IOT_36b) | FPGA_RS232_TX_OUT |

Both are FPGA inputs only. Format 8-N-1, LSB first. Baud = Verilog parameter
`UART_BAUD`, default 115200, derived from the 12 MHz oscillator with ≥16× oversampling,
mid-bit majority sampling, start-bit validation, framing-error (stop bit low) and break
(≥ one full frame of zeros) detection.

### UART record on the link (8 bytes = 4 u16 samples, pushed atomically)
```
0   0xC5 start marker
1   flags {chan, framing_err, brk, dropped, 4'b0000}  (bit7..bit4)
2   data byte (0x00 on break)
3-6 timestamp, microseconds since FPGA reset, BIG-endian, latched at start-bit edge
7   0x5A end marker
```
CAN records (0xAA…0x55, 20 bytes) and UART records (0xC5…0x5A, 8 bytes) are interleaved
in arrival order in the one link buffer. Records are atomic, so alignment is kept by
length-by-marker; the ESP resyncs (scan for a marker whose matching end marker is at the
right offset) only after a CRC/link error. `dropped` = at least one record of ANY type
was lost before this one. Shared drop accounting with CAN is fine.

### UART SB frame over BLE
TLV 0x01 Transport = 0x04 (UART), TLV 0x50 Baud (u32 LE, from the ESP Kconfig that
matches the FPGA build), then one or more run groups, each starting with 0x52:

| TLV | Len | Content |
|---|---|---|
| 0x52 UART Channel (NEW) | 1 | 0 = P1.7 RX_IN, 1 = P1.8 TX_IN |
| 0x54 UART Timestamp (NEW) | 4 | µs timestamp of the first byte in the run, LE |
| 0x51 UART Data | n | consecutive bytes from that channel (a run ends on channel change, error, gap > 10 byte-times, or packet full) |
| 0x53 UART Status (NEW) | 1 | bit0 framing error on last byte of run, bit1 break, bit2 dropped |

0x53 is emitted only when nonzero. Visualizer: per-channel terminal-style text view
(hex + printable ASCII), bytes/s per channel, framing/break/drop counters, uart.csv
(one row per run: time, chan, ts_us, hex, ascii, status).

## 5. All board transceivers (amendment 2026-10-11, SUPERSEDES the 1-bit chan in §4)

The bitstream covers every receiver on the board: CAN (U15, §1), RS-232 ×2 (U13, §4),
and RS-485 (U14, half-duplex, receive-only, RO → FPGA_RS485_RX, **FPGA pin 26 (IOT_39a)**,
P1.3 A / P1.4 B). RS-485 is decoded as UART channel 2 (8-N-1).

| UART chan | Source | FPGA pin | Baud parameter (default) |
|---|---|---|---|
| 0 | RS-232 P1.7 RX_IN | 23 | `UART0_BAUD` (115200) |
| 1 | RS-232 P1.8 TX_IN | 25 | `UART1_BAUD` (115200) |
| 2 | RS-485 P1.3/P1.4 | 26 | `UART2_BAUD` (115200) |

UART record byte 1 is now: `{chan[1:0], framing_err, brk, dropped, 3'b000}` (bit7..bit0).
chan 3 is reserved.

BLE: 0x52 UART Channel value 0/1/2 as above. **0x50 Baud moves inside each run group**
(right after 0x52), because channels can differ; a top-level 0x50 is no longer emitted.
ESP Kconfig: one baud per channel, matching the FPGA build. Visualizer: three channel
views (label "RS-232 RX (P1.7)", "RS-232 TX (P1.8)", "RS-485 (P1.3/4)"), counters per
channel, uart.csv gains the channel label column.

Probe inputs PROBE1-8 (P1.9-16) are out of scope for this build.

## 6. Baud (Charles, 2026-10-11)
UART is **9600 baud**. Defaults become UART0_BAUD = UART1_BAUD = UART2_BAUD = 9600, 8-N-1,
in both the FPGA parameters and the ESP Kconfig (RS-485 assumed 9600 too until told otherwise).
