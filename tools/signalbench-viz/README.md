# SignalBench CAN/UART visualizer and battery-test replay (Windows, BLE)

Current live firmware sends battery percentage and FPGA/MCU error bytes in the
five-byte header of each data packet: `[battery] [FPGA errors] [MCU errors]
[protocol] [value byte length]`, followed only by captured bus bytes.
The default Captured values view shows hex/ASCII and logs `values.csv`.
IDs, baud, channels, timestamps and other metadata are omitted from current packets. The error-bit assignments
from `message.txt` are decoded into descriptions in the top bar and event log;
MCU `FF` remains "no data type protocol received". Standalone battery and battery-plus-link-statistics
packets are retired. See [the current format](../../docs/STATUS_TLV_PACKET_FORMAT.md).
Battery voltage/current plots, SOCF timing, and battery-run summaries below
apply to archived test captures that contain the old Battery TLV. Live prefix
capacity and error indicators appear in the top bar, CSV rows, and summary.

The archived-capture views implement CONTRACT.md sections 3 to 5: CAN, plus UART sniffing on RS-232 RX (P1.7), RS-232 TX
(P1.8) and RS-485 (P1.3/4). Connects to BLE device `BenchTop`, subscribes to
characteristic `00000011-5f88-1eb5-3d4a-427c9f2bd15a` (service `...0010-...`, same UUIDs as
`firmware/integration/main/main.c` and `validation/tools/sbt.py ble`), parses SB frames
(CONTRACT.md sections 2, 4 and 5), plots VBAT / current / SOC / CAN frames per second / UART
bytes per second against elapsed time, and logs everything to CSV.

WSL has no Bluetooth, so this runs on the **Windows host**. The deployed copy is at
`C:\Users\Charles\signalbench-viz\`, with its venv in `.venv` (Python 3.14.6, bleak 3.0.2,
matplotlib 3.11.2).

## Run it

Double-click `C:\Users\Charles\signalbench-viz\run.bat`. That is live mode: scan, connect,
plot, log, and reconnect automatically.

From a `cmd` prompt:

```bat
cd /d C:\Users\Charles\signalbench-viz
run.bat --capture auto                                   :: live, and save raw packets to <run>\raw.jsonl (recommended for the real run)
.venv\Scripts\python.exe app.py --capture auto           :: same, without run.bat
.venv\Scripts\python.exe app.py --no-gui --capture auto  :: live, console only (status line every 10 s)
.venv\Scripts\python.exe app.py --address AA:BB:CC:DD:EE:FF   :: skip the name scan
```

To replay without hardware:

```bat
.venv\Scripts\python.exe make_synthetic.py synth.jsonl
.venv\Scripts\python.exe app.py --replay synth.jsonl                 :: GUI, 60x speed
.venv\Scripts\python.exe app.py --replay synth.jsonl --speed 600     :: faster
.venv\Scripts\python.exe app.py --replay synth.jsonl --no-gui        :: headless: write CSVs, print summary
.venv\Scripts\python.exe app.py --replay runs\run_...\raw.jsonl      :: replay a real capture
.venv\Scripts\python.exe csv2replay.py runs\run_... slice.jsonl --range 200:260   :: rebuild a replay from a run's CSVs
.venv\Scripts\python.exe app.py --replay tests\fixtures\real_gm6020_slice.jsonl --packet-format legacy  :: real GM6020 bus, 2026-10-11
```

To stop, close the window or press Ctrl+C in no-GUI mode. The summary is printed to the
console and written to the run folder either way.

## Output: `runs\run_YYYYmmdd_HHMMSS_{live|replay}\`

Every CSV row is flushed as soon as it is written, so a crash or power cut loses at most the
row being written.

| File | Content |
|---|---|
| `values.csv` | Current packets: host_time, elapsed_s, protocol, nbytes, hex, ascii; one row per packet including empty defaults, plus header status columns |
| `battery.csv` | Archived captures only: host_time, elapsed_s, sb_seq, uptime_ms, vbat_mV, current_mA, soc_pct, rm_mAh, fcc_mAh, gauge_flags, state, state_name. Fields the gauge could not read (0xFFFF / 0x7FFF / 0xFF) are left **empty**. |
| `can.csv` | Archived captures only: one row per CAN record: id_hex (3 hex digits for standard IDs, 8 for extended), ext, rtr, dlc, data_hex, fpga_flags, ack_ok, crc_ok, overload, err + err_name, rec_dropped, link_dropped, fpga_ts_bits, **ts_unwrapped**, sb_overflow |
| `uart.csv` | Archived captures only: one row per UART run: host_time, elapsed_s, sb_seq, chan, chan_label (`RS-232 RX (P1.7)` / `RS-232 TX (P1.8)` / `RS-485 (P1.3/4)`), ts_us, **ts_us_unwrapped**, nbytes, hex, ascii (non-printables shown as `.`), status, framing_err, break, dropped, baud |
| `events.csv` | run_start, connect / disconnect (with address and MTU), uart_baud (the first baud seen per channel, and any change), `socf_shutdown` (each state-2 frame), `socf_aborted` (a later battery frame with state other than 2, such as USB plugged in), `device_reboot` (uptime_ms went backwards), `ble_lost_final` (first disconnect after the SOCF frame), parse_error (first 1000), notes, run_end |
| `summary.txt` / `summary.json` | Run start, SOCF frame time, final BLE loss, runtime h:mm:ss, device uptime at SOCF, start and end VBAT/SOC, and counts |
| `raw.jsonl` | Only written with `--capture auto`: every notification as `{"t","ev":"rx","hex"}`, plus connect/disconnect lines. Pass it to `--replay`. |

Values and archived Battery/CAN/UART CSVs also include `packet_index`, `battery_pct`, `fpga_errors`,
and `mcu_errors` from the status prefix. Error values are decimal bitmasks;
unavailable battery capacity is empty. Current packets use `values.csv` with no `sb_seq` column:
`packet_index` is a local receive counter, not a transmitted sequence number.
The summary includes the latest prefix values, and `packet_status` events log
changes. New raw capture entries include `packet_format` outside the wire bytes
so replay can distinguish current packets from archived headers.

The summary's **runtime** runs from the first battery frame to the SOCF frame. If no SOCF
frame arrives, it runs to the final BLE loss instead, and failing that to the last battery
frame. The summary names which basis it used. `device_uptime_at_socf` is the board's own
`uptime_ms` from the state-2 frame. That figure is the true on-battery time when the board
boots on battery at the start of the test.

## Timestamps and SOCF edge cases

- **Timestamp wrap:** the FPGA timestamps are u32 and wrap every ~71.6 min (CAN bit times
  at 1 Mbit/s, UART µs), so a 6 h run wraps about 5 times. `ts_unwrapped` and
  `ts_us_unwrapped` extend them to 64 bits. CAN and UART unwrap separately, because they are
  separate timebases.
- **How the unwrap works:** the step between samples is read modulo 2^32 as a signed value,
  so jitter is not mistaken for a wrap. Wraps hidden inside a BLE outage longer than one
  period are recovered from host time. Both unwrappers restart when a battery frame shows
  `uptime_ms` going backwards (a reboot). The summary reports the wrap counts and reboots.
  This assumes CAN runs at 1 Mbit/s. At another bit rate the hidden-wrap recovery would be
  off, but ordinary wraps would still unwrap correctly.
- **Aborted shutdown:** a state-2 frame is the end of the run only if no later battery frame
  contradicts it. If one arrives with a different state, `socf_aborted` is logged, the SOCF
  time is cleared (along with any "final" BLE loss), and the red marker is removed. The next
  state-2 frame becomes the candidate end of the run.

## What the window shows

- **Top bar:** the connection badge (SCANNING, CONNECTING, CONNECTED, RECONNECTING,
  DISCONNECTED, NOT FOUND or BT ERROR), the time since the last packet, battery
  percentage and FPGA/MCU error bytes when available, and the run folder.
- **Protocol picker (left):** Captured values (current packets) | CAN (archive) | RS-232 RX (P1.7) | RS-232 TX (P1.8) | RS-485 (P1.3/4) |
  Battery. Each row has an activity LED (green means data in the last 1.5 s, amber means new
  errors in the last 2 s) and live counts. Clicking a row shows that protocol. **Every
  protocol is parsed and logged all the time; only the selected view is rendered.**
- **CAN view:**
  - **ID table (PCAN-View style):** ID, std/ext, DLC, the latest data bytes (a changed byte
    is highlighted for 0.5 s), count, rate/s, mean period and jitter in ms, error count, and
    the decoder that applies.
    - Period and jitter come from FPGA timestamps over the last 512 frames of that ID, not
      from host time.
    - Click an ID to select it.
  - **Side panel:** frames/s, bus load, error records by type, the FPGA ack/crc/overload
    flag counts, and drops.
    - Bus load is the exact on-wire bits per second at 1 Mbit/s, including stuff bits
      computed from the real CRC-15.
  - **Sub-tabs** below the table share one window selector: last 10 s, last 60 s or full run.
    - **Bytes:** each data byte of the selected ID over time, with on/off per byte.
    - **Field:** a field from the selected ID: start byte, length 1–4, endianness, signed,
      and scale/offset.
    - **GM6020 decoded:** for every RoboMaster GM6020 ID present, angle in degrees, rpm,
      torque current, temperature, and the per-motor voltage/current commands.
      - Feedback IDs are 0x205–0x20B (motor = ID − 0x204).
      - Command IDs are 0x1FF/0x2FF (voltage) and 0x1FE/0x2FE (current), each carrying
        4 int16 BE slots.
    - **Bus rate/load:** frames/s and bus load % over the run.
- **UART views (one per channel):**
  - A terminal with ASCII (escaped `\r \n \xNN`), hex or mixed display.
  - Timestamps on/off, pause, autoscroll and clear.
  - **Packet splitting by inter-byte gap:** runs closer together than the gap (default 5 ms,
    measured on the FPGA µs clock) are joined, and each packet gets its own line with the
    host time, Δt since the previous packet and its length.
  - `<FRAMING>`, `<BREAK>` and `<DROPPED-BEFORE>` markers appear in red.
  - A bytes/s plot shows framing/break/drop markers, and the counters show baud, bytes,
    runs, framing, break and drops.
- **Battery view:** VBAT, current and SOC plots, with the SOCF marker removed if the shutdown
  is aborted, plus the live run summary.

### Performance (6+ h, 1500+ frames/s)

- **Off the Tk thread:** the BLE thread only enqueues notifications. A worker thread drains
  the queue in batches into the Pipeline (parse, CSV, per-ID stats, ring buffers) under a
  lock. The Tk thread takes the lock for about 2 ms at 5 Hz, renders only the selected view,
  and redraws plots at 2 Hz.
- **Measured on Windows with the real GM6020 data at 1543 frames/s:**
  - The pipeline handles about 28,000 records/s, roughly 5% of a core at 1500 frames/s.
  - A GUI tick has a median of 2.4 ms. A tick that redraws plots peaks around 110 ms.
- **Bounded memory:**
  - Up to 512 IDs get statistics. Records for IDs beyond that are counted, not tracked.
  - The first 32 IDs keep plot history: the last 10,000 samples at full resolution, plus
    4,000 to 8,000 decimated samples covering the whole run. That is about 300 KB per ID,
    fixed.
  - Rate series are capped at 4,000 buckets.
  - Each UART channel keeps its last 20,000 runs, and its terminal holds up to 5,000 lines.

## Parser rules (`sb_parse.py`, pure, standard library only)

- Live BLE uses `[battery] [FPGA errors] [MCU errors] [protocol] [value length]`,
  then exactly that many captured bytes, with no inner TLV tags or metadata.
  The maximum packet size is 244 bytes. See
  [the current wire format](../../docs/STATUS_TLV_PACKET_FORMAT.md).
- There is no magic/version/sequence in current packets. Protocol `FF` requires
  MCU error `FF` (no data type protocol received), but permits a real length
  and captured values. The Captured values view and `values.csv` retain these
  unknown-protocol bytes too; tag-looking bytes remain verbatim.
  Sequence-gap statistics apply only to archived packets with sequences.
- Replay also accepts archived SB v1 and v2 formats. V1 has an eight-byte
  header and required Transport TLV; v2 has a seven-byte header with transport
  and flags in metadata, and no Transport TLV. Both start `53 42`.
- Replay defaults to automatic detection and honors format labels in new raw
  captures. For ambiguous unlabelled files use `--packet-format status` or
  `--packet-format legacy`. Explicit selection overrides capture labels.
- For archived packets only, a CAN record group starts with 0x40, followed by 0x41/0x42/0x43/0x44. The parser checks
  that the data length equals the DLC, or is 0 for RTR. A DLC of 9 to 15 is accepted with
  8 data bytes.
- Archived Battery 0xB0 is 16 bytes, unpacked as `<IHhBHHHB`.
- An archived UART run group starts with 0x52 (channel). 0x50 baud follows inside the group
  (section 5). A legacy top-level 0x50 (section 4) is tolerated and applies to any run that
  has none of its own. Then come 0x54 (µs timestamp, optional), 0x51 (data, required and
  non-empty, at most once per run) and 0x53 (status, absent means 0).
- Channel 3 is reserved but accepted, because the firmware encoder can emit it with baud 0.
  It is logged to `uart.csv` and counted, but gets no view. A channel above 3 is rejected.
- In archived packets, unknown TLV types, and TLVs of an unknown transport, are skipped and counted.
- Each current BLE notification must contain exactly one packet; notification
  boundaries are preserved in raw captures. Only archived v1/v2 frames can be
  split when concatenated, using their old total-length fields.

In archived v1 captures, the CAN, I2C, SPI, DIO and UART examples in `TRANSPORT_DECODING_REFERENCE.md` print
TLV-length bytes that do not match their own TLV bytes. The CAN example says 0x14, but its
TLVs total 22 bytes. The old firmware counted every TLV, transport included; the archived decoder follows that rule. A test pins this.

## Tests (WSL or Windows)

```bash
python -m pytest -q tests        # needs pytest + numpy; no bleak/matplotlib/tkinter
```

- `tests/test_sb_parse.py` checks the parser byte-exactly against hand-written hex vectors.
  - **CAN:** a frame with 4 groups (standard and extended IDs, DLC 0 and 8, RTR, dropped
    bits, overflow), unknown-TLV skipping, the transport TLV placed last, and 18 rejection
    cases.
  - **Battery:** negative current, all-invalid fields with state 2, gauge invalid.
  - **UART:** four runs interleaving ch0/1/2 (framing error, break, dropped, per-run baud), a
    legacy top-level baud, an unknown TLV inside a run, reserved channel 3, and 11
    rejections.
  - A 20,000-case fuzz test.
- `tests/test_replay_pipeline.py` runs a synthetic 10-minute discharge end to end and checks
  the CSVs and summary against the generator's independent expectations.
  - The traffic mixes CAN, UART on all 3 channels (RS-485 at 19200 Bd) and battery frames.
  - It includes a BLE dropout, corrupt packets, an invalid gauge sample, a u32 timestamp wrap
    on each timebase, and an SOCF aborted by USB before the real SOCF and BLE loss.
- `tests/test_decoders.py` covers field extraction and GM6020 decoding.
  - One real frame: `206: 0B D5 00 10 00 88 17 00` decodes to angle 3029, rpm 16, current
    136, temp 23 °C.
  - One real 0x1FF command, plus negative values and range edges.
  - CAN bit length: a hand-computed 53-bit frame and the stuffing bounds over 2,000 random
    frames.
- `tests/test_can_stats.py` covers per-ID count, rate, period and jitter from device time,
  changed-byte tracking, errored records not polluting data, ring ordering and bounds, ID
  caps, and the bus-load range.
- `tests/test_real_replay.py` uses `tests/fixtures/real_gm6020_slice.jsonl`.
  - The fixture was rebuilt by `csv2replay.py` from 4,508 real records of the 2026-10-11
    bench run: 0x206 at about 1 kHz, 0x1FF at about 500 Hz, and 14 real stuff-error records.
  - The headless replay reproduces every record byte-exactly (a SHA-256 over
    ID/DLC/data/flags/timestamp).
  - The ID stats give period 1.000 / 2.000 ms with jitter under 0.05 ms.
- `tests/test_unwrap_socf.py` and `tests/test_bounded_memory.py` cover timestamp unwrapping,
  reboot reset, aborted SOCF, rate-series compaction and the UART buffer caps.
- `tests/test_firmware_interop.py` compiles the firmware's own CAN and UART encoders
  (`signalbench_link_records.c`) with gcc and parses their output. It is skipped where gcc is
  unavailable, such as on Windows.

## Not verified without hardware

- Live CAN over BLE was confirmed on 2026-10-11 by the first GM6020 run, but auto-reconnect
  has not been exercised against the ESP32.
- The MTU: firmware drops any frame larger than MTU-3, so a CAN SB frame must fit the
  negotiated MTU.
- Real RS-232/RS-485 traffic through U13/U14 and the FPGA UART decoder.
- The 0xB0 battery frame has no firmware encoder to cross-check yet (only `sbb_report.h`
  exists), so it is tested against the contract alone. The CAN TLVs are cross-checked
  against the firmware's encoder.
