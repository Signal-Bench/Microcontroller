"""SignalBench battery run-down + CAN/UART sniffer visualizer (Windows host, bleak).

Contract: validation/battery_can_chain/CONTRACT.md sections 2-5 (UART: RS-232 x2 + RS-485).

  python app.py                       live: scan "BenchTop", subscribe, plot, log, auto-reconnect
  python app.py --capture raw.jsonl   live + save every raw notification for later replay
  python app.py --replay raw.jsonl    feed a captured/synthetic file through the same pipeline
  python app.py --replay raw.jsonl --no-gui   headless: write CSVs, print summary, exit

All data handling goes through Pipeline; the BLE thread and the replay reader only produce
(kind, host_time, payload) events into a queue. In GUI mode a worker thread drains the queue in
batches into the Pipeline (parse, CSV, per-ID statistics, ring buffers) under a lock, and the Tk
thread only reads aggregated state at 5 Hz for the one protocol view that is selected (gui.py).
bleak, tkinter and matplotlib are imported lazily; the headless path needs numpy only.
"""
from __future__ import annotations

import argparse
import collections
import csv
import datetime as dt
import json
import os
import queue
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sb_parse as sb  # noqa: E402
import decoders as dec  # noqa: E402

import numpy as np  # noqa: E402  (ships with matplotlib; also used headless for ring buffers)

DEVICE_NAME = "BenchTop"
# From firmware/integration/main/main.c (BENCHTOP_*_UUID, little-endian byte arrays) and
# validation/tools/sbt.py (CHAR).
SERVICE_UUID = "00000010-5f88-1eb5-3d4a-427c9f2bd15a"
CHAR_UUID = "00000011-5f88-1eb5-3d4a-427c9f2bd15a"

MAX_LOGGED_PARSE_ERRORS = 1000
UART_RUNS_KEPT = 20000     # per-channel UART runs kept for the terminal view (bounded)
UART_MARKS_KEPT = 2000     # per-channel framing/break/drop markers kept for the plot
MAX_IDS = 512              # CAN IDs with live statistics (rest counted as "other")
MAX_RING_IDS = 32          # CAN IDs that also keep sample history for plotting
RING_RECENT = 10000        # per-ID recent samples (10 s at 1 kHz)
RING_FULL = 4000           # per-ID full-run samples (decimated by stride doubling)


def iso(t: float) -> str:
    return dt.datetime.fromtimestamp(t).astimezone().isoformat(timespec="milliseconds")


def hms(seconds) -> str:
    if seconds is None:
        return "n/a"
    s = int(round(seconds))
    return f"{s // 3600}:{s % 3600 // 60:02d}:{s % 60:02d}"


def _c(v):
    """CSV cell: None -> empty."""
    if v is None:
        return ""
    if isinstance(v, bool):
        return int(v)
    return v


# ======================================================================== pipeline

class RateSeries:
    """Counts per time bucket with hard-bounded memory: when more than MAX buckets exist,
    adjacent pairs merge and the bucket width doubles (1 s, 2 s, 4 s, ...). A separate
    3-second window gives the live per-second rate."""
    MAX = 4000

    def __init__(self):
        self.w = 1
        self.b = {}
        self.recent = {}
        self.total = 0

    def add(self, el, n=1):
        self.total += n
        k = int(el // self.w)
        self.b[k] = self.b.get(k, 0) + n
        if len(self.b) > self.MAX:
            nb = {}
            for kk, v in self.b.items():
                nb[kk // 2] = nb.get(kk // 2, 0) + v
            self.b, self.w = nb, self.w * 2
        s = int(el)
        self.recent[s] = self.recent.get(s, 0) + n
        if len(self.recent) > 4:
            for kk in [kk for kk in self.recent if kk < s - 3]:
                del self.recent[kk]

    def rate_at(self, el):
        """Count in the last complete second before elapsed time el."""
        return self.recent.get(int(el) - 1, 0)

    def points(self):
        """(x_seconds, rate_per_s), zero-filled, at most ~MAX points."""
        if not self.b:
            return [], []
        hi = max(self.b)
        xs = [(k + 0.5) * self.w for k in range(0, hi + 1)]
        ys = [self.b.get(k, 0) / self.w for k in range(0, hi + 1)]
        return xs, ys


class Unwrapper:
    """Extend a free-running u32 device counter to 64 bits.

    The step between consecutive samples is taken modulo 2^32 and read as signed, so small
    backwards jitter stays backwards and a normal wrap becomes a small forward step. Whole
    extra wraps hidden in a long silence (BLE outage longer than one wrap period, ~71.6 min
    at 1 MHz) are recovered from host time: k = round((host_dt * rate - step) / 2^32).
    reset() starts over (device/FPGA reboot)."""
    M = 1 << 32

    def __init__(self, ticks_per_s=1_000_000):
        self.rate = ticks_per_s
        self.reset()

    def reset(self):
        self.raw = None
        self.value = None
        self.host_t = None
        self.wraps = 0
        self.max_hi = 0

    def __call__(self, raw, host_t):
        if self.raw is None:
            self.raw, self.value, self.host_t = raw, raw, host_t
            return raw
        step = (raw - self.raw) % self.M
        if step >= self.M // 2:
            step -= self.M
        extra = max(0, round(((host_t - self.host_t) * self.rate - step) / self.M))
        v = self.value + step + extra * self.M
        if (v >> 32) > self.max_hi:          # count each wrap once, even if jitter re-crosses it
            self.wraps += (v >> 32) - self.max_hi
            self.max_hi = v >> 32
        self.raw, self.value, self.host_t = raw, v, host_t
        return v


class RecentRate:
    """Per-second counts for the last few seconds only (cheap enough for hundreds of IDs)."""
    __slots__ = ("recent",)

    def __init__(self):
        self.recent = {}

    def add(self, el, n=1):
        s = int(el)
        self.recent[s] = self.recent.get(s, 0) + n
        if len(self.recent) > 4:
            for k in [k for k in self.recent if k < s - 3]:
                del self.recent[k]

    def rate_at(self, el):
        return self.recent.get(int(el) - 1, 0)


class SampleRing:
    """Bounded per-ID sample history: x (s) + 8 data bytes.
    recent: circular buffer of the last RING_RECENT samples at full resolution.
    full:   the whole run, decimated - keeps every stride-th sample; when 2*RING_FULL are held,
            every other one is dropped and the stride doubles. Memory is fixed at creation."""

    def __init__(self, recent=RING_RECENT, full=RING_FULL):
        self.R, self.F = recent, full
        self.rt = np.zeros(recent)
        self.rd = np.zeros((recent, 8), np.uint8)
        self.rn = 0
        self.ft = np.zeros(2 * full)
        self.fd = np.zeros((2 * full, 8), np.uint8)
        self.fn = 0
        self.stride = 1
        self.k = 0

    def add(self, x, data: bytes):
        row = np.frombuffer(bytes(data[:8]).ljust(8, b"\0"), np.uint8)
        i = self.rn % self.R
        self.rt[i] = x
        self.rd[i] = row
        self.rn += 1
        if self.k % self.stride == 0:
            self.ft[self.fn] = x
            self.fd[self.fn] = row
            self.fn += 1
            if self.fn == 2 * self.F:
                self.ft[:self.F] = self.ft[0:2 * self.F:2]
                self.fd[:self.F] = self.fd[0:2 * self.F:2]
                self.fn = self.F
                self.stride *= 2
        self.k += 1

    def recent(self):
        n = min(self.rn, self.R)
        if self.rn <= self.R:
            return self.rt[:n].copy(), self.rd[:n].copy()
        i = self.rn % self.R
        return np.concatenate((self.rt[i:], self.rt[:i])), np.concatenate((self.rd[i:], self.rd[:i]))

    def full(self):
        return self.ft[:self.fn].copy(), self.fd[:self.fn].copy()


class CanIdStat:
    """Live statistics for one CAN ID (PCAN-View style)."""
    __slots__ = ("can_id", "ext", "id_str", "dlc", "data", "count", "errs", "last_t", "last_ts",
                 "chg", "deltas", "rate", "ring", "gm")

    def __init__(self, r: sb.CanRecord, ring):
        self.can_id, self.ext, self.id_str = r.can_id, r.extended, r.id_str()
        self.dlc, self.data = r.dlc, b""
        self.count = self.errs = 0
        self.last_t = self.last_ts = None
        self.chg = [0.0] * 8               # host time each byte last changed
        self.deltas = collections.deque(maxlen=512)   # device-time periods, us
        self.rate = RecentRate()
        self.ring = ring
        self.gm = dec.gm6020_kind(r.can_id, r.extended)

    def update(self, t, el, x, ts_u, r: sb.CanRecord):
        self.count += 1
        self.last_t = t
        self.rate.add(el)
        if r.err:                          # errored record: count it, keep data/period clean
            self.errs += 1
            return
        d, old = r.data, self.data
        for i in range(min(8, max(len(d), len(old)))):
            if i >= len(d) or i >= len(old) or d[i] != old[i]:
                self.chg[i] = t
        self.data, self.dlc = d, r.dlc
        if ts_u is not None:
            if self.last_ts is not None and 0 < ts_u - self.last_ts < 10_000_000:
                self.deltas.append(ts_u - self.last_ts)
            self.last_ts = ts_u
        if self.ring is not None:
            self.ring.add(x, d)

    def period_ms(self):
        """(mean, std) of the recent device-time periods in ms, or (None, None)."""
        n = len(self.deltas)
        if n == 0:
            return None, None
        m = sum(self.deltas) / n
        var = sum((v - m) ** 2 for v in self.deltas) / n
        return m / 1000.0, var ** 0.5 / 1000.0


class UartChan:
    def __init__(self):
        self.bytes = 0
        self.runs = 0
        self.framing = 0
        self.breaks = 0
        self.dropped = 0
        self.last_t = None
        self.rate = RateSeries()
        # (run_no, host_t, ts_us_unwrapped|None, data, status, baud) - bounded
        self.buf = collections.deque(maxlen=UART_RUNS_KEPT)
        self.marks = collections.deque(maxlen=UART_MARKS_KEPT)   # (elapsed_s, "framing"|...)


class Pipeline:
    """Consumes events, keeps live statistics, writes CSVs (flushed every row)."""

    BATTERY_COLS = ["host_time", "elapsed_s", "sb_seq", "uptime_ms", "vbat_mV", "current_mA",
                    "soc_pct", "rm_mAh", "fcc_mAh", "gauge_flags", "state", "state_name"]
    CAN_COLS = ["host_time", "elapsed_s", "sb_seq", "sb_flags", "id_hex", "ext", "rtr", "dlc",
                "data_hex", "fpga_flags", "ack_ok", "crc_ok", "overload", "err", "err_name",
                "rec_dropped", "link_dropped", "fpga_ts_bits", "ts_unwrapped", "sb_overflow"]
    UART_COLS = ["host_time", "elapsed_s", "sb_seq", "chan", "chan_label", "ts_us", "ts_us_unwrapped",
                 "nbytes", "hex", "ascii",
                 "status", "framing_err", "break", "dropped", "baud"]
    VALUE_COLS = ["host_time", "elapsed_s", "protocol", "nbytes", "hex", "ascii"]
    EVENT_COLS = ["host_time", "elapsed_s", "event", "detail"]
    STATUS_COLS = ["packet_index", "battery_pct", "fpga_errors", "mcu_errors"]

    def __init__(self, run_dir: str, t0: float, source: str, packet_format=None):
        os.makedirs(run_dir, exist_ok=True)
        self.run_dir = run_dir
        self.t0 = t0
        self.source = source
        self.packet_format = packet_format or ("status" if source.startswith("ble:") else "auto")
        self.capture_packet_format = "auto"
        self.packet_index = 0
        self._status_row = [0, None, None, None]
        self._last_wire_status = None
        self.header_battery_pct = None
        self.fpga_error_indicator = None
        self.mcu_error_indicator = None
        self._files = []
        self.bat_w = self._open("battery.csv", self.BATTERY_COLS + self.STATUS_COLS)
        self.can_w = self._open("can.csv", self.CAN_COLS + self.STATUS_COLS)
        self.uart_w = self._open("uart.csv", self.UART_COLS + self.STATUS_COLS)
        self.values_w = self._open("values.csv", self.VALUE_COLS + self.STATUS_COLS)
        self.value_packets = collections.deque(maxlen=200)
        self.value_packet_count = self.value_bytes = 0
        self.last_value_t = None
        self.ev_w = self._open("events.csv", self.EVENT_COLS)

        self.state = "IDLE"
        self.connected = False
        self.connects = 0
        self.disconnects = 0
        self.last_disconnect_t = None
        self.last_rx_t = None
        # battery series (elapsed_s, value) - None values are skipped for plotting
        self.bat_t, self.vbat, self.cur, self.soc = [], [], [], []
        self.first_bat = None      # (t, Battery) first frame with valid vbat
        self.last_bat = None       # (t, Battery) last frame with valid vbat
        self.first_bat_t = None    # host t of first battery frame of any validity
        self.battery_frames = 0
        self.socf_t = None
        self.socf_bat = None
        self.final_loss_t = None
        self.final_loss_note = ""
        # CAN statistics
        self.can_records = 0
        self.can_frames_sb = 0
        self.fps = RateSeries()                    # CAN records per second
        self.err_counts = collections.Counter()    # err code -> count
        self.rec_dropped = 0
        self.link_dropped = 0
        self.overflow_total = 0
        self.hdr_overflow = 0
        self.hdr_dropped = 0
        self.seq_gaps = 0
        self._last_seq = {}
        self.parse_errors = 0
        self.unknown_tlvs = 0
        self.other_frames = 0
        self.latest = collections.deque(maxlen=60)  # (t, CanRecord, Frame)
        self.ids = {}                              # (can_id, ext) -> CanIdStat
        self.ring_ids = 0
        self.other_id_records = 0
        self.nack = self.crc_bad = self.overloads = 0
        self.bus_bits = RateSeries()               # on-wire bits per second (bus load)
        self.last_can_t = None
        self._cx = None                            # (elapsed, ts_unwrapped) device-clock anchor
        self.last_event_t = t0
        self.replay_done = False
        self._iso_cache = (None, "")
        # UART
        self.uart = {c: UartChan() for c in sb.UART_CHANNELS}
        self.uart_frames_sb = 0
        self.uart_reserved = 0
        self.baud = {c: None for c in sb.UART_CHANNELS}   # last baud seen per channel
        self.closed = False
        # u32 device timestamps -> 64 bit; CAN (bit times @ 1 Mbit/s) and UART (us) are separate
        # FPGA timebases, so each gets its own unwrapper
        self.unwrap_can = Unwrapper()
        self.unwrap_uart = Unwrapper()
        self.last_uptime_ms = None
        self.reboots = 0
        self.socf_aborts = []      # host times of aborted SOCF shutdowns
        self.event(t0, "run_start", f"source={source} dir={run_dir}")

    # ---------------------------------------------------------------- io helpers
    def _open(self, name, cols):
        f = open(os.path.join(self.run_dir, name), "w", newline="", encoding="utf-8")
        w = csv.writer(f)
        w.writerow(cols)
        f.flush()
        self._files.append(f)
        return (w, f)

    def _row(self, wf, row):
        w, f = wf
        if wf is not self.ev_w:
            row = row + self._status_row
        w.writerow(row)
        f.flush()

    def el(self, t):
        return round(t - self.t0, 3)

    def iso(self, t):
        """iso() with a one-entry cache: a BLE notification carries up to ~16 records that
        share one host time, and datetime formatting is the dominant per-row cost."""
        if self._iso_cache[0] != t:
            self._iso_cache = (t, iso(t))
        return self._iso_cache[1]

    def can_x(self, el, ts_u):
        """Plot x for a CAN sample: device time (1 us ticks) anchored to host elapsed time.
        Host time is batched per BLE notification; device time is exact. Re-anchor if the two
        drift apart by > 2 s (reboot, long outage, clock drift over many hours)."""
        if ts_u is None:
            return el
        if self._cx is None or abs(self._cx[0] + (ts_u - self._cx[1]) / 1e6 - el) > 2.0:
            self._cx = (el, ts_u)
        return self._cx[0] + (ts_u - self._cx[1]) / 1e6

    def event(self, t, name, detail=""):
        self._row(self.ev_w, [iso(t), self.el(t), name, detail])

    # ---------------------------------------------------------------- dispatch
    def handle(self, kind, t, payload=None):
        if kind == "rx":
            self.on_packet(t, payload)
        elif kind == "connect":
            self.on_connect(t, payload or "")
        elif kind == "disconnect":
            self.on_disconnect(t, payload or "")
        elif kind == "state":
            self.state = payload
        elif kind == "note":
            self.event(t, "note", payload)
        elif kind == "packet_format":
            self.capture_packet_format = payload

    def on_connect(self, t, detail):
        self.connected = True
        self.connects += 1
        self.state = "CONNECTED"
        self._last_seq.clear()
        self.event(t, "connect", detail)
        if self.final_loss_t is not None:
            self.event(t, "note", "reconnected after final BLE loss - board still alive")
            self.final_loss_t = None
            self.final_loss_note = ""

    def on_disconnect(self, t, detail):
        self.connected = False
        self.disconnects += 1
        self.last_disconnect_t = t
        self.state = "DISCONNECTED"
        self.event(t, "disconnect", detail)
        if self.socf_t is not None and self.final_loss_t is None:
            self.final_loss_t = t
            self.final_loss_note = "after SOCF frame"
            self.event(t, "ble_lost_final", f"{t - self.socf_t:.3f} s after SOCF frame")

    def on_packet(self, t, data):
        self.last_rx_t = t
        packet_format = self.capture_packet_format if self.packet_format == "auto" else self.packet_format
        frames, errors = sb.split_packet(data, packet_format=packet_format)
        for e in errors:
            self.parse_errors += 1
            if self.parse_errors <= MAX_LOGGED_PARSE_ERRORS:
                self.event(t, "parse_error", f"{e}; pkt={bytes(data[:48]).hex()}"
                           f"{'...' if len(data) > 48 else ''} ({len(data)} B)")
            elif self.parse_errors == MAX_LOGGED_PARSE_ERRORS + 1:
                self.event(t, "note", "parse error logging capped; see summary count")
        for fr in frames:
            self.on_frame(t, fr)

    def on_frame(self, t, fr: sb.Frame):
        self.packet_index += 1
        self._status_row = [self.packet_index, None, None, None]
        if fr.wire_format == "status":
            self.header_battery_pct = fr.battery_pct
            self.fpga_error_indicator = fr.fpga_errors
            self.mcu_error_indicator = fr.mcu_errors
            status = (fr.battery_pct, fr.fpga_errors, fr.mcu_errors)
            self._status_row = [self.packet_index, *status]
            if status != self._last_wire_status:
                detail = f" ({fr.mcu_error_message})" if fr.mcu_error_message else ""
                fpga_detail = "; ".join(sb.decode_fpga_errors(fr.fpga_errors))
                fpga_detail = f" ({fpga_detail})" if fpga_detail else ""
                self.event(t, "packet_status", f"battery={fr.battery_pct} FPGA=0x{fr.fpga_errors:02X}{fpga_detail} MCU=0x{fr.mcu_errors:02X}{detail}")
                self._last_wire_status = status
        if fr.flags & sb.HDR_OVERFLOW:
            self.hdr_overflow += 1
        if fr.flags & sb.HDR_DROPPED:
            self.hdr_dropped += 1
        last = self._last_seq.get(fr.transport)
        if last is not None and fr.seq is not None:
            gap = (fr.seq - last - 1) & 0xFFFF
            if 0 < gap < 0x8000:
                self.seq_gaps += gap
        if fr.seq is None:
            self._last_seq.pop(fr.transport, None)
        else:
            self._last_seq[fr.transport] = fr.seq
        self.unknown_tlvs += len(fr.unknown_tlvs)
        self.overflow_total += fr.overflow
        if fr.wire_format == "status":
            self.value_packet_count += 1
            self.value_bytes += len(fr.payload)
            self.last_value_t = t
            self.value_packets.append((t, fr))
            text = "".join(chr(b) if 0x20 <= b < 0x7F else "." for b in fr.payload)
            self._row(self.values_w, [self.iso(t), self.el(t), fr.transport, len(fr.payload),
                                      fr.payload.hex(" ").upper(), text])
            if fr.transport == sb.TR_CAN:
                self.can_frames_sb += 1
            elif fr.transport == sb.TR_UART:
                self.uart_frames_sb += 1
            return
        if fr.transport == sb.TR_CAN:
            self.can_frames_sb += 1
            # link-dropped is stamped on every group of the frame (firmware sb_can_encode_frame),
            # so count it once per SB frame
            self.link_dropped += any(r.link_dropped for r in fr.can)
            for r in fr.can:
                self.on_can(t, fr, r)
        elif fr.transport == sb.TR_UART:
            self.uart_frames_sb += 1
            for r in fr.uart:
                if r.baud is not None and r.baud != self.baud[r.chan]:
                    self.event(t, "uart_baud", f"ch{r.chan} {r.label}: {r.baud}")
                    self.baud[r.chan] = r.baud
                self.on_uart(t, fr, r)
        elif fr.transport == sb.TR_SYSTEM and fr.battery is not None:
            self.on_battery(t, fr, fr.battery)
        else:
            self.other_frames += 1

    def on_can(self, t, fr, r: sb.CanRecord):
        el = t - self.t0
        self.can_records += 1
        self.last_can_t = t
        self.fps.add(el)
        if r.err is not None:
            self.err_counts[r.err] += 1
        self.nack += r.ack_ok is False
        self.crc_bad += r.crc_ok is False
        self.overloads += bool(r.overload)
        self.rec_dropped += r.rec_dropped
        self.latest.append((t, r, fr))
        ts_u = None if r.timestamp is None else self.unwrap_can(r.timestamp, t)
        key = (r.can_id, r.extended)
        st = self.ids.get(key)
        if st is None and len(self.ids) < MAX_IDS:
            ring = None
            if self.ring_ids < MAX_RING_IDS and not r.err:
                ring = SampleRing()
                self.ring_ids += 1
            st = self.ids[key] = CanIdStat(r, ring)
        if st is None:
            self.other_id_records += 1
        else:
            st.update(t, el, self.can_x(el, ts_u), ts_u, r)
        self.bus_bits.add(el, dec.can_frame_bits(r.can_id, r.extended, bool(r.rtr), r.dlc, r.data))
        self._row(self.can_w, [
            self.iso(t), self.el(t), fr.seq, f"0x{fr.flags:02X}", r.id_str(), _c(r.extended), _c(r.rtr),
            r.dlc, r.data.hex(" ").upper(),
            "" if r.fpga_flags is None else f"0x{r.fpga_flags:02X}",
            _c(r.ack_ok), _c(r.crc_ok), _c(r.overload), _c(r.err),
            "" if r.err is None else sb.ERR_NAMES[r.err],
            _c(r.rec_dropped), _c(r.link_dropped), _c(r.timestamp), _c(ts_u), fr.overflow or ""])

    def on_uart(self, t, fr, r: sb.UartRun):
        if r.chan not in self.uart:      # reserved chan 3: log the row, count it, no view
            self.uart_reserved += 1
            if self.uart_reserved <= 20:
                self.event(t, "uart_reserved_chan", f"chan {r.chan}, {len(r.data)} B")
            self._row(self.uart_w, [iso(t), self.el(t), fr.seq, r.chan, r.label, _c(r.ts_us),
                                    "" if r.ts_us is None else self.unwrap_uart(r.ts_us, t),
                                    len(r.data), r.data.hex(" ").upper(), r.ascii(),
                                    f"0x{r.status:02X}" if r.status else "", _c(r.framing),
                                    _c(r.brk), _c(r.dropped), _c(r.baud)])
            return
        c = self.uart[r.chan]
        el = t - self.t0
        c.runs += 1
        c.bytes += len(r.data)
        c.framing += r.framing
        c.breaks += r.brk
        c.dropped += r.dropped
        c.last_t = t
        c.rate.add(el, len(r.data))
        ts_u = None if r.ts_us is None else self.unwrap_uart(r.ts_us, t)
        c.buf.append((c.runs, t, ts_u, r.data, r.status, r.baud))
        for name, on in (("framing", r.framing), ("break", r.brk), ("dropped", r.dropped)):
            if on:
                c.marks.append((el, name))
        self._row(self.uart_w, [
            self.iso(t), self.el(t), fr.seq, r.chan, r.label, _c(r.ts_us), _c(ts_u), len(r.data),
            r.data.hex(" ").upper(), r.ascii(), f"0x{r.status:02X}" if r.status else "",
            _c(r.framing), _c(r.brk), _c(r.dropped), _c(r.baud)])

    def on_battery(self, t, fr, b: sb.Battery):
        self.battery_frames += 1
        if self.last_uptime_ms is not None and b.uptime_ms < self.last_uptime_ms:
            self.reboots += 1
            self.unwrap_can.reset()
            self.unwrap_uart.reset()
            self.event(t, "device_reboot", f"uptime_ms {self.last_uptime_ms} -> {b.uptime_ms}; "
                       "timestamp unwrapping restarted")
        self.last_uptime_ms = b.uptime_ms
        if self.first_bat_t is None:
            self.first_bat_t = t
        e = self.el(t)
        self._row(self.bat_w, [
            iso(t), e, fr.seq, b.uptime_ms, _c(b.vbat_mV), _c(b.current_mA), _c(b.soc_pct),
            _c(b.rm_mAh), _c(b.fcc_mAh), "" if b.gauge_flags is None else f"0x{b.gauge_flags:04X}",
            b.state, b.state_name])
        if b.vbat_mV is not None:
            if self.first_bat is None:
                self.first_bat = (t, b)
            self.last_bat = (t, b)
        self.bat_t.append(e)
        self.vbat.append(None if b.vbat_mV is None else b.vbat_mV / 1000.0)
        self.cur.append(b.current_mA)
        self.soc.append(b.soc_pct)
        if b.state == sb.STATE_SOCF:
            self.socf_t = t
            self.socf_bat = b
            self.event(t, "socf_shutdown", f"vbat={_c(b.vbat_mV)}mV soc={_c(b.soc_pct)}% "
                       f"current={_c(b.current_mA)}mA uptime_ms={b.uptime_ms}")
            self.final_loss_t = None  # a later disconnect is the final loss
        elif self.socf_t is not None:
            # a later frame with state != 2: the shutdown did not happen (e.g. USB plugged in)
            self.socf_aborts.append(self.socf_t)
            self.event(t, "socf_aborted", f"state {b.state} ({b.state_name}) "
                       f"{t - self.socf_t:.3f} s after SOCF frame at {iso(self.socf_t)}")
            self.socf_t = None
            self.socf_bat = None
            if self.final_loss_t is not None:
                self.final_loss_t, self.final_loss_note = None, ""

    # ---------------------------------------------------------------- derived
    def current_fps(self, now):
        return self.fps.rate_at(now - self.t0)

    def summary(self, t_end=None) -> dict:
        def bat(tb):
            if tb is None:
                return None
            t, b = tb
            return dict(host_time=iso(t), elapsed_s=self.el(t), vbat_mV=b.vbat_mV, soc_pct=b.soc_pct,
                        current_mA=b.current_mA)
        start = self.first_bat_t
        end = self.socf_t or self.final_loss_t or (self.last_bat[0] if self.last_bat else None)
        return dict(
            source=self.source, run_dir=self.run_dir,
            run_start=iso(self.t0),
            run_end=iso(t_end) if t_end else None,
            first_battery_frame=iso(start) if start else None,
            socf_frame_time=iso(self.socf_t) if self.socf_t else None,
            socf_frame_elapsed_s=self.el(self.socf_t) if self.socf_t else None,
            socf_aborted=[iso(x) for x in self.socf_aborts],
            device_reboots=self.reboots,
            can_ts_wraps=self.unwrap_can.wraps, uart_ts_wraps=self.unwrap_uart.wraps,
            final_ble_loss_time=iso(self.final_loss_t) if self.final_loss_t else None,
            final_ble_loss_note=self.final_loss_note,
            runtime_basis=("first battery frame -> SOCF frame" if self.socf_t else
                           "first battery frame -> final BLE loss" if self.final_loss_t else
                           "first battery frame -> last battery frame (no SOCF seen)"),
            runtime_s=(end - start) if (start and end) else None,
            runtime_hms=hms((end - start) if (start and end) else None),
            device_uptime_at_socf_hms=hms(self.socf_bat.uptime_ms / 1000) if self.socf_bat else "n/a",
            start=bat(self.first_bat), end=bat(self.last_bat),
            value_packets=self.value_packet_count, value_bytes=self.value_bytes,
            battery_frames=self.battery_frames, can_records=self.can_records,
            can_sb_frames=self.can_frames_sb, can_ids=len(self.ids),
            can_other_id_records=self.other_id_records,
            nack=self.nack, crc_bad=self.crc_bad, overloads=self.overloads,
            err_counts={sb.ERR_NAMES[k]: v for k, v in sorted(self.err_counts.items())},
            rec_dropped=self.rec_dropped, link_dropped=self.link_dropped,
            overflow_total=self.overflow_total, hdr_overflow_frames=self.hdr_overflow,
            hdr_dropped_frames=self.hdr_dropped, seq_gaps=self.seq_gaps,
            uart_sb_frames=self.uart_frames_sb, uart_reserved_chan_runs=self.uart_reserved,
            uart={str(k): dict(label=sb.UART_CHANNELS[k], baud=self.baud[k], bytes=c.bytes, runs=c.runs,
                               framing=c.framing, breaks=c.breaks, dropped=c.dropped)
                  for k, c in self.uart.items()},
            parse_errors=self.parse_errors, unknown_tlvs=self.unknown_tlvs,
            header_battery_pct=self.header_battery_pct,
            fpga_error_indicator=self.fpga_error_indicator, mcu_error_indicator=self.mcu_error_indicator,
            connects=self.connects, disconnects=self.disconnects)

    @staticmethod
    def summary_text(s: dict) -> str:
        def b(x):
            if not x:
                return "n/a"
            v = "n/a" if x["vbat_mV"] is None else f"{x['vbat_mV']} mV"
            c = "n/a" if x["soc_pct"] is None else f"{x['soc_pct']} %"
            return f"{v}, SOC {c}  (at +{hms(x['elapsed_s'])})"
        lines = [
            "==== SignalBench battery run-down summary ====",
            f"Run start          : {s['run_start']}",
            f"First battery frame: {s['first_battery_frame'] or 'n/a'}",
            f"SOCF frame (state2): {s['socf_frame_time'] or 'NOT SEEN'}",
            f"SOCF aborted       : {', '.join(s['socf_aborted']) or 'none'}",
            f"Final BLE loss     : {s['final_ble_loss_time'] or 'n/a'} {s['final_ble_loss_note']}",
            f"Runtime            : {s['runtime_hms']}  ({s['runtime_basis']})",
            f"Device uptime@SOCF : {s['device_uptime_at_socf_hms']}",
            f"Start              : {b(s['start'])}",
            f"End                : {b(s['end'])}",
            f"Captured values    : {s['value_bytes']} bytes in {s['value_packets']} packets",
            f"Battery frames     : {s['battery_frames']}",
            f"CAN records        : {s['can_records']} in {s['can_sb_frames']} SB frames",
            f"CAN errors         : {s['err_counts']}",
            f"Drops              : record={s['rec_dropped']} link={s['link_dropped']} "
            f"overflow={s['overflow_total']} sb_seq_gaps={s['seq_gaps']} "
            f"hdr_dropped={s['hdr_dropped_frames']}",
            f"UART               : {s['uart_sb_frames']} SB frames, "
            f"reserved-chan runs {s['uart_reserved_chan_runs']}",
            *[f"  ch{k} {u['label']:<17}: {u['bytes']} B in {u['runs']} runs, baud={u['baud']}, "
              f"framing={u['framing']} break={u['breaks']} dropped={u['dropped']}"
              for k, u in s["uart"].items()],
            f"Parse errors       : {s['parse_errors']}   unknown TLVs skipped: {s['unknown_tlvs']}",
            f"Packet status      : battery={s['header_battery_pct']} % "
            f"FPGA={s['fpga_error_indicator']} MCU={s['mcu_error_indicator']} (error bitmasks)",
            f"BLE connects/disc. : {s['connects']}/{s['disconnects']}   device reboots: "
            f"{s['device_reboots']}   ts wraps CAN/UART: {s['can_ts_wraps']}/{s['uart_ts_wraps']}",
            f"Logs               : {s['run_dir']}",
        ]
        return "\n".join(lines)

    def write_summary(self, t_end=None):
        s = self.summary(t_end)
        with open(os.path.join(self.run_dir, "summary.json"), "w", encoding="utf-8") as f:
            json.dump(s, f, indent=1)
        with open(os.path.join(self.run_dir, "summary.txt"), "w", encoding="utf-8") as f:
            f.write(self.summary_text(s) + "\n")
        return s

    def close(self, t_end):
        if self.closed:
            return self.summary(t_end)
        if self.final_loss_t is None and not self.connected and self.last_disconnect_t is not None:
            self.final_loss_t = self.last_disconnect_t
            self.final_loss_note = "last disconnect (no SOCF frame seen)" if self.socf_t is None \
                else "last disconnect"
            self.event(t_end, "ble_lost_final", f"{self.final_loss_note} at {iso(self.final_loss_t)}")
        self.event(t_end, "run_end", "")
        s = self.write_summary(t_end)
        for f in self._files:
            f.close()
        self.closed = True
        return s


# ======================================================================== capture / replay

class Capture:
    """JSONL: one object per line {"t": host_epoch_s, "ev": rx|connect|disconnect, ...}."""

    def __init__(self, path, packet_format="auto"):
        self.f = open(path, "a", encoding="utf-8")
        self.packet_format = packet_format

    def write(self, kind, t, payload):
        if kind == "rx":
            rec = {"t": round(t, 6), "ev": "rx", "hex": bytes(payload).hex()}
            if self.packet_format != "auto":
                rec["packet_format"] = self.packet_format
        elif kind == "packet_format":
            self.packet_format = payload
            return
        elif kind in ("connect", "disconnect"):
            rec = {"t": round(t, 6), "ev": kind, "detail": payload or ""}
        else:
            return
        self.f.write(json.dumps(rec) + "\n")
        self.f.flush()

    def close(self):
        self.f.close()


def read_replay(path):
    """Yield (kind, t, payload). Accepts the Capture JSONL format; lines that are bare hex
    are treated as rx packets 0.1 s apart (handy for hand-made test files)."""
    t_fake = 0.0
    packet_format = "auto"
    with open(path, encoding="utf-8") as f:
        for n, line in enumerate(f, 1):
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("{"):
                rec = json.loads(line)
                ev = rec.get("ev", "rx")
                t = float(rec["t"])
                if ev == "rx":
                    fmt = rec.get("packet_format", "auto")
                    if fmt not in ("auto", "status", "legacy"):
                        raise ValueError(f"unsupported packet_format on line {n}: {fmt}")
                    if fmt != packet_format:
                        yield "packet_format", t, fmt
                        packet_format = fmt
                    yield "rx", t, bytes.fromhex(rec["hex"])
                elif ev in ("connect", "disconnect", "note"):
                    yield ev, t, rec.get("detail", "")
            else:
                t_fake += 0.1
                if packet_format != "auto":
                    yield "packet_format", t_fake, "auto"
                    packet_format = "auto"
                yield "rx", t_fake, bytes.fromhex(line.replace(" ", ""))


def replay_thread(path, q, speed, stop):
    prev = None
    for kind, t, payload in read_replay(path):
        if stop.is_set():
            return
        if speed > 0 and prev is not None and t > prev:
            stop.wait((t - prev) / speed)
        prev = t
        q.put((kind, t, payload))
    q.put(("replay_done", prev or time.time(), None))


def first_replay_time(path):
    for _k, t, _p in read_replay(path):
        return t
    return time.time()


# ======================================================================== BLE

def ble_thread(q, stop, name, address):
    import asyncio
    asyncio.run(_ble_main(q, stop, name, address))


async def _ble_main(q, stop, name, address):
    import asyncio
    from bleak import BleakClient, BleakScanner

    def put(kind, payload=None, t=None):
        q.put((kind, t or time.time(), payload))

    while not stop.is_set():
        put("state", "SCANNING")
        try:
            if address:
                dev = await BleakScanner.find_device_by_address(address, timeout=10)
            else:
                dev = await BleakScanner.find_device_by_filter(
                    lambda d, ad: (ad.local_name or d.name) == name, timeout=10)
        except Exception as e:  # noqa: BLE001 - adapter off, permissions...
            put("state", "BT ERROR")
            put("note", f"scan error: {e!r}")
            await asyncio.sleep(5)
            continue
        if dev is None:
            put("state", "NOT FOUND")
            await asyncio.sleep(1)
            continue
        put("state", "CONNECTING")
        loop = asyncio.get_running_loop()
        lost = asyncio.Event()
        lost_t = [None]

        def on_disc(_client):
            lost_t[0] = time.time()
            loop.call_soon_threadsafe(lost.set)

        connected = False
        try:
            async with BleakClient(dev, disconnected_callback=on_disc, timeout=20) as cl:
                await cl.start_notify(CHAR_UUID, lambda _ch, d: q.put(("rx", time.time(), bytes(d))))
                connected = True
                put("connect", f"{dev.address} mtu={cl.mtu_size}")
                while not stop.is_set() and not lost.is_set():
                    try:
                        await asyncio.wait_for(lost.wait(), 1.0)
                    except asyncio.TimeoutError:
                        pass
        except Exception as e:  # noqa: BLE001
            put("note", f"BLE error: {e!r}")
        finally:
            if connected:
                put("disconnect", "link lost" if lost.is_set() else "closed by app", lost_t[0])
        if not stop.is_set():
            put("state", "RECONNECTING")
            await asyncio.sleep(2)
    put("state", "STOPPED")


# ======================================================================== worker (GUI mode)

def pipeline_worker(pipe, lock, q, stop, capture):
    """Drain the event queue in batches into the Pipeline. Runs off the Tk thread so that
    1500+ CAN frames/s are parsed, logged and aggregated without touching the GUI; the GUI
    takes the same lock only briefly to read aggregated state."""
    while not stop.is_set():
        try:
            batch = [q.get(timeout=0.2)]
        except queue.Empty:
            continue
        try:
            while len(batch) < 2000:
                batch.append(q.get_nowait())
        except queue.Empty:
            pass
        with lock:
            for kind, t, payload in batch:
                if kind == "replay_done":
                    pipe.replay_done = True
                    pipe.state = "REPLAY DONE"
                    continue
                if capture:
                    capture.write(kind, t, payload)
                pipe.handle(kind, t, payload)
                if kind != "state":
                    pipe.last_event_t = t


# ======================================================================== main

def make_run_dir(base, tag):
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    d = os.path.join(base, f"run_{stamp}_{tag}")
    i = 1
    while os.path.exists(d):
        i += 1
        d = os.path.join(base, f"run_{stamp}_{tag}_{i}")
    return d


def main(argv=None):
    ap = argparse.ArgumentParser(description="SignalBench BLE visualizer: battery run-down, CAN, RS-232, RS-485")
    ap.add_argument("--replay", metavar="FILE", help="replay a captured/synthetic JSONL file")
    ap.add_argument("--capture", metavar="FILE", help="append every raw BLE notification to FILE (JSONL); 'auto' = raw.jsonl in the run folder")
    ap.add_argument("--no-gui", action="store_true", help="headless: log CSVs and print status/summary")
    ap.add_argument("--speed", type=float, default=None,
                    help="replay speed factor (0 = as fast as possible). Default 0 headless, 60 GUI")
    ap.add_argument("--out", default=os.path.join(HERE, "runs"), help="base folder for run folders")
    ap.add_argument("--name", default=DEVICE_NAME, help="BLE device name (default BenchTop)")
    ap.add_argument("--address", help="connect to this BLE address instead of scanning by name")
    ap.add_argument("--packet-format", choices=("auto", "status", "legacy"),
                    help="packet format (default status for live BLE, auto for replay)")
    a = ap.parse_args(argv)

    q = queue.Queue()
    stop = threading.Event()
    if a.replay:
        t0 = first_replay_time(a.replay)
        pipe = Pipeline(make_run_dir(a.out, "replay"), t0, f"replay:{os.path.abspath(a.replay)}", a.packet_format)
        speed = a.speed if a.speed is not None else (0 if a.no_gui else 60)
    else:
        t0 = time.time()
        pipe = Pipeline(make_run_dir(a.out, "live"), t0, f"ble:{a.address or a.name}", a.packet_format)
        speed = None
    cap_path = os.path.join(pipe.run_dir, "raw.jsonl") if a.capture == "auto" else a.capture
    capture = Capture(cap_path, pipe.packet_format) if cap_path else None
    if capture:
        pipe.event(t0, "note", f"capturing raw packets to {os.path.abspath(cap_path)}")
    print(f"logging to {pipe.run_dir}", flush=True)

    if a.replay and a.no_gui:
        t_last = t0
        for kind, t, payload in read_replay(a.replay):
            if capture:
                capture.write(kind, t, payload)
            pipe.handle(kind, t, payload)
            t_last = t
        s = pipe.close(t_last)
        print(Pipeline.summary_text(s))
        return 0

    if a.replay:
        pipe.state = "REPLAY"
        threading.Thread(target=replay_thread, args=(a.replay, q, speed, stop), daemon=True).start()
    else:
        threading.Thread(target=ble_thread, args=(q, stop, a.name, a.address), daemon=True).start()

    try:
        if a.no_gui:
            last_print = 0.0
            while True:
                try:
                    kind, t, payload = q.get(timeout=0.5)
                    if capture:
                        capture.write(kind, t, payload)
                    if kind == "state" and payload != pipe.state:
                        print(f"[{iso(t)}] {payload}", flush=True)
                    pipe.handle(kind, t, payload)
                except queue.Empty:
                    pass
                now = time.time()
                if now - last_print > 10:
                    last_print = now
                    b = pipe.last_bat[1] if pipe.last_bat else None
                    print(f"[{hms(now - pipe.t0)}] {pipe.state} values={pipe.value_bytes}B/{pipe.value_packet_count}pkt CAN={pipe.can_records} "
                          f"({pipe.current_fps(now)}/s) bat={pipe.battery_frames} "
                          f"vbat={b.vbat_mV if b else '-'} soc={b.soc_pct if b else '-'} "
                          f"errs={dict(pipe.err_counts)} perr={pipe.parse_errors} uartB="
                          f"{'/'.join(str(c.bytes) for c in pipe.uart.values())}", flush=True)
                if pipe.socf_t and pipe.final_loss_t:
                    pipe.write_summary(now)
        else:
            import gui
            lock = threading.Lock()
            worker = threading.Thread(target=pipeline_worker, args=(pipe, lock, q, stop, capture),
                                      daemon=True)
            worker.start()
            try:
                gui.Gui(pipe, lock, bool(a.replay)).run()
            finally:
                stop.set()
                worker.join(timeout=3)
                with lock:
                    t_end = pipe.last_event_t if a.replay else time.time()
                    print(Pipeline.summary_text(pipe.close(t_end)))
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if not pipe.closed:
            print(Pipeline.summary_text(pipe.close(time.time())))
        if capture:
            capture.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
