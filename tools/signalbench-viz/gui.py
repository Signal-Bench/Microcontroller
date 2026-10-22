"""Tk + matplotlib GUI: protocol picker (CAN | RS-232 RX | RS-232 TX | RS-485 | Battery) and
one view per protocol. Only the selected view is rendered; all protocols are always parsed
and logged by the Pipeline worker thread (app.py).

Refresh: picker + tables/terminals every TICK_MS (5 Hz); matplotlib plots every PLOT_MS.
All reads of Pipeline state happen under `lock`, kept short (copy, then render).
"""
from __future__ import annotations

import datetime as dt
import time
import tkinter as tk
from tkinter import ttk

import matplotlib
matplotlib.use("TkAgg")
import numpy as np  # noqa: E402
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402
from matplotlib.ticker import FuncFormatter  # noqa: E402

import app  # noqa: E402
import decoders as dec  # noqa: E402
import sb_parse as sb  # noqa: E402

TICK_MS = 200
PLOT_MS = 500
MAX_PLOT_POINTS = 3000
MAX_TABLE_IDS = 300
CHANGE_HIGHLIGHT_S = 0.5
TERM_MAX_LINES = 5000
TERM_RERENDER_RUNS = 4000

COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b", "#e377c2", "#7f7f7f"]
STATE_COLORS = {"CONNECTED": "#2e8b57", "SCANNING": "#b8860b", "CONNECTING": "#b8860b",
                "RECONNECTING": "#b8860b", "NOT FOUND": "#b8860b", "DISCONNECTED": "#c0392b",
                "BT ERROR": "#c0392b", "REPLAY": "#4169e1", "REPLAY DONE": "#4169e1"}
PROTOCOLS = [("VALUES", "Captured values"), ("CAN", "CAN (archive)"), ("U0", sb.UART_CHANNELS[0]), ("U1", sb.UART_CHANNELS[1]),
             ("U2", sb.UART_CHANNELS[2]), ("BAT", "Battery")]


def hms_fmt():
    return FuncFormatter(lambda x, _p: app.hms(x))


_ESC = {0x0D: "\\r", 0x0A: "\\n", 0x09: "\\t", 0x5C: "\\\\"}


def esc(d: bytes) -> str:
    """Printable ASCII as-is, CR/LF/TAB/backslash escaped, everything else as \\xNN."""
    return "".join(_ESC.get(b) or (chr(b) if 0x20 <= b < 0x7F else f"\\x{b:02X}") for b in d)


def decimate(x, *ys, n=MAX_PLOT_POINTS):
    if len(x) <= n:
        return (x,) + ys
    k = -(-len(x) // n)
    return (x[::k],) + tuple(y[::k] for y in ys)


def field_values(d, start, length, big_endian, signed):
    """Vectorised extract_field over an (n, 8) uint8 matrix -> int64 array."""
    cols = d[:, start:start + length].astype(np.int64)
    if not big_endian:
        cols = cols[:, ::-1]
    v = np.zeros(len(d), np.int64)
    for j in range(length):
        v = (v << 8) | cols[:, j]
    if signed:
        sign = 1 << (8 * length - 1)
        v = np.where(v & sign, v - (1 << (8 * length)), v)
    return v


def gm_feedback_arrays(d):
    return dict(angle_deg=field_values(d, 0, 2, True, False) * 360.0 / dec.GM_ANGLE_COUNTS,
                rpm=field_values(d, 2, 2, True, True),
                current=field_values(d, 4, 2, True, True),
                temp_c=d[:, 6].astype(np.int64))


class PlotPanel:
    """A matplotlib figure embedded in a Tk frame."""

    def __init__(self, master, nrows, ylabels, height=5.0, sharex=True):
        self.fig = Figure(figsize=(9, height), dpi=90)
        axs = self.fig.subplots(nrows, 1, sharex=sharex, squeeze=False)[:, 0]
        self.axes = list(axs)
        for ax, lab in zip(self.axes, ylabels):
            ax.set_ylabel(lab)
            ax.grid(True, alpha=0.3)
        self.axes[-1].xaxis.set_major_formatter(hms_fmt())
        self.axes[-1].set_xlabel("elapsed (h:mm:ss)")
        self.fig.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.fig, master=master)
        self.widget = self.canvas.get_tk_widget()
        self.lines = {}

    def line(self, ax_i, key, label=None, color=None, lw=0.9, **kw):
        k = (ax_i, key)
        if k not in self.lines:
            self.lines[k], = self.axes[ax_i].plot([], [], lw=lw, label=label, color=color, **kw)
        return self.lines[k]

    def prune(self, keep):
        for k in list(self.lines):
            if k not in keep:
                self.lines.pop(k).remove()

    def finish(self, legend_axes=()):
        for ax in self.axes:
            ax.relim()
            ax.autoscale_view()
        for i in legend_axes:
            h = [ln for (ai, _k), ln in self.lines.items() if ai == i and ln.get_label()[:1] != "_"]
            if h:
                self.axes[i].legend(handles=h, loc="upper left", fontsize=7, ncol=4)
            elif self.axes[i].get_legend():
                self.axes[i].get_legend().remove()
        self.canvas.draw_idle()


# ============================================================================ CAN view

class CanView:
    def __init__(self, master, g):
        self.g = g
        self.frame = tk.Frame(master)
        self.sel = None                      # selected (can_id, ext)
        self.rows = []                       # keys in table order
        pw = tk.PanedWindow(self.frame, orient=tk.VERTICAL, sashwidth=5)
        pw.pack(fill=tk.BOTH, expand=True)

        top = tk.Frame(pw)
        self.table = tk.Text(top, font=("Consolas", 10), wrap="none", height=12, cursor="arrow")
        self.table.tag_configure("hdr", font=("Consolas", 10, "bold"), background="#e8e8e8")
        self.table.tag_configure("sel", background="#cfe2ff")
        self.table.tag_configure("chg", background="#ffe066")   # configured later = drawn on top
        self.table.tag_configure("err", foreground="#c0392b")
        self.table.bind("<Button-1>", self.on_click)
        self.table.bind("<Key>", lambda e: "break")
        sb_y = tk.Scrollbar(top, command=self.table.yview)
        self.table.configure(yscrollcommand=sb_y.set)
        self.stats = tk.Text(top, width=46, font=("Consolas", 9), bg="#f7f7f7")
        self.stats.pack(side=tk.RIGHT, fill=tk.Y)
        sb_y.pack(side=tk.RIGHT, fill=tk.Y)
        self.table.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        pw.add(top, height=260)

        bottom = tk.Frame(pw)
        ctl = tk.Frame(bottom)
        ctl.pack(side=tk.TOP, fill=tk.X)
        self.sel_label = tk.Label(ctl, text="click an ID in the table to plot it", font=("Consolas", 10),
                                  anchor="w")
        self.sel_label.pack(side=tk.LEFT, padx=4)
        self.window = tk.StringVar(value="Last 10 s")
        ttk.Combobox(ctl, textvariable=self.window, values=["Last 10 s", "Last 60 s", "Full run"],
                     width=10, state="readonly").pack(side=tk.RIGHT, padx=4)
        tk.Label(ctl, text="window").pack(side=tk.RIGHT)
        self.nb = ttk.Notebook(bottom)
        self.nb.pack(fill=tk.BOTH, expand=True)

        # Bytes tab
        f_bytes = tk.Frame(self.nb)
        bctl = tk.Frame(f_bytes)
        bctl.pack(side=tk.TOP, fill=tk.X)
        tk.Label(bctl, text="bytes:").pack(side=tk.LEFT)
        self.byte_on = [tk.BooleanVar(value=True) for _ in range(8)]
        for i, v in enumerate(self.byte_on):
            tk.Checkbutton(bctl, text=f"B{i}", variable=v, fg=COLORS[i]).pack(side=tk.LEFT)
        self.p_bytes = PlotPanel(f_bytes, 1, ["byte value"], height=3.2)
        self.p_bytes.widget.pack(fill=tk.BOTH, expand=True)
        self.nb.add(f_bytes, text="Bytes")

        # Field tab
        f_field = tk.Frame(self.nb)
        fctl = tk.Frame(f_field)
        fctl.pack(side=tk.TOP, fill=tk.X)
        self.f_start = tk.IntVar(value=0)
        self.f_len = tk.IntVar(value=2)
        self.f_be = tk.StringVar(value="big")
        self.f_signed = tk.BooleanVar(value=True)
        self.f_scale = tk.StringVar(value="1")
        self.f_offset = tk.StringVar(value="0")
        tk.Label(fctl, text="start byte").pack(side=tk.LEFT)
        tk.Spinbox(fctl, from_=0, to=7, width=3, textvariable=self.f_start).pack(side=tk.LEFT)
        tk.Label(fctl, text=" length").pack(side=tk.LEFT)
        ttk.Combobox(fctl, values=[1, 2, 3, 4], width=3, textvariable=self.f_len,
                     state="readonly").pack(side=tk.LEFT)
        for txt, val in (("big-endian", "big"), ("little-endian", "little")):
            tk.Radiobutton(fctl, text=txt, value=val, variable=self.f_be).pack(side=tk.LEFT)
        tk.Checkbutton(fctl, text="signed", variable=self.f_signed).pack(side=tk.LEFT)
        tk.Label(fctl, text=" x").pack(side=tk.LEFT)
        tk.Entry(fctl, width=7, textvariable=self.f_scale).pack(side=tk.LEFT)
        tk.Label(fctl, text=" +").pack(side=tk.LEFT)
        tk.Entry(fctl, width=7, textvariable=self.f_offset).pack(side=tk.LEFT)
        self.f_value = tk.Label(fctl, text="", font=("Consolas", 10, "bold"))
        self.f_value.pack(side=tk.LEFT, padx=10)
        self.p_field = PlotPanel(f_field, 1, ["field value"], height=3.2)
        self.p_field.widget.pack(fill=tk.BOTH, expand=True)
        self.nb.add(f_field, text="Field")

        # GM6020 tab
        f_gm = tk.Frame(self.nb)
        self.gm_label = tk.Label(f_gm, text="", font=("Consolas", 9), anchor="w", justify=tk.LEFT)
        self.gm_label.pack(side=tk.TOP, fill=tk.X)
        self.p_gm = PlotPanel(f_gm, 5, ["angle (deg)", "speed (rpm)", "torque I (raw)", "temp (C)",
                                        "command"], height=5.2)
        self.p_gm.widget.pack(fill=tk.BOTH, expand=True)
        self.nb.add(f_gm, text="GM6020 decoded")

        # Bus tab
        f_bus = tk.Frame(self.nb)
        self.p_bus = PlotPanel(f_bus, 2, ["frames/s", "bus load (%)"], height=3.2)
        self.p_bus.widget.pack(fill=tk.BOTH, expand=True)
        self.nb.add(f_bus, text="Bus rate / load")
        pw.add(bottom)

    # ------------------------------------------------------------------
    def on_click(self, ev):
        line = int(self.table.index(f"@{ev.x},{ev.y}").split(".")[0])
        if 2 <= line < 2 + len(self.rows):
            self.sel = self.rows[line - 2]
            self.g.force_plot = True
        return "break"

    def refresh(self, p, now):
        el = now - p.t0
        stats = sorted(p.ids.values(), key=lambda s: (s.ext, s.can_id))
        self.rows = [(s.can_id, s.ext) for s in stats[:MAX_TABLE_IDS]]
        hdr = (f"{'ID':>8} {'T':<3} {'DLC':>3}  {'data':<23}  {'count':>9} {'rate/s':>7} "
               f"{'period ms':>9} {'jitter ms':>9} {'err':>5}  decoder")
        t = self.table
        y = t.yview()[0]
        t.delete("1.0", tk.END)
        t.insert(tk.END, hdr + "\n", "hdr")
        for s in stats[:MAX_TABLE_IDS]:
            key = (s.can_id, s.ext)
            line0 = t.index("end-1c")
            mean, jit = s.period_ms()
            gm = ""
            if s.gm == "feedback":
                gm = f"GM6020 fb M{s.can_id - 0x204}"
            elif s.gm == "command":
                kind, first = dec.GM_COMMAND_IDS[s.can_id]
                gm = f"GM6020 {kind} M{first}-{min(first + 3, 7)}"
            t.insert(tk.END, f"{s.id_str:>8} {'ext' if s.ext else 'std':<3} {s.dlc:>3}  ")
            for i, b in enumerate(s.data[:8]):
                t.insert(tk.END, f"{b:02X}", ("chg",) if now - s.chg[i] < CHANGE_HIGHLIGHT_S else ())
                t.insert(tk.END, " ")
            t.insert(tk.END, "   " * (8 - len(s.data[:8])))
            t.insert(tk.END, f"  {s.count:>9} {s.rate.rate_at(el):>7} "
                             f"{'' if mean is None else f'{mean:.3f}':>9} "
                             f"{'' if jit is None else f'{jit:.3f}':>9} ")
            t.insert(tk.END, f"{s.errs:>5}", ("err",) if s.errs else ())
            t.insert(tk.END, f"  {gm}\n")
            if key == self.sel:
                t.tag_add("sel", line0, f"{line0} lineend")
        if len(stats) > MAX_TABLE_IDS:
            t.insert(tk.END, f"... {len(stats) - MAX_TABLE_IDS} more IDs not shown\n")
        t.yview_moveto(y)

        load = p.bus_bits.rate_at(el) / dec.CAN_BITRATE * 100
        errs = "\n".join(f"  {c} {sb.ERR_NAMES[c]:<15}{p.err_counts.get(c, 0):>10}" for c in range(7))
        self.stats.delete("1.0", tk.END)
        self.stats.insert("1.0", "\n".join([
            f"frames/s now    {p.fps.rate_at(el):>10}",
            f"frames total    {p.can_records:>10}",
            f"unique IDs      {len(p.ids):>10}" + (f" (+{p.other_id_records} rec untracked)"
                                                  if p.other_id_records else ""),
            f"bus load now    {load:>9.1f}%  (@{dec.CAN_BITRATE // 1000} kbit/s,",
            "                  incl. stuff bits)",
            "error records by type:", errs,
            "FPGA flag bits (any record, incl. errored):",
            f"  ack_ok = 0    {p.nack:>10}",
            f"  crc_ok = 0    {p.crc_bad:>10}",
            f"  overload      {p.overloads:>10}",
            f"record dropped  {p.rec_dropped:>10}",
            f"link dropped    {p.link_dropped:>10}",
            f"overflow (TLV)  {p.overflow_total:>10}",
            f"SB seq gaps     {p.seq_gaps:>10}",
        ]))

        s = p.ids.get(self.sel) if self.sel else None
        if s is None:
            self.sel_label.config(text="click an ID in the table to plot it")
        else:
            txt = f"selected {s.id_str} ({'ext' if s.ext else 'std'})  data {s.data.hex(' ').upper()}"
            fb = dec.gm6020_feedback(s.can_id, s.data) if s.gm == "feedback" else None
            cmd = dec.gm6020_command(s.can_id, s.data) if s.gm == "command" else None
            if fb:
                txt += (f"   GM6020 M{fb['motor']}: angle {fb['angle']} ({fb['angle_deg']:.1f} deg) "
                        f"rpm {fb['rpm']} current {fb['current']} temp {fb['temp_c']} C")
            elif cmd:
                txt += f"   GM6020 {cmd['kind']}: " + "  ".join(f"M{m}={v}" for m, v in cmd['motors'].items())
            if s.ring is None:
                txt += "   (no history: ring limit reached)"
            self.sel_label.config(text=txt)

    # ------------------------------------------------------------------
    def _window(self, ring):
        if self.window.get() == "Full run":
            x, d = ring.full()
            xr, dr = ring.recent()
            if len(xr) and (not len(x) or xr[-1] > x[-1]):
                x, d = np.append(x, xr[-1]), np.vstack([d, dr[-1:]])
            return x, d
        x, d = ring.recent()
        span = 10.0 if self.window.get() == "Last 10 s" else 60.0
        if len(x):
            m = x >= x[-1] - span
            x, d = x[m], d[m]
        return x, d

    def snapshot(self, p):
        """Copy what the selected sub-tab needs (under the lock)."""
        tab = self.nb.index(self.nb.select())
        snap = dict(tab=tab)
        if tab in (0, 1):
            s = p.ids.get(self.sel) if self.sel else None
            if s is not None and s.ring is not None:
                snap["sel"] = (s.id_str, s.dlc) + self._window(s.ring)
        elif tab == 2:
            gm = []
            for s in p.ids.values():
                if s.gm and s.ring is not None:
                    gm.append((s.can_id, s.gm, s.data) + self._window(s.ring))
            snap["gm"] = sorted(gm)
        else:
            snap["fps"] = p.fps.points()
            snap["bits"] = p.bus_bits.points()
        return snap

    def plot(self, snap):
        tab = snap["tab"]
        if tab == 0:
            pp = self.p_bytes
            keep = set()
            if "sel" in snap:
                name, dlc, x, d = snap["sel"]
                for i in range(8):
                    if self.byte_on[i].get() and i < max(dlc, 1) and len(x):
                        xs, ys = decimate(x, d[:, i])
                        pp.line(0, i, f"B{i}", COLORS[i]).set_data(xs, ys)
                        keep.add((0, i))
                pp.axes[0].set_title(f"ID {name}: data bytes", fontsize=9)
            pp.prune(keep)
            pp.finish(legend_axes=(0,))
        elif tab == 1:
            pp = self.p_field
            keep = set()
            if "sel" in snap:
                name, dlc, x, d = snap["sel"]
                try:
                    st, ln = int(self.f_start.get()), int(self.f_len.get())
                    scale, off = float(self.f_scale.get()), float(self.f_offset.get())
                except (ValueError, tk.TclError):
                    st, ln, scale, off = 0, 0, 1.0, 0.0
                if 0 <= st and ln >= 1 and st + ln <= 8 and len(x):
                    v = field_values(d, st, ln, self.f_be.get() == "big", self.f_signed.get()) * scale + off
                    xs, ys = decimate(x, v)
                    pp.line(0, "f", None, COLORS[0]).set_data(xs, ys)
                    keep.add((0, "f"))
                    self.f_value.config(text=f"latest {v[-1]:g}")
                    pp.axes[0].set_title(f"ID {name}: bytes {st}..{st + ln - 1} {self.f_be.get()}-endian "
                                         f"{'signed' if self.f_signed.get() else 'unsigned'}", fontsize=9)
            pp.prune(keep)
            pp.finish()
        elif tab == 2:
            pp = self.p_gm
            keep = set()
            lines = []
            for can_id, kind, data, x, d in snap["gm"]:
                if not len(x):
                    continue
                if kind == "feedback":
                    m = can_id - 0x204
                    fb = gm_feedback_arrays(d)
                    c = COLORS[(m - 1) % 8]
                    for ai, key in enumerate(("angle_deg", "rpm", "current", "temp_c")):
                        xs, ys = decimate(x, fb[key])
                        pp.line(ai, ("fb", m), f"M{m} (0x{can_id:03X})", c).set_data(xs, ys)
                        keep.add((ai, ("fb", m)))
                    f = dec.gm6020_feedback(can_id, data)
                    if f:
                        lines.append(f"M{m} 0x{can_id:03X}: angle {f['angle']:>4} ({f['angle_deg']:6.1f} deg) "
                                     f"rpm {f['rpm']:>6} current {f['current']:>6} temp {f['temp_c']:>3} C")
                else:
                    ckind, first = dec.GM_COMMAND_IDS[can_id]
                    for slot in range(4):
                        m = first + slot
                        if m > 7:
                            continue
                        v = field_values(d, 2 * slot, 2, True, True)
                        if not v.any():
                            continue
                        xs, ys = decimate(x, v)
                        pp.line(4, ("cmd", can_id, m), f"M{m} {ckind} (0x{can_id:03X})",
                                COLORS[(m - 1) % 8], ls="--" if ckind == "current" else "-").set_data(xs, ys)
                        keep.add((4, ("cmd", can_id, m)))
                    c = dec.gm6020_command(can_id, data)
                    if c:
                        lines.append(f"0x{can_id:03X} {ckind:<7}: " +
                                     "  ".join(f"M{mm}={vv:>6}" for mm, vv in c["motors"].items()))
            self.gm_label.config(text="\n".join(lines) if lines else
                                 "no GM6020 IDs seen (feedback 0x205-0x20B, commands 0x1FF/0x2FF/0x1FE/0x2FE)")
            pp.prune(keep)
            pp.finish(legend_axes=(0, 4))
        else:
            pp = self.p_bus
            xs, ys = snap["fps"]
            pp.line(0, "fps", None, "#555").set_data(xs, ys)
            xb, yb = snap["bits"]
            pp.line(1, "load", None, "#c0392b").set_data(xb, [v / dec.CAN_BITRATE * 100 for v in yb])
            pp.finish()


# ============================================================================ UART view

class UartView:
    def __init__(self, master, g, chan):
        self.g, self.chan = g, chan
        self.frame = tk.Frame(master)
        ctl = tk.Frame(self.frame)
        ctl.pack(side=tk.TOP, fill=tk.X)
        self.mode = tk.StringVar(value="mixed")
        for txt, val in (("ASCII", "ascii"), ("Hex", "hex"), ("Mixed", "mixed")):
            tk.Radiobutton(ctl, text=txt, value=val, variable=self.mode,
                           command=self.rerender).pack(side=tk.LEFT)
        self.show_ts = tk.BooleanVar(value=True)
        self.pause = tk.BooleanVar(value=False)
        self.autoscroll = tk.BooleanVar(value=True)
        tk.Checkbutton(ctl, text="timestamps", variable=self.show_ts, command=self.rerender).pack(side=tk.LEFT)
        tk.Checkbutton(ctl, text="pause", variable=self.pause).pack(side=tk.LEFT)
        tk.Checkbutton(ctl, text="autoscroll", variable=self.autoscroll).pack(side=tk.LEFT)
        tk.Label(ctl, text="  split packets on gap >").pack(side=tk.LEFT)
        self.gap_ms = tk.StringVar(value="5")
        sp = tk.Spinbox(ctl, from_=0.1, to=10000, increment=1, width=6, textvariable=self.gap_ms,
                        command=self.rerender)
        sp.pack(side=tk.LEFT)
        sp.bind("<Return>", lambda e: self.rerender())
        tk.Label(ctl, text="ms").pack(side=tk.LEFT)
        tk.Button(ctl, text="Clear", command=self.clear).pack(side=tk.LEFT, padx=6)
        self.counters = tk.Label(self.frame, text="", font=("Consolas", 10), anchor="w")
        self.counters.pack(side=tk.TOP, fill=tk.X)

        pw = tk.PanedWindow(self.frame, orient=tk.VERTICAL, sashwidth=5)
        pw.pack(fill=tk.BOTH, expand=True)
        tf = tk.Frame(pw)
        self.text = tk.Text(tf, font=("Consolas", 10), wrap="none", bg="#111", fg="#ddd",
                            insertbackground="#ddd")
        self.text.tag_configure("meta", foreground="#8fa3b8")
        self.text.tag_configure("err", foreground="#ff6b5b", font=("Consolas", 10, "bold"))
        self.text.bind("<Key>", lambda e: "break" if e.keysym not in ("Up", "Down", "Prior", "Next",
                                                                   "Home", "End") else None)
        ys = tk.Scrollbar(tf, command=self.text.yview)
        xs = tk.Scrollbar(tf, orient=tk.HORIZONTAL, command=self.text.xview)
        self.text.configure(yscrollcommand=ys.set, xscrollcommand=xs.set)
        ys.pack(side=tk.RIGHT, fill=tk.Y)
        xs.pack(side=tk.BOTTOM, fill=tk.X)
        self.text.pack(fill=tk.BOTH, expand=True)
        pw.add(tf, height=420)
        pf = tk.Frame(pw)
        self.plot_p = PlotPanel(pf, 1, ["bytes/s"], height=2.2)
        self.plot_p.widget.pack(fill=tk.BOTH, expand=True)
        pw.add(pf)
        self.cleared_at = 0                  # runs with run_no <= this are not shown
        self.full_rerender = False
        self.reset_state()

    def reset_state(self):
        self.rendered = 0                    # last run_no consumed into packets
        self.pkt = None                      # open packet dict
        self.prev_start = None               # (host_t, ts) of the previous packet start

    def clear(self):
        self.cleared_at = self.g.pipe.uart[self.chan].runs
        self.text.delete("1.0", tk.END)
        self.reset_state()
        self.rendered = self.cleared_at

    def rerender(self):
        self.text.delete("1.0", tk.END)
        self.reset_state()
        self.g.force_plot = True
        self.full_rerender = True

    # -------------------------------------------------- packetising
    def _gap_s(self):
        try:
            return max(0.0001, float(self.gap_ms.get()) / 1000.0)
        except ValueError:
            return 0.005

    def _feed(self, run, out):
        run_no, t, ts, data, status, baud = run
        byte_s = 10.0 / (baud or 115200)
        gap = self._gap_s()
        pk = self.pkt
        if pk is not None:
            if ts is not None and pk["end_ts"] is not None:
                idle = (ts - pk["end_ts"]) / 1e6
            else:
                idle = t - pk["last_t"]
            if idle > gap or pk["closed"]:
                out.append(pk)
                pk = None
        if pk is None:
            pk = dict(t=t, ts=ts, data=bytearray(), marks=[], last_t=t, end_ts=None, closed=False)
        pk["data"] += data
        pk["last_t"] = t
        pk["end_ts"] = None if ts is None else ts + len(data) * byte_s * 1e6
        if status & sb.UART_ST_DROPPED:
            pk["marks"].append("<DROPPED-BEFORE>")
        if status & sb.UART_ST_FRAMING:
            pk["marks"].append("<FRAMING>")
        if status & sb.UART_ST_BREAK:
            pk["marks"].append("<BREAK>")
            pk["closed"] = True              # a break ends the packet
        self.pkt = pk

    def _fmt(self, pk):
        """[(text, tag)] for one packet (may span several lines)."""
        out = []
        d = bytes(pk["data"])
        if self.show_ts.get():
            clock = dt.datetime.fromtimestamp(pk["t"]).strftime("%H:%M:%S.%f")[:-3]
            if self.prev_start is None:
                delta = "          "
            else:
                pt, pts = self.prev_start
                dts = ((pk["ts"] - pts) / 1e6) if (pk["ts"] is not None and pts is not None) else pk["t"] - pt
                delta = f"+{dts * 1000:9.3f}ms" if dts < 100 else f"+{dts:9.2f}s "
            prefix = f"{clock} {delta} {len(d):>4}B  "
        else:
            prefix = ""
        self.prev_start = (pk["t"], pk["ts"])
        mode = self.mode.get()
        if mode == "ascii":
            body = [esc(d)]
        else:
            body = []
            for i in range(0, len(d), 32):
                ch = d[i:i + 32]
                h = ch.hex(" ").upper()
                if mode == "mixed":
                    h = f"{h:<95}  |{''.join(chr(b) if 0x20 <= b < 0x7F else '.' for b in ch)}|"
                body.append(h)
        for i, b in enumerate(body):
            out.append((prefix if i == 0 else " " * len(prefix), "meta"))
            out.append((b, ""))
            if i == len(body) - 1 and pk["marks"]:
                out.append(("  " + " ".join(pk["marks"]), "err"))
            out.append(("\n", ""))
        return out

    # -------------------------------------------------- refresh
    def refresh(self, p, now):
        c = p.uart[self.chan]
        el = now - p.t0
        live = c.last_t is not None and now - c.last_t < 1.5
        self.counters.config(text=(
            f"{sb.UART_CHANNELS[self.chan]}  baud {p.baud[self.chan]}  {c.rate.rate_at(el):>6} B/s   "
            f"bytes {c.bytes}  runs {c.runs}   framing {c.framing}  break {c.breaks}  "
            f"dropped {c.dropped}   {'ACTIVE' if live else 'idle'}"))
        if self.pause.get():
            return
        full = self.full_rerender
        self.full_rerender = False
        start = max(self.rendered, self.cleared_at)
        if full:
            runs = [r for r in list(c.buf)[-TERM_RERENDER_RUNS:] if r[0] > self.cleared_at]
        else:
            if c.buf and c.buf[0][0] > start + 1:
                start = c.buf[0][0] - 1          # scrollback overran the buffer
            runs = [r for r in c.buf if r[0] > start] if c.runs > start else []
        done = []
        for r in runs:
            self._feed(r, done)
            self.rendered = r[0]
        # flush the open packet once the line has been idle for the gap (or 0.3 s host time)
        if self.pkt is not None and (self.pkt["closed"] or now - self.pkt["last_t"] > max(self._gap_s(), 0.3)):
            done.append(self.pkt)
            self.pkt = None
        if not done:
            return
        at_end = self.text.yview()[1] >= 0.999
        for pk in done:
            for txt, tag in self._fmt(pk):
                self.text.insert(tk.END, txt, tag or ())
        nlines = int(self.text.index("end-1c").split(".")[0])
        if nlines > TERM_MAX_LINES:
            self.text.delete("1.0", f"{nlines - TERM_MAX_LINES}.0")
        if self.autoscroll.get() and (at_end or full):
            self.text.see(tk.END)

    def snapshot(self, p):
        c = p.uart[self.chan]
        return dict(rate=c.rate.points(), marks=list(c.marks))

    def plot(self, snap):
        pp = self.plot_p
        xs, ys = snap["rate"]
        pp.line(0, "rate", "bytes/s", "#9467bd").set_data(xs, ys)
        keep = {(0, "rate")}
        for name, color, mk in (("framing", "#d62728", "v"), ("break", "#000000", "x"),
                                ("dropped", "#ff7f0e", "o")):
            mx = [x for x, k in snap["marks"] if k == name]
            ln = pp.line(0, name, name, color, lw=0, marker=mk, ms=5)
            ln.set_data(mx, [0] * len(mx))
            keep.add((0, name))
        pp.prune(keep)
        pp.finish(legend_axes=(0,))


# ============================================================================ battery view

class BatteryView:
    def __init__(self, master, g):
        self.g = g
        self.frame = tk.Frame(master)
        self.p = PlotPanel(self.frame, 3, ["VBAT (V)", "I (mA)", "SOC (%)"], height=6)
        self.text = tk.Text(self.frame, width=60, font=("Consolas", 9), bg="#f7f7f7")
        self.text.pack(side=tk.RIGHT, fill=tk.Y)
        self.p.widget.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.socf_artists = []
        self.socf_x = None

    def refresh(self, p, now):
        s = p.summary(now)
        self.text.delete("1.0", tk.END)
        lines = []
        if p.last_bat:
            b = p.last_bat[1]
            lines.append(f"Last: {b.vbat_mV} mV  {b.current_mA} mA  {b.soc_pct} %  [{b.state_name}]\n")
        lines.append(app.Pipeline.summary_text(s))
        self.text.insert("1.0", "\n".join(lines))

    def snapshot(self, p):
        return dict(t=list(p.bat_t), v=list(p.vbat), i=list(p.cur), s=list(p.soc),
                    socf=None if p.socf_t is None else p.socf_t - p.t0)

    def plot(self, snap):
        pp = self.p
        for ai, key, color in ((0, "v", "#1f77b4"), (1, "i", "#d62728"), (2, "s", "#2ca02c")):
            pts = [(t, v) for t, v in zip(snap["t"], snap[key]) if v is not None]
            pp.line(ai, key, None, color).set_data([a for a, _ in pts], [b for _, b in pts])
        if snap["socf"] != self.socf_x:
            for a in self.socf_artists:
                a.remove()
            self.socf_artists = []
            self.socf_x = snap["socf"]
            if self.socf_x is not None:
                for ax in pp.axes:
                    self.socf_artists.append(ax.axvline(self.socf_x, color="#c0392b", ls="--", lw=1))
                self.socf_artists.append(pp.axes[0].annotate(
                    "SOCF", (self.socf_x, 1), xycoords=("data", "axes fraction"), color="#c0392b",
                    ha="right", va="top"))
        pp.finish()


class ValuesView:
    def __init__(self, master, gui):
        self.frame = tk.Frame(master)
        self.last_packet = -1
        self.info = tk.Label(self.frame, font=("Consolas", 11), anchor="w")
        self.info.pack(fill=tk.X, padx=8, pady=8)
        area = tk.Frame(self.frame)
        area.pack(fill=tk.BOTH, expand=True)
        self.text = tk.Text(area, wrap=tk.NONE, font=("Consolas", 10), state=tk.DISABLED)
        scroll = ttk.Scrollbar(area, orient=tk.VERTICAL, command=self.text.yview)
        self.text.configure(yscrollcommand=scroll.set)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self.text.pack(fill=tk.BOTH, expand=True)

    def refresh(self, p, now):
        if p.value_packet_count == self.last_packet:
            return
        self.last_packet = p.value_packet_count
        self.info.configure(text=f"{p.value_bytes} captured bytes in {p.value_packet_count} packets")
        lines = []
        for t, fr in p.value_packets:
            lines.append(f"+{t - p.t0:.3f}s  {fr.transport_name}  {len(fr.payload)} bytes  "
                         f"battery={fr.battery_pct}  FPGA={fr.fpga_errors:02X} MCU={fr.mcu_errors:02X}")
            for start in range(0, len(fr.payload), 16):
                chunk = fr.payload[start:start + 16]
                ascii_text = "".join(chr(b) if 0x20 <= b < 0x7F else "." for b in chunk)
                lines.append(f"  {chunk.hex(' ').upper():47}  {ascii_text}")
        self.text.configure(state=tk.NORMAL)
        self.text.delete("1.0", tk.END)
        self.text.insert(tk.END, "\n".join(lines))
        self.text.see(tk.END)
        self.text.configure(state=tk.DISABLED)

    def snapshot(self, p):
        return None


# ============================================================================ main window

class Gui:
    def __init__(self, pipe, lock, replay):
        self.pipe, self.lock, self.replay = pipe, lock, replay
        self.force_plot = True
        self.last_plot = 0.0
        self.last_summary = 0.0
        self.closed = False
        self.root = tk.Tk()
        self.root.title("SignalBench bench visualizer - CAN / RS-232 / RS-485 / battery")
        self.root.geometry("1500x950")
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        top = tk.Frame(self.root)
        top.pack(side=tk.TOP, fill=tk.X)
        self.status = tk.Label(top, text="STARTING", font=("Segoe UI", 14, "bold"), fg="white",
                               bg="#555", padx=12, pady=3)
        self.status.pack(side=tk.LEFT)
        self.info = tk.Label(top, text="", font=("Consolas", 10), anchor="w")
        self.info.pack(side=tk.LEFT, padx=10)

        body = tk.Frame(self.root)
        body.pack(fill=tk.BOTH, expand=True)
        self.picker = tk.Frame(body, width=230, bg="#f0f0f0")
        self.picker.pack(side=tk.LEFT, fill=tk.Y)
        self.picker.pack_propagate(False)
        self.content = tk.Frame(body)
        self.content.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.views = {"VALUES": ValuesView(self.content, self), "CAN": CanView(self.content, self), "U0": UartView(self.content, self, 0),
                      "U1": UartView(self.content, self, 1), "U2": UartView(self.content, self, 2),
                      "BAT": BatteryView(self.content, self)}
        self.items = {}
        tk.Label(self.picker, text="PROTOCOL", bg="#f0f0f0", font=("Segoe UI", 9, "bold"),
                 fg="#666").pack(anchor="w", padx=8, pady=(8, 2))
        for key, name in PROTOCOLS:
            fr = tk.Frame(self.picker, bg="#f0f0f0", bd=1, relief=tk.FLAT, cursor="hand2")
            fr.pack(fill=tk.X, padx=4, pady=2)
            led = tk.Canvas(fr, width=14, height=14, bg="#f0f0f0", highlightthickness=0)
            led.create_oval(2, 2, 12, 12, fill="#bbb", outline="", tags="led")
            led.grid(row=0, column=0, rowspan=2, padx=(6, 4))
            nl = tk.Label(fr, text=name, bg="#f0f0f0", font=("Segoe UI", 10, "bold"), anchor="w")
            nl.grid(row=0, column=1, sticky="w")
            sl = tk.Label(fr, text="", bg="#f0f0f0", font=("Consolas", 8), anchor="w", fg="#444")
            sl.grid(row=1, column=1, sticky="w")
            for w in (fr, led, nl, sl):
                w.bind("<Button-1>", lambda e, k=key: self.select(k))
            self.items[key] = dict(frame=fr, led=led, name=nl, stats=sl, last_err=0, err_until=0.0)
        tk.Label(self.picker, text="All protocols are logged\nwhichever view is shown.",
                 bg="#f0f0f0", fg="#777", font=("Segoe UI", 8), justify=tk.LEFT).pack(
            side=tk.BOTTOM, anchor="w", padx=8, pady=8)
        self.current = None
        self.select("VALUES")
        self._after = self.root.after(TICK_MS, self.tick)

    def run(self):
        self.root.mainloop()

    def now(self):
        return self.pipe.last_event_t if self.replay else time.time()

    def select(self, key):
        if self.current == key:
            return
        if self.current:
            self.views[self.current].frame.pack_forget()
            self.items[self.current]["frame"].configure(relief=tk.FLAT, bg="#f0f0f0")
        self.current = key
        self.views[key].frame.pack(fill=tk.BOTH, expand=True)
        it = self.items[key]
        it["frame"].configure(relief=tk.SOLID, bg="#dde8f5")
        if isinstance(self.views[key], UartView):
            self.views[key].rerender()
        self.force_plot = True

    def _picker(self, p, now):
        el = now - p.t0

        def set_item(key, active, errs, text):
            it = self.items[key]
            if errs > it["last_err"]:
                it["err_until"] = time.time() + 2.0
            it["last_err"] = errs
            color = "#e0a100" if time.time() < it["err_until"] else ("#2ecc71" if active else "#bbb")
            it["led"].itemconfigure("led", fill=color)
            it["stats"].configure(text=text)

        set_item("VALUES", p.last_value_t is not None and now - p.last_value_t < 1.5,
                 p.hdr_dropped, f"{p.value_bytes} B in {p.value_packet_count} packets")
        can_err = sum(v for k, v in p.err_counts.items() if k)
        set_item("CAN", p.last_can_t is not None and now - p.last_can_t < 1.5, can_err,
                 f"{p.fps.rate_at(el):>5} fr/s  {p.can_records:>9}\n"
                 f"{len(p.ids)} IDs  err {can_err}")
        for c in range(3):
            u = p.uart[c]
            e = u.framing + u.breaks + u.dropped
            set_item(f"U{c}", u.last_t is not None and now - u.last_t < 1.5, e,
                     f"{u.rate.rate_at(el):>5} B/s  {u.bytes:>9} B\nerr {e}  baud {p.baud[c]}")
        b = p.last_bat[1] if p.last_bat else None
        last_b = (p.t0 + p.bat_t[-1]) if p.bat_t else None
        set_item("BAT", last_b is not None and now - last_b < 12, 0,
                 (f"{b.vbat_mV} mV  {b.soc_pct}%\n{b.state_name}" if b else "no battery frame yet")
                 + (f"  SOCF!" if p.socf_t else ""))

    def tick(self):
        if self.closed:
            return
        t_start = time.time()
        view = self.views[self.current]
        snap = None
        with self.lock:
            p = self.pipe
            now = self.now()
            st = p.state
            self.status.config(text=("REPLAY: " + st) if self.replay and st == "CONNECTED" else st,
                               bg=STATE_COLORS.get(st, "#555"))
            rx_age = "n/a" if p.last_rx_t is None else f"{max(0.0, now - p.last_rx_t):.1f} s ago"
            wire_status = ""
            if p.fpga_error_indicator is not None:
                capacity = "unavailable" if p.header_battery_pct is None else f"{p.header_battery_pct}%"
                wire_status = (f"battery {capacity}   FPGA 0x{p.fpga_error_indicator:02X}   "
                               f"MCU 0x{p.mcu_error_indicator:02X}   ")
                details = []
                if p.fpga_error_indicator:
                    details.append("FPGA: " + "; ".join(sb.decode_fpga_errors(p.fpga_error_indicator)))
                if p.mcu_error_indicator:
                    details.append("MCU: " + "; ".join(sb.decode_mcu_errors(p.mcu_error_indicator)))
                if details:
                    wire_status += " | ".join(details) + "   "
            self.info.config(text=f"elapsed {app.hms(now - p.t0)}   last packet {rx_age}   "
                                  f"{wire_status}logs: {p.run_dir}")
            self._picker(p, now)
            view.refresh(p, now)
            wall = time.time()
            if self.force_plot or wall - self.last_plot >= PLOT_MS / 1000:
                snap = view.snapshot(p)
            if p.socf_t is not None and p.final_loss_t is not None and wall - self.last_summary > 1:
                p.write_summary(now)
                self.last_summary = wall
        if snap is not None:
            self.force_plot = False
            self.last_plot = time.time()
            view.plot(snap)
        # keep the loop at ~5 Hz but never starve Tk if a refresh was slow
        spent = int((time.time() - t_start) * 1000)
        try:                                  # exactly one pending tick, even if tick() is called directly
            self.root.after_cancel(self._after)
        except (tk.TclError, ValueError):
            pass
        self._after = self.root.after(max(20, TICK_MS - spent), self.tick)

    def close(self):
        self.closed = True
        try:
            self.root.after_cancel(self._after)
        except (tk.TclError, ValueError):
            pass
        self.root.destroy()
