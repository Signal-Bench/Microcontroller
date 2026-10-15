"""Rebuild a replay file (app.py --replay JSONL) from a run folder's CSV logs.

  python csv2replay.py RUN_DIR OUT.jsonl [--range 208.5:211.5 ...]

Re-encodes every can.csv / uart.csv / battery.csv row (optionally only those whose elapsed_s is
inside one of the --range windows) back into SB frames, grouped as they arrived (same host
time + sb_seq + transport = one SB frame / BLE notification). Byte-exact for everything the CSV
keeps (IDs, DLC, data, FPGA flags, drop bits, timestamps, overflow, battery fields, UART runs);
the original TLV order inside a frame is the firmware's own order. Host times have the CSV's
1 ms resolution.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sb_parse as sb  # noqa: E402


def epoch(s):
    return dt.datetime.fromisoformat(s).timestamp()


def in_ranges(el, ranges):
    return not ranges or any(a <= el <= b for a, b in ranges)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("out")
    ap.add_argument("--range", action="append", default=[], help="elapsed_s window A:B (repeatable)")
    a = ap.parse_args(argv)
    ranges = [tuple(float(x) for x in r.split(":")) for r in a.range]
    groups = {}   # (t, transport, seq) -> list of TLV bytes, header flags, overflow

    def grp(t, tr, seq, flags=0):
        k = (t, tr, seq)
        if k not in groups:
            groups[k] = dict(body=[], flags=flags, overflow=0)
        return groups[k]

    path = os.path.join(a.run_dir, "can.csv")
    if os.path.exists(path):
        with open(path, newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                if not in_ranges(float(r["elapsed_s"]), ranges):
                    continue
                g = grp(epoch(r["host_time"]), sb.TR_CAN, int(r["sb_seq"]), int(r["sb_flags"], 16))
                if r.get("sb_overflow"):
                    g["overflow"] = int(r["sb_overflow"])
                data = bytes.fromhex(r["data_hex"]) if r["data_hex"] else b""
                status1 = int(r["rec_dropped"] or 0) | (int(r["link_dropped"] or 0) << 1)
                g["body"].append(sb.can_group(
                    int(r["id_hex"], 16), data, dlc=int(r["dlc"]),
                    fpga_flags=int(r["fpga_flags"], 16) if r["fpga_flags"] else 0x18, status1=status1,
                    timestamp=int(r["fpga_ts_bits"]) if r["fpga_ts_bits"] else None))
    path = os.path.join(a.run_dir, "uart.csv")
    if os.path.exists(path):
        with open(path, newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                if not in_ranges(float(r["elapsed_s"]), ranges) or int(r["chan"]) > 3:
                    continue
                g = grp(epoch(r["host_time"]), sb.TR_UART, int(r["sb_seq"]))
                st = int(r["status"], 16) if r["status"] else 0
                g["body"].append(sb.uart_group(int(r["chan"]), bytes.fromhex(r["hex"]),
                                               ts_us=int(r["ts_us"]) if r["ts_us"] else None,
                                               status=st, baud=int(r["baud"]) if r["baud"] else None))
    path = os.path.join(a.run_dir, "battery.csv")
    if os.path.exists(path):
        with open(path, newline="", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                if not in_ranges(float(r["elapsed_s"]), ranges):
                    continue

                def v(k, na):
                    return na if r[k] == "" else int(r[k], 16) if r[k].startswith("0x") else int(r[k])
                val = sb.battery_value(int(r["uptime_ms"]), v("vbat_mV", 0xFFFF), v("current_mA", 0x7FFF),
                                       v("soc_pct", 0xFF), v("rm_mAh", 0xFFFF), v("fcc_mAh", 0xFFFF),
                                       v("gauge_flags", 0xFFFF), int(r["state"]))
                grp(epoch(r["host_time"]), sb.TR_SYSTEM, int(r["sb_seq"]))["body"].append(
                    sb.tlv(sb.T_BATTERY, val))
    lines = []
    for (t, tr, seq), g in sorted(groups.items(), key=lambda kv: kv[0][0]):
        body = sb.tlv(sb.T_TRANSPORT, bytes([tr]))
        if g["overflow"]:
            body += sb.tlv(sb.T_OVERFLOW, struct.pack("<H", g["overflow"]))
        body += b"".join(g["body"])
        lines.append({"t": round(t, 6), "ev": "rx", "hex": sb.build_frame(seq, body, g["flags"]).hex()})
    if lines:
        lines.insert(0, {"t": lines[0]["t"], "ev": "connect", "detail": f"csv2replay {os.path.basename(a.run_dir)}"})
    with open(a.out, "w", encoding="utf-8") as f:
        for ln in lines:
            f.write(json.dumps(ln) + "\n")
    print(f"wrote {len(lines)} events ({len(groups)} SB frames) to {a.out}")


if __name__ == "__main__":
    main()
