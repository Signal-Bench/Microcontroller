"""Replay a slice of the real 2026-10-11 GM6020 bench capture (rebuilt from can.csv by
csv2replay.py) through the full headless pipeline and check it reproduces the original rows."""
import csv
import glob
import hashlib
import json
import os
import subprocess
import sys

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
FIX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fixtures")
sys.path.insert(0, HERE)
import app  # noqa: E402
import decoders as dec  # noqa: E402


def test_real_slice_headless(tmp_path):
    exp = json.load(open(os.path.join(FIX, "real_gm6020_slice.expected.json")))
    out = tmp_path / "runs"
    subprocess.run([sys.executable, os.path.join(HERE, "app.py"), "--replay",
                    os.path.join(FIX, "real_gm6020_slice.jsonl"), "--packet-format", "legacy", "--no-gui", "--out", str(out)],
                   check=True, capture_output=True, text=True)
    (run,) = glob.glob(str(out / "run_*_replay"))
    rows = list(csv.DictReader(open(os.path.join(run, "can.csv"), newline="")))
    assert len(rows) == exp["can_rows"]
    per_id, errs = {}, {}
    for r in rows:
        per_id[r["id_hex"]] = per_id.get(r["id_hex"], 0) + 1
        errs[r["err_name"]] = errs.get(r["err_name"], 0) + 1
    assert per_id == exp["per_id"] and errs == exp["err_counts"]
    sha = hashlib.sha256("\n".join(r["id_hex"] + "," + r["dlc"] + "," + r["data_hex"] + "," + r["fpga_flags"]
                                   + "," + r["fpga_ts_bits"] for r in rows).encode()).hexdigest()
    assert sha == exp["data_hex_sha"]          # byte-exact round trip of every record
    ref = [r for r in rows if r["data_hex"] == "0B D5 00 10 00 88 17 00"]
    assert len(ref) == 1 and ref[0]["host_time"] == exp["ref_row"]["host_time"]
    assert ref[0]["fpga_ts_bits"] == exp["ref_row"]["fpga_ts_bits"]
    bat = list(csv.DictReader(open(os.path.join(run, "battery.csv"), newline="")))
    assert len(bat) == exp["battery_rows"] and bat[0]["state_name"] == "on USB"


def test_real_slice_id_stats(tmp_path):
    rp = os.path.join(FIX, "real_gm6020_slice.jsonl")
    p = app.Pipeline(str(tmp_path / "r"), app.first_replay_time(rp), "t", "legacy")
    last = None
    for kind, t, payload in app.read_replay(rp):
        p.handle(kind, t, payload)
        last = t
    s206, s1ff = p.ids[(0x206, False)], p.ids[(0x1FF, False)]
    m, jit = s206.period_ms()
    assert abs(m - 1.0) < 0.01 and jit < 0.05                   # ~1 kHz motor feedback
    m, jit = s1ff.period_ms()
    assert abs(m - 2.0) < 0.02 and jit < 0.05                   # ~500 Hz voltage command
    assert s206.gm == "feedback" and s1ff.gm == "command"
    fb = dec.gm6020_feedback(0x206, s206.data)
    assert fb["motor"] == 2 and 0 <= fb["angle"] < 8192
    # the 16 stuff-error records are counted per ID and don't pollute data
    assert p.ids[(0x01F, False)].errs == 12 and p.err_counts[1] == 14
    # ring x is device time: 0x206 samples ~1 ms apart over the 3 s slice
    x, _d = s206.ring.recent()
    import numpy as np
    dx = np.diff(x)
    assert abs(np.median(dx) - 0.001) < 1e-4 and x[-1] - x[0] > 2.5
    # bus load from the real traffic: ~1500 frames/s x ~111-135 bits -> roughly 17-20 %
    load = max(p.bus_bits.rate_at(e) for e in range(int(last - p.t0) - 2, int(last - p.t0) + 1)) / 1e6
    assert 0.12 < load < 0.25
    p.close(last)
