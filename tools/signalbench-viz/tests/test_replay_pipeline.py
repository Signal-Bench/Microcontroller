"""End-to-end: synthetic discharge -> app.py --replay --no-gui -> CSVs + summary checked
against the generator's independent expectation file."""
import csv
import glob
import json
import os
import subprocess
import sys

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")


def test_replay_headless(tmp_path):
    rp = tmp_path / "synth.jsonl"
    subprocess.run([sys.executable, os.path.join(HERE, "make_synthetic.py"), str(rp), "--seconds", "600"],
                   check=True)
    exp = json.loads((tmp_path / "synth.jsonl.expected.json").read_text())
    out = tmp_path / "runs"
    p = subprocess.run([sys.executable, os.path.join(HERE, "app.py"), "--replay", str(rp), "--no-gui",
                        "--out", str(out)], check=True, capture_output=True, text=True)
    assert "SOCF frame (state2)" in p.stdout
    (run,) = glob.glob(str(out / "run_*_replay"))

    def rows(name):
        with open(os.path.join(run, name), newline="") as f:
            return list(csv.DictReader(f))
    bat, can, ev, uart = rows("battery.csv"), rows("can.csv"), rows("events.csv"), rows("uart.csv")
    s = json.load(open(os.path.join(run, "summary.json")))

    assert len(bat) == exp["battery_frames"]
    assert len(can) == exp["can_records"]
    # invalid gauge sample written as empty cells, not sentinels
    inv = [r for r in bat if r["state"] == "255"]
    assert len(inv) == 1 and inv[0]["vbat_mV"] == "" and inv[0]["current_mA"] == "" \
        and inv[0]["soc_pct"] == ""
    assert bat[-1]["state"] == "2" and bat[-1]["state_name"] == "SOCF shutdown"
    assert int(bat[-1]["vbat_mV"]) == exp["end_vbat_mV"]
    assert all(int(r["current_mA"]) < 0 for r in bat if r["current_mA"] and r["state"] != "3")
    usb = [r for r in bat if r["state"] == "3"]
    assert len(usb) == 1 and int(usb[0]["current_mA"]) > 0   # + = charging

    errs = {}
    for r in can:
        errs[r["err_name"]] = errs.get(r["err_name"], 0) + 1
    assert errs == exp["err_counts"] == s["err_counts"]
    assert sum(int(r["rec_dropped"]) for r in can) == exp["rec_dropped"] == s["rec_dropped"]
    assert sum(int(r["link_dropped"]) for r in can) == exp["link_dropped_rows"]
    assert s["link_dropped"] == exp["link_dropped"] > 0
    assert any(r["ext"] == "1" and len(r["id_hex"]) == 8 for r in can)
    assert any(r["dlc"] == "0" and r["data_hex"] == "" for r in can)

    names = [r["event"] for r in ev]
    assert names[0] == "run_start" and names[-1] == "run_end"
    assert names.count("connect") == exp["connects"] == 2
    assert names.count("disconnect") == exp["disconnects"] == 2
    assert names.count("socf_shutdown") == exp["socf_shutdown_events"] == 2
    assert names.count("socf_aborted") == exp["socf_aborted"] == 1 == len(s["socf_aborted"])
    assert names.count("ble_lost_final") == 1
    i_soc = [i for i, n in enumerate(names) if n == "socf_shutdown"]
    assert i_soc[0] < names.index("socf_aborted") < i_soc[1] < names.index("ble_lost_final")
    ab = [r for r in ev if r["event"] == "socf_aborted"][0]
    assert ab["detail"].startswith("state 3 (on USB)")
    assert names.count("parse_error") == exp["parse_errors"] == s["parse_errors"]

    assert s["socf_frame_elapsed_s"] == exp["socf_elapsed_s"]
    assert abs(s["runtime_s"] - exp["runtime_s"]) < 1e-3
    assert s["start"]["vbat_mV"] == exp["start_vbat_mV"] and s["start"]["soc_pct"] == exp["start_soc"]
    assert s["end"]["vbat_mV"] == exp["end_vbat_mV"] and s["end"]["soc_pct"] == exp["end_soc"]
    assert s["final_ble_loss_note"] == "after SOCF frame"
    lost = [r for r in ev if r["event"] == "ble_lost_final"][0]
    assert float(lost["elapsed_s"]) == exp["final_loss_elapsed_s"]
    assert s["overflow_total"] == exp["overflow_total"]
    assert s["unknown_tlvs"] == exp["unknown_tlvs"]
    assert s["seq_gaps"] == exp["seq_gaps"]
    assert s["runtime_hms"] == "0:09:55"

    # UART: one row per run, per-channel counters match the generator and the summary
    assert len(uart) == exp["uart_rows"]
    labels = {"0": "RS-232 RX (P1.7)", "1": "RS-232 TX (P1.8)", "2": "RS-485 (P1.3/4)"}
    for ch, e in exp["uart"].items():
        rs = [r for r in uart if r["chan"] == ch]
        assert all(r["chan_label"] == labels[ch] for r in rs)
        got = dict(bytes=sum(int(r["nbytes"]) for r in rs), runs=len(rs),
                   framing=sum(int(r["framing_err"]) for r in rs),
                   breaks=sum(int(r["break"]) for r in rs), dropped=sum(int(r["dropped"]) for r in rs))
        assert got == e
        su = s["uart"][ch]
        assert {k: su[k] for k in e} == e and su["label"] == labels[ch]
        assert su["baud"] == exp["uart_baud"][ch]
        assert all(r["baud"] == str(exp["uart_baud"][ch]) for r in rs)
        assert all(len(bytes.fromhex(r["hex"])) == int(r["nbytes"]) == len(r["ascii"]) for r in rs)
    assert all(e["breaks"] == 0 for c, e in exp["uart"].items() if c != "2")
    assert exp["uart"]["2"]["breaks"] > 0 and exp["uart"]["0"]["framing"] > 0
    brk = [r for r in uart if r["break"] == "1"]
    assert all(r["hex"] == "00" and r["status"] == "0x02" and r["ascii"] == "." for r in brk)
    assert any(r["ascii"].startswith("READ 0x") for r in uart if r["chan"] == "0")
    assert [r["event"] for r in ev].count("uart_baud") == 3

    # u32 timestamp unwrapping: one wrap per timebase, monotonic, low 32 bits preserved,
    # and the 64-bit value matches the generator's base + device time (CSV elapsed is ms-rounded)
    M = 1 << 32
    assert s["can_ts_wraps"] == exp["can_ts_wraps"] and s["uart_ts_wraps"] == exp["uart_ts_wraps"]
    assert s["device_reboots"] == 0
    for rows_, raw_k, unw_k, base in ((can, "fpga_ts_bits", "ts_unwrapped", exp["can_ts_base"]),
                                      (uart, "ts_us", "ts_us_unwrapped", exp["uart_ts_base"])):
        unw = [int(r[unw_k]) for r in rows_]
        assert all(int(r[unw_k]) % M == int(r[raw_k]) for r in rows_)
        assert unw[0] < M < unw[-1] and unw == sorted(unw)
        for r in rows_:
            want = base + (float(r["elapsed_s"]) + exp["first_event_since_boot_s"]) * 1e6
            assert abs(int(r[unw_k]) - want) < 4000   # ms rounding + per-run 1 ms offsets
