"""Generate a synthetic replay file: a short discharge with mixed CAN + UART (RS-232 x2,
RS-485) traffic, ending in a state-2 (SOCF) frame.

  python make_synthetic.py OUT.jsonl [--seconds 600]

Writes OUT.jsonl (app.py --replay format) and OUT.jsonl.expected.json with the counts a
correct pipeline must reproduce. Deterministic (fixed seed, fixed epoch).
"""
from __future__ import annotations

import argparse
import json
import random
import struct
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sb_parse as sb  # noqa: E402

T0 = 1_760_000_000.0  # fixed epoch for reproducible files


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seconds", type=int, default=600)
    a = ap.parse_args(argv)
    rnd = random.Random(1234)
    dur = a.seconds
    lines = []
    exp = dict(battery_frames=0, can_records=0, err_counts={}, rec_dropped=0, link_dropped=0, link_dropped_rows=0,
               overflow_total=0, parse_errors=0, seq_gaps=2, unknown_tlvs=0, connects=0, disconnects=0)
    seq = {"can": 0, "sys": 0, "uart": 0}
    exp["uart"] = {str(c): dict(bytes=0, runs=0, framing=0, breaks=0, dropped=0) for c in sb.UART_CHANNELS}
    exp["uart_rows"] = 0
    exp["uart_baud"] = {"0": 115200, "1": 115200, "2": 19200}
    rnd_u = random.Random(99)   # separate stream so UART traffic does not perturb CAN

    def rx(t, data):
        lines.append({"t": round(t, 6), "ev": "rx", "hex": data.hex(), "packet_format": "legacy"})

    def ev(t, kind, detail=""):
        lines.append({"t": round(t, 6), "ev": kind, "detail": detail})
        exp[kind + "s"] += 1

    def battery(t, up_ms, vb, cur, soc, rm, fcc, gf, st):
        val = sb.battery_value(up_ms, vb, cur, soc, rm, fcc, gf, st)
        body = sb.tlv(sb.T_TRANSPORT, bytes([sb.TR_SYSTEM])) + sb.tlv(sb.T_BATTERY, val)
        rx(t, sb.build_frame(seq["sys"], body))
        seq["sys"] += 1
        exp["battery_frames"] += 1

    boot = T0 - 30.0                     # board booted 30 s before the app started
    # u32 FPGA timestamps preset near the top so each wraps once inside the run:
    # CAN wraps at T0+207 s (inside the BLE outage), UART at T0+370 s
    CAN_BASE = (1 << 32) - 237_000_000
    UART_BASE = (1 << 32) - 400_000_000
    exp.update(can_ts_base=CAN_BASE, uart_ts_base=UART_BASE, can_ts_wraps=1, uart_ts_wraps=1,
               socf_aborted=1, socf_shutdown_events=2)
    t_conn = T0 + 1.0
    ev(t_conn, "connect", "SYNTH mtu=247")
    outage = (200.0, 215.0)              # BLE dropout window (relative to T0)
    socf_rel = float(dur)
    first_bat_rel = None
    last_valid = None

    # battery frames every 5 s
    t_rel = 5.0
    bat_events = []
    while t_rel < socf_rel:
        bat_events.append(t_rel)
        t_rel += 5.0
    # CAN packets every ~100 ms
    can_events = []
    t_rel = 1.05
    while t_rel < socf_rel:
        can_events.append(t_rel)
        t_rel += rnd.uniform(0.05, 0.15)
    corrupt_at = {can_events[100]: "trunc", can_events[101]: "magic", can_events[300]: "unk"}

    # UART: RS-232 command/response on ch0/ch1 every ~0.4 s, RS-485 (19200 Bd) poll on ch2 ~1 s
    uart_events = []
    t_rel = 1.2
    while t_rel < socf_rel:
        uart_events.append(t_rel)
        t_rel += rnd_u.uniform(0.3, 0.5)
    legacy_at = uart_events[5]           # one frame with a legacy top-level 0x50 (tolerated)

    evs = sorted([(t, "b") for t in bat_events] + [(t, "c") for t in can_events] +
                 [(t, "u") for t in uart_events])
    outage_done = False
    for t_rel, kind in evs:
        if outage[0] <= t_rel < outage[1]:
            if not outage_done:
                ev(T0 + outage[0], "disconnect", "SYNTH link lost")
                outage_done = True
            continue
        if outage_done and t_rel >= outage[1] and exp["connects"] == 1:
            ev(T0 + outage[1], "connect", "SYNTH mtu=247")
        t = T0 + t_rel
        if kind == "b":
            frac = t_rel / socf_rel
            soc = max(1, round(98 * (1 - frac)))
            vb = int(4150 - 800 * frac - (150 * frac ** 6))
            cur = -180 + rnd.randint(-10, 10)
            st = 1 if soc <= 10 else 0
            gf = 0x0004 if st == 1 else 0x0000
            if abs(t_rel - 455.0) < 1e-6:        # USB plugged in during shutdown: SOCF aborted
                st, cur = 3, 450
            if abs(t_rel - 300.0) < 1e-6:       # one unreadable gauge sample
                battery(t, int((t - boot) * 1000), 0xFFFF, 0x7FFF, 0xFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFF)
            else:
                battery(t, int((t - boot) * 1000), vb, cur, soc, int(2000 * soc / 100), 2000, gf, st)
                last_valid = (t_rel, vb, soc)
            if abs(t_rel - 450.0) < 1e-6:        # premature SOCF frame, aborted by the next one
                battery(t + 0.5, int((t + 0.5 - boot) * 1000), vb, cur, soc, int(2000 * soc / 100), 2000,
                        0x0006, sb.STATE_SOCF)
            if first_bat_rel is None:
                first_bat_rel = t_rel
                exp["start_vbat_mV"], exp["start_soc"] = vb, soc
            continue
        if kind == "u":
            ts0 = (UART_BASE + int((t - boot) * 1e6)) & 0xFFFFFFFF
            n = rnd_u.randrange(65536)
            runs = [(0, f"READ 0x{n:04X}\r\n".encode())]
            if rnd_u.random() < 0.5:                       # reply lands in the same SB frame
                runs.append((1, f"OK {n}\r\n".encode()))
            if rnd_u.random() < 0.4:                       # RS-485 Modbus-like binary poll
                runs.append((2, bytes([0x01, 0x03, 0x00, rnd_u.randrange(256), 0x00, 0x02, 0xC4, 0x0B])))
            body = sb.tlv(sb.T_TRANSPORT, bytes([sb.TR_UART]))
            legacy = t_rel == legacy_at
            if legacy:
                body += sb.tlv(sb.T_UART_BAUD, struct.pack("<I", 115200))
            for i, (ch, data) in enumerate(runs):
                st = 0
                x = rnd_u.random()
                if x < 0.02:
                    st = sb.UART_ST_FRAMING
                elif x < 0.03:
                    st = sb.UART_ST_DROPPED
                elif x < 0.04 and ch == 2:
                    st, data = sb.UART_ST_BREAK, b"\x00"
                baud = None if (legacy and ch != 2) else int(exp["uart_baud"][str(ch)])
                body += sb.uart_group(ch, data, ts_us=(ts0 + 1000 * i) & 0xFFFFFFFF, status=st, baud=baud)
                e = exp["uart"][str(ch)]
                e["bytes"] += len(data)
                e["runs"] += 1
                e["framing"] += bool(st & sb.UART_ST_FRAMING)
                e["breaks"] += bool(st & sb.UART_ST_BREAK)
                e["dropped"] += bool(st & sb.UART_ST_DROPPED)
                exp["uart_rows"] += 1
            rx(t, sb.build_frame(seq["uart"], body))
            seq["uart"] += 1
            continue
        # CAN packet with 1..4 record groups
        body = sb.tlv(sb.T_TRANSPORT, bytes([sb.TR_CAN]))
        nrec = rnd.randint(1, 4)
        link = 2 if rnd.random() < 0.01 else 0   # per SB frame, stamped on every group
        for _ in range(nrec):
            ext = rnd.random() < 0.3
            cid = rnd.choice([0x18FF50E5, 0x0CF00400]) if ext else rnd.choice([0x123, 0x7FF, 0x000, 0x456])
            rtr = rnd.random() < 0.05
            dlc = rnd.choice([0, 2, 8, 8, 8])
            data = b"" if (rtr or dlc == 0) else bytes(rnd.randrange(256) for _ in range(dlc))
            err = rnd.choice([0] * 40 + [1, 2, 3, 4, 5, 6])
            flags = (0x80 if ext else 0) | (0x40 if rtr else 0) | (0x10 if err != 4 else 0) | \
                    (0x08 if err != 2 else 0) | err
            st1 = (1 if rnd.random() < 0.01 else 0) | link
            ts = (CAN_BASE + int((t - boot) * 1e6)) & 0xFFFFFFFF
            body += sb.can_group(cid, data, dlc=dlc, fpga_flags=flags, status1=st1, timestamp=ts)
            exp["can_records"] += 1
            exp["err_counts"][sb.ERR_NAMES[err]] = exp["err_counts"].get(sb.ERR_NAMES[err], 0) + 1
            exp["rec_dropped"] += st1 & 1
            exp["link_dropped_rows"] += (st1 >> 1) & 1
        exp["link_dropped"] += 1 if link else 0
        if rnd.random() < 0.01:
            body += sb.tlv(sb.T_OVERFLOW, struct.pack("<H", 7))
            exp["overflow_total"] += 7
        mode = corrupt_at.get(t_rel)
        if mode == "unk":
            body += sb.tlv(0x7E, b"\x01\x02\x03")
            exp["unknown_tlvs"] += 1
        frame = sb.build_frame(seq["can"], body)
        seq["can"] += 1
        if mode == "trunc":
            frame = frame[:-3]
            exp["parse_errors"] += 1
            exp["can_records"] -= nrec
        elif mode == "magic":
            frame = b"XB" + frame[2:]
            exp["parse_errors"] += 1
            exp["can_records"] -= nrec
        if mode in ("trunc", "magic"):
            # the whole frame is rejected: back its records out of the per-code / drop expectations
            fr = sb.parse_frame(sb.build_frame(seq["can"] - 1, body))
            for r in fr.can:
                n = sb.ERR_NAMES[r.err]
                exp["err_counts"][n] -= 1
                exp["rec_dropped"] -= r.rec_dropped
                exp["link_dropped_rows"] -= r.link_dropped
            exp["overflow_total"] -= fr.overflow
            exp["link_dropped"] -= 1 if link else 0
        rx(t, frame)

    # final: regular frame already sent; firmware sends state-2 immediately before kill_power
    t = T0 + socf_rel
    vb, soc = 3290, 1
    battery(t, int((t - boot) * 1000), vb, -175, soc, 20, 2000, 0x0006, sb.STATE_SOCF)
    ev(t + 0.8, "disconnect", "SYNTH link lost (board off)")
    exp.update(end_vbat_mV=vb, end_soc=soc,
               runtime_s=round(socf_rel - first_bat_rel, 3),
               device_uptime_at_socf_s=int((t - boot) * 1000) / 1000)
    exp["err_counts"] = {k: v for k, v in exp["err_counts"].items() if v}

    lines.sort(key=lambda r: r["t"])
    # app elapsed time is measured from the first event in the file
    t_first = lines[0]["t"]
    exp["socf_elapsed_s"] = round(t - t_first, 3)
    exp["first_event_since_boot_s"] = round(t_first - boot, 6)
    exp["final_loss_elapsed_s"] = round(t + 0.8 - t_first, 3)
    with open(a.out, "w", encoding="utf-8") as f:
        for r in lines:
            f.write(json.dumps(r) + "\n")
    with open(a.out + ".expected.json", "w", encoding="utf-8") as f:
        json.dump(exp, f, indent=1)
    print(f"wrote {len(lines)} events to {a.out}; expected -> {a.out}.expected.json")


if __name__ == "__main__":
    main()
