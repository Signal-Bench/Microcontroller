"""Per-ID statistics (count, rate, period/jitter from device time, changed-byte tracking,
errored records) and bounded sample rings."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import app  # noqa: E402
import sb_parse as sb  # noqa: E402

T0 = 1_760_000_000.0


def rec(cid, data, ts, err=0, ext=False):
    flags = (0x80 if ext else 0) | 0x18 | err
    return sb.CanRecord(can_id=cid, dlc=len(data), data=data, fpga_flags=flags, status1=0, timestamp=ts)


def feed(p, t, *recs):
    p.on_frame(t, sb.Frame(flags=0, seq=0, transport=sb.TR_CAN, can=list(recs)))


def test_id_stats_period_jitter_rate_changes(tmp_path):
    p = app.Pipeline(str(tmp_path / "r"), T0, "t")
    # 0x206 every 1000 us (+-50 us alternating jitter), 0x1FF every 2000 us; 3 s of traffic,
    # delivered in BLE-like batches of 8 records sharing one host time
    batch, ts206, ts1ff = [], 5_000_000, 5_000_000
    for i in range(3000):
        j = 50 if i % 2 else -50
        batch.append(rec(0x206, bytes([0x0B, i & 0xFF, 0, 0x10, 0, 0x88, 0x17, 0]), ts206 + i * 1000 + j))
        if i % 2 == 0:
            batch.append(rec(0x1FF, bytes([0, 0, 9, 0x47, 0, 0, 0, 0]), ts1ff + i * 1000))
        if len(batch) >= 8:
            feed(p, T0 + 1 + i / 1000.0, *batch)
            batch = []
    if batch:
        feed(p, T0 + 4.0, *batch)
    feed(p, T0 + 4.0, rec(0x206, bytes(8), ts206 + 3000 * 1000, err=2))   # errored (CRC) record
    s206, s1ff = p.ids[(0x206, False)], p.ids[(0x1FF, False)]
    assert s206.count == 3001 and s206.errs == 1 and s1ff.count == 1500 and s1ff.errs == 0
    m, jit = s206.period_ms()
    assert abs(m - 1.0) < 0.001 and abs(jit - 0.1) < 0.002        # +-50 us alternating -> 100 us std
    m, jit = s1ff.period_ms()
    assert abs(m - 2.0) < 1e-9 and jit == 0
    # errored record did not overwrite data
    assert s206.data[1] == 2999 & 0xFF
    # byte 1 changes every frame, byte 0 never changed after the first frame
    assert s206.chg[1] > s206.chg[0]
    assert s1ff.gm == "command" and s206.gm == "feedback"
    # rates from the per-second window (the last full second before t=3.9 s elapsed)
    assert 900 <= s206.rate.rate_at(3.9) <= 1100 and 450 <= s1ff.rate.rate_at(3.9) <= 550
    # rings: x is device time anchored to host time -> spacing is exactly 1 ms (plus jitter)
    x, d = s206.ring.recent()
    assert len(x) == 3000 and np.allclose(np.diff(x[::2]), 0.002, atol=1e-9)
    assert d[-1, 1] == 2999 & 0xFF
    # bus load: ~1500 frames/s of ~111-135 bit frames at 1 Mbit/s
    load = p.bus_bits.rate_at(2.5) / 1e6
    assert 0.15 < load < 0.21
    p.close(T0 + 5)


def test_sample_ring_bounded_and_ordered():
    r = app.SampleRing(recent=100, full=50)
    for i in range(10_000):
        r.add(i * 0.001, bytes([i & 0xFF]) * 8)
    x, d = r.recent()
    assert len(x) == 100 and x[0] == 9.9 and x[-1] == 9.999 and (np.diff(x) > 0).all()
    fx, fd = r.full()
    assert 50 <= len(fx) <= 100 and (np.diff(fx) > 0).all() and fx[0] == 0.0
    assert r.ft.shape == (100,) and r.rd.shape == (100, 8)          # memory fixed at creation


def test_id_table_caps(tmp_path):
    p = app.Pipeline(str(tmp_path / "r"), T0, "t")
    for i in range(app.MAX_IDS + 20):
        feed(p, T0 + 1, rec(i, b"\x01", 1000 + i))
    assert len(p.ids) == app.MAX_IDS and p.other_id_records == 20
    assert sum(1 for s in p.ids.values() if s.ring is not None) == app.MAX_RING_IDS
    p.close(T0 + 2)
