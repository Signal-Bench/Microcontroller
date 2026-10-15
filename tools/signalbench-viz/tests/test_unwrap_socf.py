"""u32 timestamp unwrapping (per transport, reset on reboot) and aborted-SOCF handling."""
import csv
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import app  # noqa: E402
import sb_parse as sb  # noqa: E402

M = 1 << 32
T0 = 1_760_000_000.0   # Windows localtime() rejects timestamps near the epoch


def test_unwrapper_basic_wrap_and_jitter():
    u = app.Unwrapper()
    assert u(M - 1000, 0.0) == M - 1000
    assert u(M - 10, 0.001) == M - 10
    assert u(5, 0.002) == M + 5                   # wrapped
    assert u(2, 0.002) == M + 2                   # small backwards jitter is NOT a wrap
    assert u(M - 3, 0.002) == M - 3               # late pre-wrap sample stays before the wrap
    assert u(100, 0.003) == M + 100
    assert u.wraps == 1


def test_unwrapper_recovers_wraps_hidden_in_long_gap():
    u = app.Unwrapper()
    u(1_000, 0.0)
    # 2.5 wrap periods of silence (e.g. BLE out for ~3 h): raw alone cannot tell, host time can
    gap_s = 2.5 * M / 1e6
    raw = (1_000 + int(gap_s * 1e6)) % M
    assert u(raw, gap_s) == 1_000 + int(gap_s * 1e6)
    assert u.wraps == 2
    # 6 h of steady 1 s samples: exactly 5 wraps, strictly increasing
    u2, last, true = app.Unwrapper(), -1, 0
    for i in range(6 * 3600):
        true = 123 + i * 1_000_000
        v = u2(true % M, float(i))
        assert v == true and v > last
        last = v
    assert u2.wraps == true // M == 5


def test_unwrapper_reset():
    u = app.Unwrapper()
    u(M - 5, 0.0)
    u(5, 0.0)
    u.reset()
    assert u(7, 1.0) == 7 and u.wraps == 0


def _can_frame(seq, ts):
    return sb.Frame(flags=0, seq=seq, transport=sb.TR_CAN,
                    can=[sb.CanRecord(can_id=0x123, dlc=0, fpga_flags=0x18, status1=0, timestamp=ts)])


def _uart_frame(seq, ts):
    return sb.Frame(flags=0, seq=seq, transport=sb.TR_UART, uart=[sb.UartRun(chan=0, ts_us=ts, data=b"A")])


def _bat_frame(seq, uptime, state):
    return sb.Frame(flags=0, seq=seq, transport=sb.TR_SYSTEM,
                    battery=sb.Battery(uptime, 3700, -100, 50, 1000, 2000, 0, state))


def _rows(run, name):
    with open(os.path.join(run, name), newline="") as f:
        return list(csv.DictReader(f))


def test_pipeline_unwraps_per_transport_and_resets_on_reboot(tmp_path):
    p = app.Pipeline(str(tmp_path / "run"), T0, "test")
    p.on_frame(T0 + 0, _bat_frame(0, 10_000, 0))
    p.on_frame(T0 + 1, _can_frame(0, M - 500_000))
    p.on_frame(T0 + 1, _uart_frame(0, 1_000))          # UART timebase far from CAN's: no cross-talk
    p.on_frame(T0 + 2, _can_frame(1, 500_000))         # CAN wraps
    p.on_frame(T0 + 2, _uart_frame(1, 1_001_000))      # UART does not
    p.on_frame(T0 + 3, _bat_frame(1, 2_000, 0))        # uptime went backwards: reboot
    p.on_frame(T0 + 4, _can_frame(0, 900_000))         # fresh FPGA count after reboot
    p.on_frame(T0 + 4, _uart_frame(0, 900_000))
    s = p.close(T0 + 5)
    can = [int(r["ts_unwrapped"]) for r in _rows(p.run_dir, "can.csv")]
    uart = [int(r["ts_us_unwrapped"]) for r in _rows(p.run_dir, "uart.csv")]
    assert can == [M - 500_000, M + 500_000, 900_000]
    assert uart == [1_000, 1_001_000, 900_000]
    ev = [r["event"] for r in _rows(p.run_dir, "events.csv")]
    assert ev.count("device_reboot") == 1 and s["device_reboots"] == 1


def test_socf_aborted_then_real_socf(tmp_path):
    p = app.Pipeline(str(tmp_path / "run"), T0, "test")
    p.on_connect(T0, "x")
    p.on_frame(T0 + 5, _bat_frame(0, 5_000, 0))
    p.on_frame(T0 + 10, _bat_frame(1, 10_000, sb.STATE_SOCF))
    assert p.socf_t == T0 + 10
    p.on_frame(T0 + 15, _bat_frame(2, 15_000, 3))       # USB plugged in: shutdown aborted
    assert p.socf_t is None and p.socf_aborts == [T0 + 10]
    p.on_disconnect(T0 + 20, "glitch")                  # not a final loss: no SOCF pending
    assert p.final_loss_t is None
    p.on_connect(T0 + 21, "x")
    p.on_frame(T0 + 30, _bat_frame(3, 30_000, sb.STATE_SOCF))
    p.on_disconnect(T0 + 30.5, "board off")
    s = p.close(T0 + 31)
    ev = [r["event"] for r in _rows(p.run_dir, "events.csv")]
    assert ev.count("socf_shutdown") == 2 and ev.count("socf_aborted") == 1
    assert ev.count("ble_lost_final") == 1
    assert s["socf_frame_elapsed_s"] == 30.0 and s["final_ble_loss_note"] == "after SOCF frame"
    assert s["runtime_s"] == 25.0 and len(s["socf_aborted"]) == 1


def test_socf_aborted_after_disconnect_and_reconnect(tmp_path):
    p = app.Pipeline(str(tmp_path / "run"), T0, "test")
    p.on_connect(T0, "x")
    p.on_frame(T0 + 5, _bat_frame(0, 5_000, sb.STATE_SOCF))
    p.on_disconnect(T0 + 5.5, "lost")                   # looked final...
    assert p.final_loss_t == T0 + 5.5
    p.on_connect(T0 + 8, "x")                           # ...but the board came back
    p.on_frame(T0 + 10, _bat_frame(1, 10_000, 3))
    s = p.close(T0 + 11)
    assert s["socf_frame_time"] is None and s["final_ble_loss_time"] is None
    assert len(s["socf_aborted"]) == 1
    assert "first battery frame -> last battery frame" in s["runtime_basis"]
