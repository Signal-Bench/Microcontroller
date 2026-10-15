"""Memory stays bounded on multi-hour runs: rate series compact, UART scrollback is capped."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import app  # noqa: E402
import sb_parse as sb  # noqa: E402


def test_rate_series_compacts_and_preserves_total():
    r = app.RateSeries()
    for s in range(48 * 3600):              # 48 h at 1 add/s, 3 counts each
        r.add(s + 0.5, 3)
    assert len(r.b) <= app.RateSeries.MAX and r.w >= 32
    assert sum(r.b.values()) == r.total == 3 * 48 * 3600
    xs, ys = r.points()
    assert len(xs) <= app.RateSeries.MAX + 1 and all(abs(y - 3) < 1e-9 for y in ys[:-1])
    assert r.rate_at(48 * 3600) == 3 and len(r.recent) <= 5


def test_uart_run_buffer_capped(tmp_path):
    T0 = 1_760_000_000.0   # Windows localtime() rejects timestamps near the epoch
    p = app.Pipeline(str(tmp_path / "run"), T0, "test")
    run = sb.UartRun(chan=2, ts_us=1, data=bytes(range(200)), status=sb.UART_ST_FRAMING)
    fr = sb.Frame(flags=0, seq=0, transport=sb.TR_UART, uart=[run])
    n = app.UART_RUNS_KEPT + 500
    for i in range(n):
        p.on_frame(T0 + i * 0.001, fr)
    c = p.uart[2]
    assert c.runs == n and len(c.buf) == app.UART_RUNS_KEPT and c.buf[-1][0] == n
    assert c.buf[0][0] == n - app.UART_RUNS_KEPT + 1 and c.bytes == n * 200
    assert len(c.marks) == app.UART_MARKS_KEPT and c.framing == n
    p.close(T0 + n)
