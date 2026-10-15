"""Three requested status bytes followed directly by existing TLVs."""
import csv
import json
import os
import random
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import app
import sb_parse as sb


PACKET = bytes.fromhex("39 04 08 01 01 04 52 01 00 50 04 00 C2 01 00 54 04 10 27 00 00 51 02 41 54")


def test_status_prefix_and_uart_data():
    frame = sb.parse_frame(PACKET)
    assert len(PACKET) == 25 and frame.wire_format == "status" and frame.seq is None
    assert frame.battery_pct == 57 and frame.fpga_errors == 4 and frame.mcu_errors == 8
    assert frame.transport == sb.TR_UART and frame.battery is None
    assert frame.uart[0].data == b"AT" and frame.uart[0].ts_us == 10000
    assert sb.build_status_frame(PACKET[3:], 57, 4, 8) == PACKET


def test_full_packet_and_unknown_capacity():
    raw = PACKET[:-4] + b"\x51\xDD" + bytes(221)
    assert len(raw) == 244 and len(sb.parse_frame(raw).uart[0].data) == 221
    frame = sb.parse_frame(b"\xFF\x80\x10" + PACKET[3:])
    assert frame.battery_pct is None and frame.fpga_errors == 128 and frame.mcu_errors == 16


@pytest.mark.parametrize("battery", [0, 1, 50, 100, 255])
def test_capacity_boundaries_and_error_bitmasks(battery):
    frame = sb.parse_frame(bytes([battery, 255, 255]) + PACKET[3:])
    assert frame.battery_pct == (None if battery == 255 else battery)
    assert frame.fpga_errors == 255 and frame.mcu_errors == 255


def test_packet_boundaries_and_malformed_tlvs():
    for n in list(range(6)) + list(range(7, len(PACKET))):
        with pytest.raises(sb.ParseError):
            sb.parse_frame(PACKET[:n], packet_format="status")
    for bad in [bytes([101, 0, 0]) + PACKET[3:], PACKET + b"\xEE",
                PACKET + b"\x01\x01\x04", PACKET[:3] + PACKET[6:],
                PACKET + bytes(244)]:
        with pytest.raises(sb.ParseError):
            sb.parse_frame(bad, packet_format="status")
    # The format uses the notification boundary, so a plausible concatenation
    # cannot be recovered as two packets (its bytes can form valid unknown TLVs).
    frames, errors = sb.split_packet(PACKET + PACKET, packet_format="status")
    assert not errors and len(frames) == 1 and frames[0].raw == PACKET + PACKET


def test_prefix_resembling_old_magic_is_not_silently_misdecoded():
    # Both a valid 83% status-prefix CAN packet and a valid old v2 SPI frame.
    collision = bytes.fromhex("53 42 02 01 01 03 08 07 06 AA BB CC DD EE FF")
    assert sb.parse_frame(collision, packet_format="status").transport == sb.TR_CAN
    assert sb.parse_frame(collision, packet_format="legacy").transport == sb.TR_SPI
    with pytest.raises(sb.ParseError, match="ambiguous"):
        sb.parse_frame(collision)
    assert sb.split_packet(collision)[1]
    assert sb.split_packet(collision, packet_format="status")[0][0].battery_pct == 83


def test_status_pipeline_logs_headers_and_replays_csv_without_sequence(tmp_path):
    start = 1_760_000_000.0
    pipeline = app.Pipeline(str(tmp_path / "run"), start, "ble:test")
    pipeline.on_packet(start + 5, PACKET)
    final = PACKET[:-2] + b"BC"
    pipeline.on_packet(start + 5, final)  # identical host time still means distinct packets
    summary = pipeline.close(start + 6)
    assert summary["parse_errors"] == 0 and summary["seq_gaps"] == 0
    assert summary["header_battery_pct"] == 57 and summary["fpga_error_indicator"] == 4
    assert summary["battery_frames"] == 0 and summary["uart_sb_frames"] == 2
    with open(os.path.join(pipeline.run_dir, "uart.csv"), newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert [row["sb_seq"] for row in rows] == ["", ""]
    assert [row["packet_index"] for row in rows] == ["1", "2"]
    assert all(row["fpga_errors"] == "4" and row["mcu_errors"] == "8" for row in rows)
    replay = tmp_path / "replay.jsonl"
    subprocess.run([sys.executable, os.path.join(HERE, "csv2replay.py"), pipeline.run_dir, str(replay)], check=True)
    records = [json.loads(line) for line in replay.read_text().splitlines()]
    assert [bytes.fromhex(r["hex"]) for r in records if r["ev"] == "rx"] == [PACKET, final]
    assert all(r["packet_format"] == "status" for r in records if r["ev"] == "rx")


def test_capture_labels_resolve_legacy_magic_collision(tmp_path):
    collision = bytes.fromhex("53 42 02 01 01 03 08 07 06 AA BB CC DD EE FF")
    path = tmp_path / "raw.jsonl"
    capture = app.Capture(path, "status")
    capture.write("rx", 1000, collision)
    capture.close()
    pipeline = app.Pipeline(str(tmp_path / "auto"), 1000, "replay:test")
    for event in app.read_replay(path):
        pipeline.handle(*event)
    summary = pipeline.close(1001)
    assert summary["parse_errors"] == 0 and summary["header_battery_pct"] == 83
    # An explicit caller choice still overrides capture metadata.
    pipeline = app.Pipeline(str(tmp_path / "legacy"), 1000, "replay:test", "legacy")
    for event in app.read_replay(path):
        pipeline.handle(*event)
    summary = pipeline.close(1001)
    assert summary["parse_errors"] == 0 and summary["header_battery_pct"] is None


def test_status_fuzz_raises_only_parseerror():
    rnd = random.Random(20261015)
    for _ in range(5000):
        raw = bytearray(PACKET)
        for _ in range(rnd.randrange(1, 5)):
            raw[rnd.randrange(len(raw))] = rnd.randrange(256)
        try:
            sb.parse_frame(raw, packet_format="status")
        except sb.ParseError:
            pass
        sb.split_packet(raw, packet_format="status")
