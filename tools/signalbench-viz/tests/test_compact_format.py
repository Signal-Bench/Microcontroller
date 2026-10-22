"""Independent v2 wire vectors and compatibility with archived v1 captures."""
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import sb_parse as sb


# Sequence 2, uptime 0x12345, 3712 mV, -250 mA, 57%, 640/1150 mAh.
BATTERY = bytes.fromhex("45 23 01 00 80 0E 06 FF 39 80 02 7E 04 89 01 00")
V1 = bytes.fromhex("53 42 01 00 02 00 15 00 01 01 10 B0 10") + BATTERY
V2 = bytes.fromhex("53 42 02 10 02 00 12 B0 10") + BATTERY


def test_compact_battery_preserves_measurements_and_saves_four_bytes():
    old, new = sb.parse_frame(V1), sb.parse_frame(V2)
    assert old.battery == new.battery
    assert new.seq == 2 and new.flags == 0 and new.transport == sb.TR_SYSTEM
    assert new.battery.current_mA == -250 and new.battery.soc_pct == 57
    assert len(V1) == 29 and len(V2) == 25
    assert new.raw == V2
    body = bytes.fromhex("01 01 10 B0 10") + BATTERY
    assert sb.build_frame(2, body, version=2) == V2


def test_compact_link_stats_and_shutdown_state():
    stats = bytes.fromhex("04 03 02 01 00 00 01 00 07 00 00 00 00 00 00 00 CD AB 00 00 FF FF FF FF")
    raw = bytes.fromhex("53 42 02 10 FF FF 2C B0 10") + BATTERY[:-1] + b"\x02" + b"\xB2\x18" + stats
    frame = sb.parse_frame(raw)
    assert len(raw) == 51 and frame.seq == 65535 and frame.battery.state == 2
    assert frame.unknown_tlvs == [(0xB2, stats)]


def test_compact_can_flags_are_decoded_to_the_original_flag_bits():
    raw = bytes.fromhex("53 42 02 63 34 12 0D 03 02 2C 01 40 04 23 01 00 00 41 01 00")
    frame = sb.parse_frame(raw)
    assert frame.transport == sb.TR_CAN and frame.flags == 3 and frame.seq == 0x1234
    assert frame.overflow == 300 and frame.can[0].can_id == 0x123


def test_mixed_version_notifications_and_truncated_tail():
    frames, errors = sb.split_packet(V1 + V2 + V1)
    assert errors == [] and [f.raw for f in frames] == [V1, V2, V1]
    frames, errors = sb.split_packet(V2 + V1[:-1])
    assert [f.raw for f in frames] == [V2] and len(errors) == 1
    for n in range(len(V2)):
        with pytest.raises(sb.ParseError):
            sb.parse_frame(V2[:n], packet_format="legacy")


def test_compact_packets_reach_the_logging_and_shutdown_pipeline(tmp_path):
    import csv
    import app

    start = 1_760_000_000.0
    pipeline = app.Pipeline(str(tmp_path / "run"), start, "test")
    pipeline.on_connect(start, "test")
    pipeline.on_packet(start + 5, V1)
    final = bytes.fromhex("53 42 02 10 03 00 12 B0 10") + BATTERY[:-1] + b"\x02"
    pipeline.on_packet(start + 10, final)
    pipeline.on_disconnect(start + 11, "power off")
    summary = pipeline.close(start + 12)
    assert summary["parse_errors"] == 0 and pipeline.battery_frames == 2
    assert pipeline.socf_t == start + 10 and pipeline.final_loss_t == start + 11
    with open(os.path.join(pipeline.run_dir, "battery.csv"), newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert [row["state"] for row in rows] == ["0", "2"]
    assert all(row["current_mA"] == "-250" and row["soc_pct"] == "57" for row in rows)


@pytest.mark.parametrize("raw, reason", [
    (bytes.fromhex("53 42 02 90 02 00 12") + V2[7:], "reserved"),
    (V2 + b"\x00", "length mismatch"),
    (bytes.fromhex("53 42 02 10 00 00 03 01 01 10"), "forbidden"),
    (bytes.fromhex("53 42 02 10 00 00 EE") + bytes(238), "exceeds"),
    (bytes.fromhex("53 42 02 10 00 00 02 B0 10"), "overruns"),
    (bytes.fromhex("53 42 03 10 00 00 00"), "version"),
])
def test_compact_rejects_malformed_packets(raw, reason):
    with pytest.raises(sb.ParseError, match=reason):
        sb.parse_frame(raw)
    assert sb.split_packet(raw)[1]


def test_compact_frame_limit_and_all_metadata_values():
    body = sb.tlv(sb.T_TRANSPORT, b"\x01") + sb.tlv(0x22, bytes(range(235)))
    raw = sb.build_frame(65536, body, version=2)
    assert len(raw) == 244 and sb.parse_frame(raw).seq == 0
    with pytest.raises(ValueError, match="exceeds"):
        sb.build_frame(0, body + b"\xEE\x00", version=2)
    for transport in range(32):
        for flags in range(4):
            frame = sb.parse_frame(bytes([0x53, 0x42, 2, transport | flags << 5, 0, 0, 0]))
            assert frame.transport == transport and frame.flags == flags


def test_compact_fuzz_only_raises_parseerror():
    rnd = random.Random(2026)
    for _ in range(5000):
        raw = bytearray(V2)
        for _ in range(rnd.randrange(1, 5)):
            raw[rnd.randrange(len(raw))] = rnd.randrange(256)
        if rnd.randrange(2):
            del raw[rnd.randrange(len(raw)):]
        try:
            sb.parse_frame(raw)
        except sb.ParseError:
            pass
        sb.split_packet(raw)
