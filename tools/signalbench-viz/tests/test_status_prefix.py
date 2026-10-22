"""Five-byte battery/error/protocol/length header followed by captured bytes."""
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


PACKET = sb.build_value_frame(sb.TR_UART, sb.uart_group(0, b"AT", ts_us=10000, baud=115200), 57, 4, 8)


def test_status_prefix_and_uart_data():
    frame = sb.parse_frame(PACKET)
    assert len(PACKET) == 24 and frame.wire_format == "status" and frame.seq is None
    assert PACKET[3] == sb.TR_UART and PACKET[4] == len(PACKET[5:])
    assert frame.battery_pct == 57 and frame.fpga_errors == 4 and frame.mcu_errors == 8
    assert frame.transport == sb.TR_UART and frame.battery is None
    assert frame.uart[0].data == b"AT" and frame.uart[0].chan == 0 and frame.uart[0].ts_us == 10000
    assert sb.build_value_frame(sb.TR_UART, PACKET[5:], 57, 4, 8) == PACKET


def test_no_protocol_default_is_empty_and_not_a_dropped_frame():
    raw = bytes.fromhex("39 80 FF FF 00")
    frame = sb.parse_frame(raw, packet_format="status")
    assert frame.transport == sb.TR_NONE and frame.transport_name == "No protocol"
    assert frame.mcu_errors == sb.MCU_ERROR_NO_PROTOCOL
    assert frame.mcu_error_message == "no data type protocol received"
    assert frame.flags == 0 and frame.overflow == 0
    assert not frame.can and not frame.uart and not frame.unknown_tlvs
    assert sb.build_status_frame(sb.tlv(sb.T_TRANSPORT, b"\xFF"), 57, 0x80, 0xFF) == raw


@pytest.mark.parametrize("raw", ["39 80 00 FF 00", "39 80 40 FF 02 22 00"])
def test_no_protocol_rejects_missing_error(raw):
    with pytest.raises(sb.ParseError, match="unselected protocol"):
        sb.parse_frame(bytes.fromhex(raw), packet_format="status")


@pytest.mark.parametrize("values", [b"", bytes.fromhex("00 FF 01 01 03 22 00"), bytes(range(239))])
def test_no_protocol_keeps_length_and_values(values):
    raw = bytes([57, 4, 255, 255, len(values)]) + values
    frame = sb.parse_frame(raw, packet_format="status")
    assert frame.transport == sb.TR_NONE and frame.payload == values
    assert frame.mcu_error_message == "no data type protocol received"
    assert frame.flags == 0 and not frame.can and not frame.uart
    assert sb.build_value_frame(sb.TR_NONE, values, 57, 4) == raw


def test_no_protocol_pipeline_does_not_count_capture_data_or_loss(tmp_path):
    start = 1_760_000_000.0
    pipeline = app.Pipeline(str(tmp_path / "idle"), start, "ble:test")
    pipeline.on_packet(start + 1, bytes.fromhex("39 80 FF FF 00"))
    summary = pipeline.close(start + 2)
    assert summary["parse_errors"] == 0 and summary["mcu_error_indicator"] == 255
    assert summary["hdr_dropped_frames"] == 0 and summary["hdr_overflow_frames"] == 0
    assert summary["can_sb_frames"] == 0 and summary["uart_sb_frames"] == 0


def test_full_packet_and_unknown_capacity():
    raw = sb.build_value_frame(sb.TR_UART, sb.uart_group(0, bytes(range(222)), ts_us=1, baud=115200))
    assert len(raw) == 244 and sb.parse_frame(raw).uart[0].data == bytes(range(222))
    frame = sb.parse_frame(b"\xFF\x80\x10" + PACKET[3:])
    assert frame.battery_pct is None and frame.fpga_errors == 128 and frame.mcu_errors == 16


@pytest.mark.parametrize("battery", [0, 1, 50, 100, 255])
def test_capacity_boundaries_and_error_bitmasks(battery):
    frame = sb.parse_frame(bytes([battery, 255, 255]) + PACKET[3:])
    assert frame.battery_pct == (None if battery == 255 else battery)
    assert frame.fpga_errors == 255 and frame.mcu_errors == 255


def test_packet_boundaries_and_length_validation():
    for n in range(len(PACKET)):
        with pytest.raises(sb.ParseError):
            sb.parse_frame(PACKET[:n], packet_format="status")
    for bad in [bytes([101, 0, 0]) + PACKET[3:], PACKET + b"\xEE",
                PACKET + b"\x01\x01\x04", PACKET[:3] + PACKET[6:],
                PACKET + bytes(244)]:
        with pytest.raises(sb.ParseError):
            sb.parse_frame(bad, packet_format="status")
    # The explicit value length also catches concatenated complete packets.
    frames, errors = sb.split_packet(PACKET + PACKET, packet_format="status")
    assert errors and not frames


def test_length_counts_only_captured_bytes():
    raw = bytes.fromhex("5F 00 00 03 1D 40 04 23 01 00 00 41 01 08 42 08 11 22 33 44 55 66 77 88 43 02 18 00 44 04 45 23 01 00")
    frame = sb.parse_frame(raw, packet_format="status")
    assert len(raw) == 34 and raw[4] == 29 and frame.can[0].can_id == 0x123
    assert frame.can[0].data == bytes.fromhex("11 22 33 44 55 66 77 88")
    for wrong in (0, len(raw), raw[4] - 1, raw[4] + 1):
        with pytest.raises(sb.ParseError, match="length mismatch"):
            sb.parse_frame(raw[:4] + bytes([wrong]) + raw[5:], packet_format="status")
    # SPI values remain opaque; CAN/UART retain parseable record tags.
    frame = sb.parse_frame(bytes.fromhex("39 00 00 01 03 01 01 03"), packet_format="status")
    assert frame.payload == bytes.fromhex("01 01 03")
    with pytest.raises(sb.ParseError, match="Transport TLV"):
        sb.parse_frame(bytes.fromhex("39 00 00 03 03 01 01 03"), packet_format="status")


def test_error_codes_from_reference_and_no_protocol_override():
    assert sb.decode_fpga_errors(0) == sb.decode_mcu_errors(0) == []
    assert set(sb.FPGA_ERROR_NAMES) == set(sb.MCU_ERROR_NAMES) == {1, 2, 4, 8, 16, 32, 64, 128}
    assert sb.decode_fpga_errors(0x05) == ["bad SPI-link sync", "SPI-link CRC mismatch"]
    assert sb.decode_mcu_errors(0x28) == ["BLE notify call failed", "I/O expander unreadable or charger fault"]
    assert sb.decode_mcu_errors(0xFF) == ["no data type protocol received"]
    for mask in sb.FPGA_ERROR_NAMES:
        assert len(sb.decode_fpga_errors(mask)) == 1
        assert len(sb.decode_mcu_errors(mask)) == 1


def test_prefix_resembling_old_magic_is_not_silently_misdecoded():
    # Both a valid 83% current SPI packet and a valid old v2 SPI frame.
    collision = bytes.fromhex("53 42 02 01 09 EE 07 22 05 AA BB CC DD EE")
    assert sb.parse_frame(collision, packet_format="status").seq is None
    assert sb.parse_frame(collision, packet_format="legacy").seq == 0xEE09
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
    with open(os.path.join(pipeline.run_dir, "values.csv"), newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert [bytes.fromhex(row["hex"]) for row in rows] == [PACKET[5:], final[5:]]
    assert [row["packet_index"] for row in rows] == ["1", "2"]
    assert all(row["fpga_errors"] == "4" and row["mcu_errors"] == "8" for row in rows)
    replay = tmp_path / "replay.jsonl"
    subprocess.run([sys.executable, os.path.join(HERE, "csv2replay.py"), pipeline.run_dir, str(replay)], check=True)
    records = [json.loads(line) for line in replay.read_text().splitlines()]
    assert [bytes.fromhex(r["hex"]) for r in records if r["ev"] == "rx"] == [PACKET, final]
    assert all(r["packet_format"] == "status" for r in records if r["ev"] == "rx")


def test_all_protocol_values_and_empty_default_roundtrip_csv(tmp_path):
    start = 1_760_000_000.0
    pipeline = app.Pipeline(str(tmp_path / "raw"), start, "ble:test")
    packets = [sb.build_value_frame(sb.TR_NONE, battery_pct=255, fpga_errors=128)]
    packets.append(sb.build_value_frame(sb.TR_NONE, bytes(range(239)), 57, 4))
    packets.append(sb.build_value_frame(sb.TR_NONE, bytes(range(239, 256)), 57, 4))
    # Includes NUL, FF and tag-looking bytes, spanning the maximum value length.
    for protocol in range(3):
        for values in (bytes(range(239)), bytes(range(239, 256)), b""):
            packets.append(sb.build_value_frame(protocol, values, 100, 0x45, 0x42))
    can_body = sb.can_group(0x123, b"\x00\xFF", timestamp=7) + sb.can_group(0x456, b"", dlc=0, timestamp=8)
    uart_body = (sb.uart_group(0, b"AT", ts_us=100, baud=9600) +
                 sb.uart_group(2, b"\x00\xFF", ts_us=200, baud=19200) +
                 sb.uart_group(3, b"P", ts_us=300, baud=115200))
    packets += [sb.build_value_frame(sb.TR_CAN, can_body), sb.build_value_frame(sb.TR_UART, uart_body)]
    for packet in packets:
        pipeline.on_packet(start, packet)
    summary = pipeline.close(start + 1)
    assert summary["parse_errors"] == 0
    assert summary["value_bytes"] == 4 * 256 + len(can_body) + len(uart_body) and summary["value_packets"] == len(packets)
    assert summary["can_records"] == 2 and pipeline.uart[0].bytes == pipeline.uart[2].bytes == 2
    with open(os.path.join(pipeline.run_dir, "uart.csv"), newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert [(row["chan"], row["hex"]) for row in rows] == [("0", "41 54"), ("2", "00 FF"), ("3", "50")]
    replay = tmp_path / "raw.jsonl"
    subprocess.run([sys.executable, os.path.join(HERE, "csv2replay.py"), pipeline.run_dir, str(replay)], check=True)
    records = [json.loads(line) for line in replay.read_text().splitlines()]
    assert [bytes.fromhex(r["hex"]) for r in records if r["ev"] == "rx"] == packets


def test_capture_labels_resolve_legacy_magic_collision(tmp_path):
    # Avoid pre-1970 local time conversion on Windows in timezones west of UTC.
    start = 1_760_000_000.0
    collision = bytes.fromhex("53 42 02 01 09 EE 07 22 05 AA BB CC DD EE")
    path = tmp_path / "raw.jsonl"
    capture = app.Capture(path, "status")
    capture.write("rx", start, collision)
    capture.close()
    pipeline = app.Pipeline(str(tmp_path / "auto"), start, "replay:test")
    for event in app.read_replay(path):
        pipeline.handle(*event)
    summary = pipeline.close(start + 1)
    assert summary["parse_errors"] == 0 and summary["header_battery_pct"] == 83
    # An explicit caller choice still overrides capture metadata.
    pipeline = app.Pipeline(str(tmp_path / "legacy"), start, "replay:test", "legacy")
    for event in app.read_replay(path):
        pipeline.handle(*event)
    summary = pipeline.close(start + 1)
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
