"""Byte-exact tests for sb_parse against CONTRACT.md section 2.

Vectors are hand-written hex, NOT produced by sb_parse's own encoders, so a symmetric
encoder/decoder bug cannot hide here.
"""
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import sb_parse as sb  # noqa: E402


def h(s):
    return bytes.fromhex(s.replace(" ", "").replace("\n", ""))


# ---------------------------------------------------------------- CAN frame, 4 record groups
# group 1: standard 0x123, DLC 8, flags 0x18 (ack_ok, crc_ok, err 0), ts 0x00012345
G1 = ("40 04 23 01 00 00  41 01 08  42 08 11 22 33 44 55 66 77 88  43 02 18 00"
      "  44 04 45 23 01 00")
# group 2: extended 0x18FF50E5, DLC 0 (no data TLV), flags 0x98 (ide, ack, crc), record dropped
#          + link dropped (byte1 = 0x03), ts 0xDEADBEEF
G2 = "40 04 E5 50 FF 18  41 01 00  43 02 98 03  44 04 EF BE AD DE"
# group 3: standard 0x7FF, DLC 2, flags 0x0C (crc_ok, err 4 = ack, ack_ok clear), only drop bit1
G3 = "40 04 FF 07 00 00  41 01 02  42 02 AB CD  43 02 0C 02"
# group 4: standard 0x456 RTR DLC 4 (data omitted), flags 0x5B (rtr, ack, crc, err 3 form)
G4 = "40 04 56 04 00 00  41 01 04  43 02 5B 00"
TLVS = "01 01 03  " + G1 + "  " + G2 + "  " + G3 + "  " + G4 + "  03 02 2C 01"


def frame_hex(tlvs_hex, seq=0x1234, flags=0x00):
    body = h(tlvs_hex)
    return h(f"53 42 01 {flags:02X} {seq & 0xFF:02X} {seq >> 8:02X} "
             f"{len(body) & 0xFF:02X} {len(body) >> 8:02X}") + body


def test_can_frame_multi_group():
    raw = frame_hex(TLVS, seq=0x1234, flags=0x02)
    assert raw[:8] == h("53 42 01 02 34 12") + bytes([len(raw) - 8, 0])
    f = sb.parse_frame(raw)
    assert f.seq == 0x1234 and f.flags == 0x02 and f.transport == sb.TR_CAN
    assert f.overflow == 300
    assert len(f.can) == 4
    r1, r2, r3, r4 = f.can

    assert r1.can_id == 0x123 and not r1.extended and r1.id_str() == "123"
    assert r1.dlc == 8 and r1.data == h("11 22 33 44 55 66 77 88")
    assert r1.ack_ok and r1.crc_ok and r1.err == 0 and not r1.rtr and not r1.overload
    assert not r1.rec_dropped and not r1.link_dropped and r1.timestamp == 0x00012345

    assert r2.can_id == 0x18FF50E5 and r2.extended and r2.ide and r2.id_str() == "18FF50E5"
    assert r2.dlc == 0 and r2.data == b""
    assert r2.rec_dropped and r2.link_dropped and r2.timestamp == 0xDEADBEEF

    assert r3.can_id == 0x7FF and r3.dlc == 2 and r3.data == h("AB CD")
    assert r3.err == 4 and r3.ack_ok is False and r3.crc_ok is True
    assert not r3.rec_dropped and r3.link_dropped and r3.timestamp is None

    assert r4.can_id == 0x456 and r4.rtr and r4.dlc == 4 and r4.data == b"" and r4.err == 3


def test_can_doc_example_without_status():
    # TRANSPORT_DECODING_REFERENCE.md section 7 example (pre-0x43 firmware). The doc prints
    # TLV length 0x14, but its TLVs total 22 bytes; firmware (signalbench_stream_frame.c
    # append_tlv_raw) counts every TLV incl. transport, so the real header says 0x16.
    raw = h("53 42 01 00 09 00 16 00  01 01 03  40 04 09 05 00 00  41 01 08"
            "  42 08 2D 2E 2F 30 31 32 33 34")
    f = sb.parse_frame(raw)
    assert f.seq == 9 and len(f.can) == 1
    r = f.can[0]
    assert r.can_id == 0x509 and r.dlc == 8 and r.data == h("2D 2E 2F 30 31 32 33 34")
    assert r.fpga_flags is None and r.err is None and r.ide is None and not r.extended


def test_transport_tlv_last_is_accepted():
    # firmware ensure_transport_tlv() appends the transport TLV AFTER user TLVs if none was added
    f = sb.parse_frame(frame_hex("40 04 23 01 00 00  41 01 01  42 01 5A  01 01 03"))
    assert f.transport == sb.TR_CAN and f.can[0].can_id == 0x123 and f.can[0].data == b"\x5a"


def test_doc_example_length_byte_is_rejected():
    # the doc's literal bytes (0x14) do not satisfy its own "exactly 8 + tlv_len" rule
    raw = h("53 42 01 00 09 00 14 00  01 01 03  40 04 09 05 00 00  41 01 08"
            "  42 08 2D 2E 2F 30 31 32 33 34")
    with pytest.raises(sb.ParseError, match="length mismatch"):
        sb.parse_frame(raw)


# ---------------------------------------------------------------- battery frames
def test_battery_frame_negative_current():
    # uptime 3_600_000 ms = 0x0036EE80, vbat 3712 mV = 0x0E80, I = -245 mA = 0xFF0B,
    # soc 57, rm 1140 = 0x0474, fcc 2000 = 0x07D0, flags 0x0004, state 1
    raw = h("53 42 01 00 07 00 15 00  01 01 10  B0 10  80 EE 36 00  80 0E  0B FF  39"
            "  74 04  D0 07  04 00  01")
    f = sb.parse_frame(raw)
    assert f.transport == sb.TR_SYSTEM and f.seq == 7
    b = f.battery
    assert (b.uptime_ms, b.vbat_mV, b.current_mA, b.soc_pct, b.rm_mAh, b.fcc_mAh, b.gauge_flags,
            b.state) == (3_600_000, 3712, -245, 57, 1140, 2000, 0x0004, 1)
    assert b.state_name == "SOC1 low"


def test_battery_state2_with_invalid_fields():
    # all gauge fields unreadable: vbat 0xFFFF, I 0x7FFF, soc 0xFF, rm/fcc/flags 0xFFFF; state 2
    raw = h("53 42 01 00 FF FF 15 00  01 01 10  B0 10  10 27 00 00  FF FF  FF 7F  FF"
            "  FF FF  FF FF  FF FF  02")
    b = sb.parse_frame(raw).battery
    assert b.uptime_ms == 10000 and b.state == sb.STATE_SOCF and b.state_name == "SOCF shutdown"
    assert b.vbat_mV is None and b.current_mA is None and b.soc_pct is None
    assert b.rm_mAh is None and b.fcc_mAh is None and b.gauge_flags is None


def test_battery_gauge_invalid_state_and_charging_current():
    raw = h("53 42 01 00 01 00 15 00  01 01 10  B0 10  00 00 00 00  D2 10  E8 03  64"
            "  D0 07  D0 07  00 00  FF")
    b = sb.parse_frame(raw).battery
    assert b.vbat_mV == 4306 and b.current_mA == 1000 and b.soc_pct == 100
    assert b.state == 0xFF and b.state_name == "gauge invalid"


def test_battery_value_encoder_matches_layout():
    assert sb.battery_value(3_600_000, 3712, -245, 57, 1140, 2000, 4, 1) == \
        h("80 EE 36 00 80 0E 0B FF 39 74 04 D0 07 04 00 01")


# ---------------------------------------------------------------- unknown TLVs
def test_unknown_tlvs_skipped_everywhere():
    # unknown 0x7E before transport, 0xEE (len 0) between groups, 0x99 trailing, unknown 0xB1 in system
    raw = frame_hex("7E 03 01 02 03  01 01 03  40 04 23 01 00 00  41 01 01  42 01 AA"
                    "  EE 00  40 04 24 01 00 00  41 01 00  99 02 FF FF")
    f = sb.parse_frame(raw)
    assert [r.can_id for r in f.can] == [0x123, 0x124]
    assert f.can[0].data == h("AA") and f.can[1].dlc == 0
    assert [t for t, _ in f.unknown_tlvs] == [0x7E, 0xEE, 0x99]

    raw = frame_hex("01 01 10  B1 02 00 00  B0 10 10 27 00 00 80 0E 0B FF 39 74 04 D0 07 04 00 00")
    f = sb.parse_frame(raw)
    assert f.battery.vbat_mV == 3712 and [t for t, _ in f.unknown_tlvs] == [0xB1]


def test_unknown_transport_is_not_an_error():
    # I2C frame (doc section 4 TLVs): not decoded here, every TLV skipped
    f = sb.parse_frame(frame_hex("01 01 00  10 00  11 01 78  12 02 AA BB  14 00"))
    assert f.transport == sb.TR_I2C and f.can == [] and f.battery is None and f.uart == []
    assert len(f.unknown_tlvs) == 4


# ---------------------------------------------------------------- UART frames (CONTRACT 4 + 5)
# run 1: ch0 RS-232 RX, 115200 Bd (00 C2 01 00), ts 10000 us, "AT\r", no status TLV
U1 = "52 01 00  50 04 00 C2 01 00  54 04 10 27 00 00  51 03 41 54 0D"
# run 2: ch1 RS-232 TX, 115200, ts 20000 (20 4E 00 00), "OK", framing error on last byte
U2 = "52 01 01  50 04 00 C2 01 00  54 04 20 4E 00 00  51 02 4F 4B  53 01 01"
# run 3: ch2 RS-485, 19200 Bd (00 4B 00 00), ts 0x01020304, break (data 00, status bit1)
U3 = "52 01 02  50 04 00 4B 00 00  54 04 04 03 02 01  51 01 00  53 01 02"
# run 4: ch0 again (interleaved), ts 0xFFFFFFFF, one byte 0x7E, dropped-before (bit2)
U4 = "52 01 00  50 04 00 C2 01 00  54 04 FF FF FF FF  51 01 7E  53 01 04"


def test_uart_frame_interleaved_channels():
    raw = frame_hex("01 01 04  " + "  ".join([U1, U2, U3, U4]), seq=0x0042)
    f = sb.parse_frame(raw)
    assert f.transport == sb.TR_UART and f.seq == 0x42 and f.baud is None and f.unknown_tlvs == []
    got = [(r.chan, r.baud, r.ts_us, r.data, r.status, r.framing, r.brk, r.dropped) for r in f.uart]
    assert got == [
        (0, 115200, 10000, b"AT\r", 0, False, False, False),
        (1, 115200, 20000, b"OK", 1, True, False, False),
        (2, 19200, 0x01020304, b"\x00", 2, False, True, False),
        (0, 115200, 0xFFFFFFFF, b"\x7e", 4, False, False, True),
    ]
    assert f.uart[0].ascii() == "AT." and f.uart[0].label == "RS-232 RX (P1.7)"
    assert f.uart[1].label == "RS-232 TX (P1.8)" and f.uart[2].label == "RS-485 (P1.3/4)"


def test_uart_legacy_top_level_baud_and_minimal_group():
    # section 4 layout: top-level 0x50 before the groups; group 2 overrides with its own 0x50;
    # group 1 has no timestamp
    raw = frame_hex("01 01 04  50 04 80 25 00 00  52 01 01  51 01 55"
                    "  52 01 02  50 04 00 4B 00 00  51 02 01 02")
    f = sb.parse_frame(raw)
    assert f.baud == 9600
    assert [(r.chan, r.baud, r.ts_us, r.data) for r in f.uart] == \
        [(1, 9600, None, b"\x55"), (2, 19200, None, h("01 02"))]


def test_uart_unknown_tlv_inside_group_skipped():
    f = sb.parse_frame(frame_hex("01 01 04  52 01 00  5F 02 00 00  51 01 41  E0 00"))
    assert f.uart[0].data == b"A" and [t for t, _ in f.unknown_tlvs] == [0x5F, 0xE0]


def test_uart_reserved_chan3_accepted_not_fatal():
    # firmware sb_uart_encode_frame() emits chan 3 with baud 0; keep the rest of the frame
    f = sb.parse_frame(frame_hex("01 01 04  52 01 03  50 04 00 00 00 00  51 01 41  " + U1))
    assert [(r.chan, r.baud) for r in f.uart] == [(3, 0), (0, 115200)]
    assert f.uart[0].label == "reserved chan 3"


def test_uart_group_encoder_matches_layout():
    assert sb.uart_group(1, b"OK", ts_us=20000, status=1) == h(U2)
    assert sb.uart_group(0, b"AT\r", ts_us=10000) == h(U1)


@pytest.mark.parametrize("tl, why", [
    ("01 01 04  52 01 00  54 04 10 27 00 00", "empty UART run"),          # no data TLV
    ("01 01 04  52 01 00  51 00", "empty UART run"),                      # zero-length data
    ("01 01 04  52 01 00  51 01 41  52 01 01", "empty UART run"),         # trailing empty group
    ("01 01 04  51 01 41", "before any 0x52"),
    ("01 01 04  54 04 00 00 00 00  52 01 00  51 01 41", "before any 0x52"),
    ("01 01 04  52 01 04  51 01 41", "not in 0..3"),                       # 2-bit channel field
    ("01 01 04  52 02 00 00  51 01 41", "channel len"),
    ("01 01 04  52 01 00  54 03 00 00 00  51 01 41", "timestamp len"),
    ("01 01 04  52 01 00  51 01 41  53 02 01 00", "status len"),
    ("01 01 04  52 01 00  50 03 00 C2 01  51 01 41", "baud len"),
    ("01 01 04  52 01 00  51 01 41  51 01 42", "duplicate UART data"),
])
def test_uart_rejects(tl, why):
    with pytest.raises(sb.ParseError, match=why):
        sb.parse_frame(frame_hex(tl))


# ---------------------------------------------------------------- rejection
GOOD = frame_hex(TLVS)


@pytest.mark.parametrize("bad, why", [
    (b"", "short"),
    (h("53 42 01"), "short"),
    (h("58 42") + GOOD[2:], "magic"),
    (h("53 42 03") + GOOD[3:], "version"),
    (GOOD[:-1], "length mismatch"),
    (GOOD + b"\x00", "length mismatch"),
    (frame_hex("01 01 03  40 04 23 01 00"), "overruns"),          # TLV runs past body
    (frame_hex("01 01 03  40"), "truncated TLV header"),
    (frame_hex("40 04 23 01 00 00  41 01 00"), "missing Transport"),
    (frame_hex("01 01 03  01 01 03"), "multiple Transport"),
    (frame_hex("01 01 03  41 01 08"), "before any 0x40"),
    (frame_hex("01 01 03  40 03 23 01 00"), "CAN ID len"),
    (frame_hex("01 01 03  40 04 23 01 00 00  42 01 AA"), "no DLC"),
    (frame_hex("01 01 03  40 04 23 01 00 00  41 01 08  42 02 AA BB"), "data len"),
    (frame_hex("01 01 03  40 04 23 01 00 00  41 01 00  43 01 18"), "status len"),
    (frame_hex("01 01 03  40 04 00 00 00 20  41 01 00"), "wider than 29"),
    (frame_hex("01 01 10  B0 0F" + " 00" * 15), "battery TLV length"),
    (frame_hex("01 01 03  03 01 05"), "Overflow TLV len"),
])
def test_rejects(bad, why):
    with pytest.raises(sb.ParseError, match=why):
        sb.parse_frame(bad, packet_format="legacy")


def test_split_packet_concatenated_and_corrupt_tail():
    a = frame_hex("01 01 03  40 04 23 01 00 00  41 01 00", seq=1)
    b = frame_hex("01 01 10  B0 10 10 27 00 00 80 0E 0B FF 39 74 04 D0 07 04 00 02", seq=2)
    frames, errs = sb.split_packet(a + b)
    assert [f.seq for f in frames] == [1, 2] and errs == []
    frames, errs = sb.split_packet(a + b[:-4])
    assert [f.seq for f in frames] == [1] and len(errs) == 1
    frames, errs = sb.split_packet(b"\x00\x01garbage")
    assert frames == [] and len(errs) == 1


def test_fuzz_never_raises_other_than_parseerror():
    rnd = random.Random(7)
    for _ in range(20000):
        mode = rnd.random()
        if mode < 0.4:   # mutate a good frame
            raw = bytearray(GOOD)
            for _ in range(rnd.randint(1, 4)):
                raw[rnd.randrange(len(raw))] = rnd.randrange(256)
        elif mode < 0.7:  # truncate
            raw = GOOD[:rnd.randrange(len(GOOD))]
        else:            # random bytes behind a valid-looking header
            body = bytes(rnd.randrange(256) for _ in range(rnd.randint(0, 60)))
            raw = h("53 42 01 00 00 00") + bytes([len(body), 0]) + body
        try:
            sb.parse_frame(bytes(raw))
        except sb.ParseError:
            pass
        sb.split_packet(bytes(raw))  # must never raise
