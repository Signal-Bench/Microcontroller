"""Field extraction, GM6020 decoding (incl. one real frame from the 2026-10-11 bench run) and
the CAN on-wire bit count used for the bus-load estimate."""
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import decoders as dec  # noqa: E402


def h(s):
    return bytes.fromhex(s.replace(" ", ""))


REAL_206 = h("0B D5 00 10 00 88 17 00")   # can.csv line 141380, run_20261011_160710_live


def test_extract_field():
    d = h("0B D5 FF 10 80 00 17 01")
    assert dec.extract_field(d, 0, 2) == 0x0BD5
    assert dec.extract_field(d, 0, 2, big_endian=False) == 0xD50B
    assert dec.extract_field(d, 2, 1, signed=True) == -1
    assert dec.extract_field(d, 2, 2, signed=True) == -240           # 0xFF10
    assert dec.extract_field(d, 4, 2, signed=True) == -32768
    assert dec.extract_field(d, 4, 2, big_endian=False, signed=True) == 0x0080
    assert dec.extract_field(d, 4, 4) == 0x80001701
    assert dec.extract_field(d, 6, 4) is None                         # past the end
    assert dec.extract_field(b"\x01", 0, 0) is None


def test_gm6020_real_feedback_frame():
    fb = dec.gm6020_feedback(0x206, REAL_206)
    assert (fb["motor"], fb["angle"], fb["rpm"], fb["current"], fb["temp_c"]) == (2, 3029, 16, 136, 23)
    assert fb["angle_deg"] == pytest.approx(3029 * 360 / 8192)
    assert dec.gm6020_kind(0x206, False) == "feedback" and dec.gm6020_kind(0x206, True) is None


def test_gm6020_negative_values_and_range():
    fb = dec.gm6020_feedback(0x205, h("1F FF FF 9C F8 30 2A 00"))
    assert (fb["motor"], fb["angle"], fb["rpm"], fb["current"], fb["temp_c"]) == (1, 8191, -100, -2000, 42)
    assert dec.gm6020_feedback(0x20B, REAL_206)["motor"] == 7
    assert dec.gm6020_feedback(0x204, REAL_206) is None and dec.gm6020_feedback(0x20C, REAL_206) is None
    assert dec.gm6020_feedback(0x206, b"\x00" * 6) is None


def test_gm6020_commands():
    # real 0x1FF from the bench run: voltage command to motor 2 (slot 2 = bytes 2-3)
    c = dec.gm6020_command(0x1FF, h("00 00 09 47 00 00 00 00"))
    assert c == dict(kind="voltage", motors={1: 0, 2: 0x0947, 3: 0, 4: 0})
    c = dec.gm6020_command(0x2FE, h("FF FF 00 01 80 00 12 34"))
    assert c == dict(kind="current", motors={5: -1, 6: 1, 7: -32768})   # slot 4 unused
    assert dec.gm6020_command(0x1FE, h("7F FF"))  is None
    assert dec.gm6020_kind(0x1FF, False) == "command" and dec.gm6020_kind(0x200, False) is None


def test_can_frame_bits_hand_computed():
    # ID 0, DLC 0: SOF..DLC = 19 zero bits, CRC-15 of all zeros = 0 -> 34 zeros; a stuff bit
    # after every 5 equal bits (the stuff bit starts the next run) -> 6; + 13 fixed (CRC delim,
    # ACK 2, EOF 7, IFS 3) = 53
    assert dec.can_frame_bits(0, False, False, 0, b"") == 34 + 6 + 13
    assert dec._crc15([0] * 19) == 0
    assert dec._crc15([1]) == 0x4599


def test_can_frame_bits_bounds():
    rnd = random.Random(3)
    for _ in range(2000):
        ext = rnd.random() < 0.5
        cid = rnd.randrange(1 << 29) if ext else rnd.randrange(1 << 11)
        n = rnd.randint(0, 8)
        data = bytes(rnd.randrange(256) for _ in range(n))
        bits = dec.can_frame_bits(cid, ext, False, n, data)
        stuffable = (54 if ext else 34) + 8 * n            # SOF..CRC
        lo = stuffable + 13
        assert lo <= bits <= lo + (stuffable - 1) // 4     # classic worst-case stuffing bound
    # the real GM6020 feedback frame: 8 data bytes, standard ID -> 111..135 bits
    assert 111 <= dec.can_frame_bits(0x206, False, False, 8, REAL_206) <= 135
    # RTR carries no data bytes even with DLC 8
    assert dec.can_frame_bits(0x123, False, True, 8, b"") < dec.can_frame_bits(0x123, False, False, 8, b"\0" * 8)
