"""Pure helpers for the CAN view: field extraction, RoboMaster GM6020 decoding, CAN bus-load.

Standard library only (unit-tested in WSL without numpy).

GM6020 (DJI RoboMaster) CAN protocol, 1 Mbit/s, standard IDs, DLC 8, big-endian:
  feedback 0x205..0x20B (motor n = ID - 0x204, n = 1..7):
      bytes 0-1 rotor angle 0..8191 (u16), 2-3 speed rpm (i16), 4-5 torque current (i16), 6 temp degC
  commands, four i16 slots (bytes 0-1, 2-3, 4-5, 6-7) = motors in order:
      0x1FF voltage  motors 1-4      0x2FF voltage  motors 5-7 (slot 4 unused)
      0x1FE current  motors 1-4      0x2FE current  motors 5-7 (slot 4 unused)
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

CAN_BITRATE = 1_000_000          # CONTRACT.md section 1: 12 tq/bit, BRP 0

GM_FEEDBACK_IDS = range(0x205, 0x20C)
GM_COMMAND_IDS: Dict[int, Tuple[str, int]] = {0x1FF: ("voltage", 1), 0x2FF: ("voltage", 5),
                                              0x1FE: ("current", 1), 0x2FE: ("current", 5)}
GM_ANGLE_COUNTS = 8192


def extract_field(data: bytes, start: int, length: int, big_endian: bool = True,
                  signed: bool = False) -> Optional[int]:
    """Integer from data[start:start+length]; None if the bytes are not all present."""
    if length < 1 or start < 0 or start + length > len(data):
        return None
    return int.from_bytes(bytes(data[start:start + length]), "big" if big_endian else "little",
                          signed=signed)


def gm6020_kind(can_id: int, ext: bool) -> Optional[str]:
    if ext:
        return None
    if can_id in GM_FEEDBACK_IDS:
        return "feedback"
    if can_id in GM_COMMAND_IDS:
        return "command"
    return None


def gm6020_feedback(can_id: int, data: bytes) -> Optional[dict]:
    if can_id not in GM_FEEDBACK_IDS or len(data) < 7:
        return None
    return dict(motor=can_id - 0x204,
                angle=extract_field(data, 0, 2),
                angle_deg=extract_field(data, 0, 2) * 360.0 / GM_ANGLE_COUNTS,
                rpm=extract_field(data, 2, 2, signed=True),
                current=extract_field(data, 4, 2, signed=True),
                temp_c=data[6])


def gm6020_command(can_id: int, data: bytes) -> Optional[dict]:
    """{'kind': 'voltage'|'current', 'motors': {motor_no: value}} (unused slot 4 of 0x2xx dropped)."""
    if can_id not in GM_COMMAND_IDS or len(data) < 8:
        return None
    kind, first = GM_COMMAND_IDS[can_id]
    motors = {}
    for slot in range(4):
        m = first + slot
        if m > 7:
            continue
        motors[m] = extract_field(data, 2 * slot, 2, signed=True)
    return dict(kind=kind, motors=motors)


# ---------------------------------------------------------------- bus load

def _crc15(bits: List[int]) -> int:
    crc = 0
    for b in bits:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc


def _bits(v: int, n: int) -> List[int]:
    return [(v >> (n - 1 - i)) & 1 for i in range(n)]


def can_frame_bits(can_id: int, ext: bool, rtr: bool, dlc: int, data: bytes) -> int:
    """Exact on-wire length in bit times of a classic CAN data/remote frame including stuff
    bits (computed from the real CRC-15) and the 3-bit intermission."""
    if ext:
        head = [0] + _bits(can_id >> 18, 11) + [1, 1] + _bits(can_id & 0x3FFFF, 18) + [int(rtr), 0, 0]
    else:
        head = [0] + _bits(can_id, 11) + [int(rtr), 0, 0]
    n = 0 if rtr else min(dlc, 8)
    stuffed = head + _bits(dlc & 0xF, 4)
    for b in bytes(data[:n]).ljust(n, b"\0"):
        stuffed += _bits(b, 8)
    stuffed += _bits(_crc15(stuffed), 15)
    stuff, run, last = 0, 1, stuffed[0]
    for b in stuffed[1:]:
        if b == last:
            run += 1
            if run == 5:
                stuff += 1
                last, run = 1 - b, 1      # the stuff bit starts the next run
        else:
            last, run = b, 1
    return len(stuffed) + stuff + 1 + 2 + 7 + 3   # CRC delim, ACK slot+delim, EOF, IFS
