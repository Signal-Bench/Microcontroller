"""Pure parser for SignalBench SB frames as received over BLE "BenchTop".

Byte formats: validation/battery_can_chain/CONTRACT.md section 2 and
firmware/integration/TRANSPORT_DECODING_REFERENCE.md.

No I/O, no third-party imports. Every malformed input raises ParseError; nothing
here may raise anything else on arbitrary bytes (the tests fuzz this).

Frame:  53 42 | ver 01 | flags | seq LE16 | tlv_len LE16 | TLVs (type, len, value)
Transport TLV 0x01: 0x03 CAN, 0x04 UART (CONTRACT.md sections 4+5), 0x10 System. Unknown TLV types are skipped.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

MAGIC = b"SB"
VERSION = 0x01
HEADER_LEN = 8

# Header flags
HDR_OVERFLOW = 0x01
HDR_DROPPED = 0x02

# TLV types
T_TRANSPORT = 0x01
T_OVERFLOW = 0x03
T_CAN_ID = 0x40
T_CAN_DLC = 0x41
T_CAN_DATA = 0x42
T_CAN_STATUS = 0x43
T_CAN_TS = 0x44
T_BATTERY = 0xB0
T_UART_BAUD = 0x50
T_UART_DATA = 0x51
T_UART_CHAN = 0x52
T_UART_STATUS = 0x53
T_UART_TS = 0x54

# CONTRACT.md section 5 (supersedes section 4): chan 3 reserved
UART_CHANNELS = {0: "RS-232 RX (P1.7)", 1: "RS-232 TX (P1.8)", 2: "RS-485 (P1.3/4)"}
UART_ST_FRAMING, UART_ST_BREAK, UART_ST_DROPPED = 0x01, 0x02, 0x04

# Transport enum
TR_I2C, TR_SPI, TR_DIO, TR_CAN, TR_UART, TR_SYSTEM = 0x00, 0x01, 0x02, 0x03, 0x04, 0x10
TRANSPORT_NAMES = {TR_I2C: "I2C", TR_SPI: "SPI", TR_DIO: "DIO", TR_CAN: "CAN", TR_UART: "UART",
                   TR_SYSTEM: "SYSTEM"}

ERR_NAMES = {0: "none", 1: "stuff", 2: "crc", 3: "form", 4: "ack", 5: "unattributed",
             6: "stuck-dominant", 7: "err7"}

STATE_NAMES = {0: "normal", 1: "SOC1 low", 2: "SOCF shutdown", 3: "on USB", 0xFF: "gauge invalid"}
STATE_SOCF = 2

BATTERY_FMT = "<IHhBHHHB"          # 16 bytes
assert struct.calcsize(BATTERY_FMT) == 16


class ParseError(ValueError):
    """Frame is truncated, corrupt, or violates the contract."""


@dataclass
class CanRecord:
    can_id: int
    dlc: Optional[int] = None
    data: bytes = b""
    fpga_flags: Optional[int] = None   # 0x43 byte0 verbatim
    status1: Optional[int] = None      # 0x43 byte1
    timestamp: Optional[int] = None    # 0x44, bit times

    # FPGA flags byte: {ide, rtr, overload, ack_ok, crc_ok, err[2:0]} bit7..bit0
    def _bit(self, n: int) -> Optional[bool]:
        return None if self.fpga_flags is None else bool(self.fpga_flags >> n & 1)

    @property
    def ide(self) -> Optional[bool]:
        return self._bit(7)

    @property
    def rtr(self) -> Optional[bool]:
        return self._bit(6)

    @property
    def overload(self) -> Optional[bool]:
        return self._bit(5)

    @property
    def ack_ok(self) -> Optional[bool]:
        return self._bit(4)

    @property
    def crc_ok(self) -> Optional[bool]:
        return self._bit(3)

    @property
    def err(self) -> Optional[int]:
        return None if self.fpga_flags is None else self.fpga_flags & 0x07

    @property
    def rec_dropped(self) -> bool:
        return bool(self.status1 is not None and self.status1 & 0x01)

    @property
    def link_dropped(self) -> bool:
        return bool(self.status1 is not None and self.status1 & 0x02)

    @property
    def extended(self) -> bool:
        """IDE flag when present, else inferred from the ID width."""
        return self.ide if self.ide is not None else self.can_id > 0x7FF

    def id_str(self) -> str:
        return f"{self.can_id:08X}" if self.extended else f"{self.can_id:03X}"


@dataclass
class UartRun:
    chan: int
    ts_us: Optional[int] = None        # 0x54, first byte of the run
    baud: Optional[int] = None         # 0x50 inside the group (section 5), else frame-level 0x50
    data: bytes = b""
    status: int = 0                    # 0x53 (absent = 0)

    @property
    def framing(self) -> bool:
        return bool(self.status & UART_ST_FRAMING)

    @property
    def brk(self) -> bool:
        return bool(self.status & UART_ST_BREAK)

    @property
    def dropped(self) -> bool:
        return bool(self.status & UART_ST_DROPPED)

    @property
    def label(self) -> str:
        return UART_CHANNELS.get(self.chan, f"reserved chan {self.chan}")

    def ascii(self) -> str:
        return "".join(chr(b) if 0x20 <= b < 0x7F else "." for b in self.data)


@dataclass
class Battery:
    uptime_ms: int
    vbat_mV: Optional[int]
    current_mA: Optional[int]
    soc_pct: Optional[int]
    rm_mAh: Optional[int]
    fcc_mAh: Optional[int]
    gauge_flags: Optional[int]
    state: int
    raw: bytes = b""

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"state{self.state}")


@dataclass
class Frame:
    flags: int
    seq: int
    transport: int
    can: List[CanRecord] = field(default_factory=list)
    battery: Optional[Battery] = None
    uart: List[UartRun] = field(default_factory=list)
    baud: Optional[int] = None         # legacy top-level 0x50 (section 4), tolerated
    overflow: int = 0
    unknown_tlvs: List[Tuple[int, bytes]] = field(default_factory=list)
    raw: bytes = b""

    @property
    def transport_name(self) -> str:
        return TRANSPORT_NAMES.get(self.transport, f"0x{self.transport:02X}")


def _none_if(v: int, sentinel: int) -> Optional[int]:
    return None if v == sentinel else v


def parse_battery(value: bytes) -> Battery:
    if len(value) != 16:
        raise ParseError(f"battery TLV length {len(value)} != 16")
    up, vb, cur, soc, rm, fcc, gf, st = struct.unpack(BATTERY_FMT, value)
    return Battery(uptime_ms=up, vbat_mV=_none_if(vb, 0xFFFF), current_mA=_none_if(cur, 0x7FFF),
                   soc_pct=_none_if(soc, 0xFF), rm_mAh=_none_if(rm, 0xFFFF),
                   fcc_mAh=_none_if(fcc, 0xFFFF), gauge_flags=_none_if(gf, 0xFFFF), state=st,
                   raw=bytes(value))


def iter_tlvs(body: bytes) -> List[Tuple[int, bytes]]:
    out, i, n = [], 0, len(body)
    while i < n:
        if i + 2 > n:
            raise ParseError(f"truncated TLV header at TLV offset {i}")
        t, ln = body[i], body[i + 1]
        if i + 2 + ln > n:
            raise ParseError(f"TLV 0x{t:02X} len {ln} overruns body at offset {i}")
        out.append((t, bytes(body[i + 2:i + 2 + ln])))
        i += 2 + ln
    return out


def _parse_can(tlvs, frame: Frame) -> None:
    cur: Optional[CanRecord] = None

    def need(t):
        if cur is None:
            raise ParseError(f"CAN TLV 0x{t:02X} before any 0x40 CAN ID")
        return cur

    for t, v in tlvs:
        if t == T_CAN_ID:
            if len(v) != 4:
                raise ParseError(f"CAN ID len {len(v)} != 4")
            if cur is not None:
                frame.can.append(_finish(cur))
            cur = CanRecord(can_id=struct.unpack("<I", v)[0])
            if cur.can_id >> 29:
                raise ParseError(f"CAN ID 0x{cur.can_id:X} wider than 29 bits")
        elif t == T_CAN_DLC:
            r = need(t)
            if len(v) != 1:
                raise ParseError(f"CAN DLC len {len(v)} != 1")
            if v[0] > 15:
                raise ParseError(f"CAN DLC {v[0]} > 15")
            r.dlc = v[0]
        elif t == T_CAN_DATA:
            r = need(t)
            if len(v) > 8:
                raise ParseError(f"CAN data len {len(v)} > 8")
            r.data = v
        elif t == T_CAN_STATUS:
            r = need(t)
            if len(v) != 2:
                raise ParseError(f"CAN status len {len(v)} != 2")
            r.fpga_flags, r.status1 = v[0], v[1]
        elif t == T_CAN_TS:
            r = need(t)
            if len(v) != 4:
                raise ParseError(f"CAN timestamp len {len(v)} != 4")
            r.timestamp = struct.unpack("<I", v)[0]
        # T_TRANSPORT / T_OVERFLOW handled by caller; anything else is unknown and skipped
    if cur is not None:
        frame.can.append(_finish(cur))


def _finish(r: CanRecord) -> CanRecord:
    if r.dlc is None:
        raise ParseError(f"CAN record 0x{r.can_id:X} has no DLC TLV")
    expect = 0 if r.rtr else min(r.dlc, 8)
    if len(r.data) != expect:
        raise ParseError(f"CAN record 0x{r.can_id:X}: data len {len(r.data)} != expected {expect} "
                         f"(dlc={r.dlc}, rtr={r.rtr})")
    return r


def _parse_uart(tlvs, frame: Frame) -> None:
    cur: Optional[UartRun] = None
    seen_data = False

    def close(r):
        if not r.data:
            raise ParseError(f"empty UART run on channel {r.chan}")
        frame.uart.append(r)

    for t, v in tlvs:
        if t == T_UART_BAUD:
            if len(v) != 4:
                raise ParseError(f"UART baud len {len(v)} != 4")
            if cur is None:
                frame.baud = struct.unpack("<I", v)[0]       # legacy top-level (section 4)
            else:
                cur.baud = struct.unpack("<I", v)[0]         # per run group (section 5)
        elif t == T_UART_CHAN:
            if len(v) != 1:
                raise ParseError(f"UART channel len {len(v)} != 1")
            if v[0] > 3:   # 2-bit field; 3 is reserved but the firmware encoder can emit it
                raise ParseError(f"UART channel {v[0]} not in 0..3")
            if cur is not None:
                close(cur)
            cur, seen_data = UartRun(chan=v[0]), False
        elif t in (T_UART_DATA, T_UART_TS, T_UART_STATUS):
            if cur is None:
                raise ParseError(f"UART TLV 0x{t:02X} before any 0x52 channel")
            if t == T_UART_DATA:
                if seen_data:
                    raise ParseError("duplicate UART data TLV in one run")
                cur.data, seen_data = v, True
            elif t == T_UART_TS:
                if len(v) != 4:
                    raise ParseError(f"UART timestamp len {len(v)} != 4")
                cur.ts_us = struct.unpack("<I", v)[0]
            else:
                if len(v) != 1:
                    raise ParseError(f"UART status len {len(v)} != 1")
                cur.status = v[0]
    if cur is not None:
        close(cur)
    if frame.baud is not None:
        for r in frame.uart:
            if r.baud is None:
                r.baud = frame.baud


KNOWN_FOR = {TR_CAN: {T_TRANSPORT, T_OVERFLOW, T_CAN_ID, T_CAN_DLC, T_CAN_DATA, T_CAN_STATUS, T_CAN_TS},
             TR_SYSTEM: {T_TRANSPORT, T_OVERFLOW, T_BATTERY},
             TR_UART: {T_TRANSPORT, T_OVERFLOW, T_UART_BAUD, T_UART_DATA, T_UART_CHAN, T_UART_STATUS,
                       T_UART_TS}}


def parse_frame(data: bytes) -> Frame:
    """Parse exactly one SB frame (len must equal 8 + tlv_len)."""
    try:
        data = bytes(data)
    except Exception as e:  # noqa: BLE001 - anything non-bytes-like
        raise ParseError(f"not bytes: {e}") from None
    if len(data) < HEADER_LEN:
        raise ParseError(f"short frame: {len(data)} bytes")
    if data[0:2] != MAGIC:
        raise ParseError(f"bad magic {data[0:2].hex()}")
    if data[2] != VERSION:
        raise ParseError(f"unsupported version {data[2]}")
    flags = data[3]
    seq = data[4] | data[5] << 8
    tlv_len = data[6] | data[7] << 8
    if len(data) != HEADER_LEN + tlv_len:
        raise ParseError(f"length mismatch: have {len(data)}, header says {HEADER_LEN + tlv_len}")
    tlvs = iter_tlvs(data[HEADER_LEN:])
    tr = [v for t, v in tlvs if t == T_TRANSPORT]
    if not tr:
        raise ParseError("missing Transport TLV")
    if len(tr) > 1:
        raise ParseError("multiple Transport TLVs")
    if len(tr[0]) != 1:
        raise ParseError(f"Transport TLV len {len(tr[0])} != 1")
    frame = Frame(flags=flags, seq=seq, transport=tr[0][0], raw=data)
    known = KNOWN_FOR.get(frame.transport, {T_TRANSPORT, T_OVERFLOW})
    for t, v in tlvs:
        if t == T_OVERFLOW:
            if len(v) != 2:
                raise ParseError(f"Overflow TLV len {len(v)} != 2")
            frame.overflow += v[0] | v[1] << 8
        elif t not in known:
            frame.unknown_tlvs.append((t, v))
    if frame.transport == TR_CAN:
        _parse_can(tlvs, frame)
    elif frame.transport == TR_UART:
        _parse_uart(tlvs, frame)
    elif frame.transport == TR_SYSTEM:
        bats = [v for t, v in tlvs if t == T_BATTERY]
        if bats:
            frame.battery = parse_battery(bats[-1])
    return frame


def split_packet(data: bytes) -> Tuple[List[Frame], List[str]]:
    """Parse one BLE notification. Firmware sends one SB frame per notification, but
    tolerate several back-to-back. Returns (frames, errors); on an error the rest of the
    notification is discarded (no resync guessing inside a corrupt packet)."""
    frames, errors, i = [], [], 0
    data = bytes(data)
    while i < len(data):
        rest = data[i:]
        if len(rest) < HEADER_LEN or rest[0:2] != MAGIC:
            # let parse_frame produce the precise reason
            try:
                parse_frame(rest)
            except ParseError as e:
                errors.append(str(e))
            break
        n = HEADER_LEN + (rest[6] | rest[7] << 8)
        try:
            frames.append(parse_frame(rest[:n]))
        except ParseError as e:
            errors.append(str(e))
            break
        i += n
    if not data:
        errors.append("empty packet")
    return frames, errors


# ---------------------------------------------------------------- encoders (synthetic data / tests)

def tlv(t: int, value: bytes) -> bytes:
    assert len(value) <= 255
    return bytes([t, len(value)]) + value


def build_frame(seq: int, tlvs: bytes, flags: int = 0) -> bytes:
    return MAGIC + bytes([VERSION, flags]) + struct.pack("<HH", seq & 0xFFFF, len(tlvs)) + tlvs


def can_group(can_id: int, data: bytes = b"", dlc: Optional[int] = None, fpga_flags: int = 0x18,
              status1: int = 0, timestamp: Optional[int] = None) -> bytes:
    dlc = len(data) if dlc is None else dlc
    out = tlv(T_CAN_ID, struct.pack("<I", can_id)) + tlv(T_CAN_DLC, bytes([dlc]))
    if data:
        out += tlv(T_CAN_DATA, data)
    out += tlv(T_CAN_STATUS, bytes([fpga_flags, status1]))
    if timestamp is not None:
        out += tlv(T_CAN_TS, struct.pack("<I", timestamp))
    return out


def uart_group(chan: int, data: bytes, ts_us: Optional[int] = None, status: int = 0,
               baud: Optional[int] = 115200) -> bytes:
    out = tlv(T_UART_CHAN, bytes([chan]))
    if baud is not None:
        out += tlv(T_UART_BAUD, struct.pack("<I", baud))
    if ts_us is not None:
        out += tlv(T_UART_TS, struct.pack("<I", ts_us))
    out += tlv(T_UART_DATA, data)
    if status:
        out += tlv(T_UART_STATUS, bytes([status]))
    return out


def battery_value(uptime_ms, vbat_mV, current_mA, soc_pct, rm_mAh, fcc_mAh, gauge_flags, state) -> bytes:
    return struct.pack(BATTERY_FMT, uptime_ms, vbat_mV, current_mA, soc_pct, rm_mAh, fcc_mAh,
                       gauge_flags, state)
