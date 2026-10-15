"""Interop: compile the ESP32 firmware's own SB-frame encoders (host-pure C,
firmware/integration/main/fpga_spi_live/signalbench_link_records.c: sb_can_encode_frame and
sb_uart_encode_frame) and parse their output. Skipped when gcc or the source is absent
(e.g. on the Windows host)."""
import os
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import sb_parse as sb  # noqa: E402

_FW_CANDIDATES = [
    # in the Microcontroller repo: tools/signalbench-viz/tests -> main/fpga_spi_live
    os.path.join(HERE, "..", "..", "..", "main", "fpga_spi_live"),
    # in the SignalBench project tree: validation/battery_can_chain/visualizer/tests
    os.path.join(HERE, "..", "..", "..", "..", "firmware", "integration", "main", "fpga_spi_live"),
]
FW = next((os.path.normpath(p) for p in _FW_CANDIDATES
           if os.path.isfile(os.path.join(p, "signalbench_link_records.c"))),
          os.path.normpath(_FW_CANDIDATES[0]))
FW_C = os.path.join(FW, "signalbench_link_records.c")
SRC = r"""
#include <stdio.h>
#include <string.h>
#include "signalbench_link_records.h"
#include "signalbench_battery_frame.h"
static void dump(const uint8_t *b, size_t n){for(size_t i=0;i<n;i++)printf("%02x",b[i]);printf("\n");}
int main(void){
  sb_can_record_t r[4]; memset(r,0,sizeof r);
  r[0].id=0x123; r[0].flags=0x18; r[0].dlc=8; for(int i=0;i<8;i++) r[0].data[i]=0x11*(i+1); r[0].timestamp=0x12345;
  r[1].id=0x18FF50E5; r[1].flags=0x98; r[1].dlc=0; r[1].dropped=true; r[1].timestamp=0xDEADBEEF;
  r[2].id=0x456; r[2].flags=0x5B; r[2].dlc=4; r[2].timestamp=7;
  r[3].id=0x7FF; r[3].flags=0x0C; r[3].dlc=12; for(int i=0;i<8;i++) r[3].data[i]=i; r[3].timestamp=9;
  uint8_t out[512]; size_t np=0, n;
  n=sb_can_encode_frame(out,sizeof out,0x0102,r,4,300,true,&np); dump(out,n);
  n=sb_can_encode_frame(out,sizeof out,0x0103,r+1,1,0,false,&np); dump(out,n);

  /* UART: ch0 "AT\r", ch1 "OK" with framing error on K, ch2 break, ch0 '~' after a drop */
  const uint32_t baud[SB_UART_CHANNELS] = {115200, 115200, 19200};
  sb_uart_record_t u[8]; memset(u,0,sizeof u);
  u[0].chan=0; u[0].data='A';  u[0].timestamp=10000;
  u[1].chan=0; u[1].data='T';  u[1].timestamp=10087;
  u[2].chan=0; u[2].data='\r'; u[2].timestamp=10174;
  u[3].chan=1; u[3].data='O';  u[3].timestamp=20000;
  u[4].chan=1; u[4].data='K';  u[4].timestamp=20087; u[4].framing_err=true;
  u[5].chan=2; u[5].data=0;    u[5].timestamp=30000; u[5].brk=true;
  u[6].chan=0; u[6].data='~';  u[6].timestamp=40000; u[6].dropped=true;
  n=sb_uart_encode_frame(out,sizeof out,0x0200,baud,u,7,5,&np); fprintf(stderr,"uart packed %zu\n",np); dump(out,n);
  sbb_battery_report_t b = {.uptime_ms=0x12345, .vbat_mv=3712, .current_ma=-250,
    .soc_pct=57, .rm_mah=640, .fcc_mah=1150, .gauge_flags=0x0189, .state=2};
  sb_link_stats_t ls = {.spi_transactions=42, .link_frames_ok=40, .link_errors=2,
    .fpga_records_dropped=0, .ble_frames_sent=100, .ble_failures_or_drops=0};
  n=sb_battery_encode_frame_ex(out,sizeof out,65535,&b,&ls); dump(out,n);
  n=sb_battery_encode_frame(out,sizeof out,0,&b); dump(out,n);
  sb_ctr_record_t ctr = {.rise=1000, .timestamp=100000000, .glitch=3, .level=true, .dropped=true};
  n=sb_ctr_encode_frame(out,sizeof out,9,&ctr,1,true,&np); dump(out,n);
  return 0;}
"""


@pytest.mark.skipif(shutil.which("gcc") is None or not os.path.exists(FW_C),
                    reason="gcc or firmware source not available")
def test_parse_firmware_encoder_output(tmp_path):
    c = tmp_path / "x.c"
    c.write_text(SRC)
    exe = tmp_path / "x"
    main_dir = os.path.dirname(FW)
    board_include = os.path.join(main_dir, "..", "components", "signalbench_board", "include")
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", FW,
                    "-I", main_dir, "-I", board_include, "-o", str(exe), str(c), FW_C,
                    os.path.join(main_dir, "signalbench_battery_frame.c")], check=True)
    lines = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split()
    assert all(bytes.fromhex(line)[3:5] == b"\x01\x01" and len(bytes.fromhex(line)) <= 244 for line in lines)

    f = sb.parse_frame(bytes.fromhex(lines[0]))
    assert f.seq is None and f.flags == 0x03 and f.overflow == 300 and f.unknown_tlvs == []
    assert f.battery_pct is None and f.fpga_errors == 0x50 and f.mcu_errors == 0
    got = [(r.can_id, r.dlc, r.data, r.rtr, r.err, r.rec_dropped, r.link_dropped, r.timestamp) for r in f.can]
    assert got == [
        (0x123, 8, bytes(0x11 * (i + 1) for i in range(8)), False, 0, False, True, 0x12345),
        (0x18FF50E5, 0, b"", False, 0, True, True, 0xDEADBEEF),
        (0x456, 4, b"", True, 3, False, True, 7),
        (0x7FF, 8, bytes(range(8)), False, 4, False, True, 9),   # wire DLC 12 -> TLV DLC 8
    ]
    assert f.can[1].extended and not f.can[0].extended
    f2 = sb.parse_frame(bytes.fromhex(lines[1]))
    assert f2.flags == 0x02 and len(f2.can) == 1 and f2.can[0].rec_dropped and not f2.can[0].link_dropped

    u = sb.parse_frame(bytes.fromhex(lines[2]))
    assert u.transport == sb.TR_UART and u.seq is None and u.overflow == 5 and u.unknown_tlvs == []
    assert u.fpga_errors == 0x50
    assert u.baud is None   # section 5: no top-level 0x50
    assert [(r.chan, r.baud, r.ts_us, r.data, r.status) for r in u.uart] == [
        (0, 115200, 10000, b"AT\r", 0),
        (1, 115200, 20000, b"OK", sb.UART_ST_FRAMING),
        (2, 19200, 30000, b"\x00", sb.UART_ST_BREAK),
        (0, 115200, 40000, b"~", sb.UART_ST_DROPPED),
    ]

    battery = sb.parse_frame(bytes.fromhex(lines[3]))
    assert len(battery.raw) == 50 and battery.transport == sb.TR_SYSTEM and battery.seq is None
    assert battery.battery_pct == 57 and battery.fpga_errors == 0 and battery.mcu_errors == 0
    assert battery.battery.current_mA == -250 and battery.battery.soc_pct == 57
    assert battery.battery.gauge_flags == 0x0189 and battery.battery.state == 2
    assert battery.unknown_tlvs[0][0] == 0xB2 and len(battery.unknown_tlvs[0][1]) == 24
    assert len(bytes.fromhex(lines[4])) == 24 and sb.parse_frame(bytes.fromhex(lines[4])).seq is None
    counter = sb.parse_frame(bytes.fromhex(lines[5]))
    assert len(counter.raw) == 21 and counter.transport == sb.TR_DIO and counter.flags == 2
    assert counter.unknown_tlvs[0] == (0x30, b"\x02")
