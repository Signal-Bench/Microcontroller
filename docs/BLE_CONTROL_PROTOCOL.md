# SignalBench BLE control channel (phone → board commands), protocol v1

Status: draft 2026-10-15 (Charles). Sits **on top of** the status-prefix data format
(`docs/STATUS_TLV_PACKET_FORMAT.md`). The data stream is not changed in any way.

## 1. What changes on the BLE link

Same device name (`BenchTop`), same service `00000010-5f88-1eb5-3d4a-427c9f2bd15a`.

| Characteristic | UUID | Properties | Direction | Status |
|---|---|---|---|---|
| Data | `00000011-5f88-1eb5-3d4a-427c9f2bd15a` | Read, Notify | board → phone | **unchanged** |
| Command | `00000012-5f88-1eb5-3d4a-427c9f2bd15a` | Write, Write Without Response | phone → board | **new** (the app already writes here) |
| Reply | `00000013-5f88-1eb5-3d4a-427c9f2bd15a` | Read, Notify (+ CCCD) | board → phone | **new** |

Replies travel on their own characteristic so the data decoder never sees them.
A phone that never subscribes to Reply still gets its commands executed; it just gets no answer.

## 2. Command (phone writes to 0x0012)

```
byte 0   opcode
byte 1   request_id   chosen by the phone, 1..255, echoed in the reply (0 is reserved)
byte 2.. arguments    fixed length per opcode (table below)
```

Maximum write is 20 bytes (fits the default 23-byte ATT MTU). A write whose length does not
match the opcode's argument length is answered `BAD_LENGTH` and not executed. A write longer
than 20 bytes never reaches the firmware: the BLE stack rejects it (an ATT error for a Write
Request, silently dropped for a Write Without Response), so it gets no `BAD_LENGTH` reply.

**Legacy one-byte write.** A write of exactly 1 byte with value `0x00..0x04` is treated as
`SET_MODE` with that transport (this is what the app's protocol picker already sends).
It is answered with `request_id = 0`. Any other 1-byte write is ignored with no reply.

## 3. Reply (board notifies on 0x0013)

```
byte 0   opcode | 0x80
byte 1   request_id (copied from the command; 0 for a legacy write)
byte 2   status
byte 3.. reply data (only when status = OK, fixed length per opcode)
```

| Status | Name | Meaning |
|---|---|---|
| `0x00` | OK | done |
| `0x01` | UNKNOWN_COMMAND | opcode not known by this firmware |
| `0x02` | BAD_LENGTH | wrong number of argument bytes |
| `0x03` | BAD_ARGUMENT | argument out of range |
| `0x04` | NOT_SUPPORTED | known command, but this build/FPGA cannot do it (e.g. runtime baud) |
| `0x05` | BUSY | board is in a state where it will not do this now (e.g. powering off) |
| `0x06` | FAILED | tried and failed (internal error) |

Commands are executed in order, one at a time. The phone should wait for a reply (timeout
2 s) before reusing a request_id.

## 4. Commands

Transport numbers are the data-stream ones: `0` I2C, `1` SPI, `2` DIO, `3` CAN, `4` UART, `0xFF` all.

| Op | Name | Args | Reply data (status OK) |
|---|---|---|---|
| `0x01` | GET_INFO | none | 8 bytes: u8 protocol_version (=1), u8 payload_mode (0 = raw/simulated build, 1 = sniffer-records build), u8 capabilities (bit0 SET_MODE, bit1 STREAM_ENABLE, bit2 SET_BAUD actually works, bit3 POWER_OFF, bit4 GET_STATUS, bit5 GET_BAUD), u8 mode (current SET_MODE value, `0xFF` = all), u8 stream_enabled (0/1), u8 uart_channels (4 in sniffer build, 0 otherwise), u16 firmware build id LE (0 if unknown) |
| `0x02` | SET_MODE | u8 transport | none |
| `0x03` | STREAM_ENABLE | u8 enable (0 = pause, 1 = resume). A pause persists across disconnect/reconnect until a resume (or reboot); GET_INFO `stream_enabled` reports it | none |
| `0x04` | SET_BAUD | u8 channel (0..3), u32 baud LE | none |
| `0x05` | GET_BAUD | u8 channel (0..3) | u32 baud LE |
| `0x06` | GET_STATUS | none | 11 bytes: u8 battery_pct (0..100, `0xFF` unknown), u16 vbat_mV LE (`0xFFFF` unknown), i16 current_mA LE (+ = charging, `0x7FFF` unknown), u8 power_state (0 running, 1 looks off / charge display), u8 usb_present, u8 charging, u8 charge_full, u8 fpga_errors, u8 mcu_errors (same bitmasks as the data prefix) |
| `0x07` | POWER_OFF | u8 confirm = `0xA5` | u8 outcome: 0 = turning off now (battery), 1 = USB is keeping power on, board will look off (LEDs dark; BLE and data keep running), 2 = already looks off |

### SET_MODE meaning, by build

* **Sniffer-records build** (`CONFIG_SIGNALBENCH_FPGA_PAYLOAD_RECORDS`, the real board with CAN/UART/DIO
  sniffing): all sniffers always run on the FPGA. SET_MODE is a **forwarding filter** on the
  ESP: only data packets of that transport are sent over BLE. `0xFF` = send everything (default
  at boot and after every new connection). `CAN`, `UART`, `DIO` are accepted;
  `I2C`/`SPI` are `NOT_SUPPORTED` (no such sniffer in this gateware).
* **Raw/simulated build:** SET_MODE switches the active stream source
  (`sb_stream_manager_select`). `0xFF` is `BAD_ARGUMENT` (only one source runs at a time).

### SET_BAUD

The FPGA UART sniffer bauds are fixed when the gateware is built, so today the firmware validates
the arguments (channel 0..3, baud 300..1000000, else `BAD_ARGUMENT`) and then answers
`NOT_SUPPORTED`. GET_INFO capability bit2 tells the app when a firmware+gateware pair can really
do it. Making it work needs an FPGA change (runtime divisor per channel plus a field in the
ESP → FPGA control block); the ESP side has one hook function for it.

### POWER_OFF

Behaves exactly like a short press of the power button: ring LED blinks 3 times; on battery the
board then cuts its own power (BLE disconnects about 2 s after the reply: 300 ms, the 600 ms blink,
then a 1 s USB-absent check before KILL; longer if a fuel-gauge update is in progress); with USB plugged
in the board cannot really turn off, so it goes to "looks off" (LEDs dark, same as the button; BLE stays connected and data keeps flowing).
The reply is sent **before** the board acts. A second POWER_OFF while one is in progress is `BUSY`.
There is no BLE "power on": the board is off, so it cannot hear the phone. Waking from "looks off"
is a button tap.

## 5. Examples

```
GET_STATUS, request 7:         phone → 06 07
                               board → 86 07 00  39  2C 0F  B0 FF  00 00 00 00  00 00
                               (57 %, 3884 mV, -80 mA, running, on battery, no errors)
SET_MODE CAN, request 8:       phone → 02 08 03          board → 82 08 00
SET_BAUD ch0 115200, req 9:    phone → 04 09 00 00 C2 01 00
                               board → 84 09 04          (NOT_SUPPORTED with current gateware)
POWER_OFF, request 10:         phone → 07 0A A5          board → 87 0A 00 00   (turning off)
Legacy picker byte (UART):     phone → 04                board → 82 00 00
Unknown opcode 0x30:           phone → 30 0B             board → B0 0B 01
```
