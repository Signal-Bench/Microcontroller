#pragma once

// ESP -> FPGA config block (docs/PROTOCOL_V3_CONTRACT.md section 3), replacing the old
// unconfirmed 1-byte mode transaction. Sent as its own CS transaction on the link SPI:
//
//   C3 | gen u8 | probe_mode u8 | spi_cfg u8 | div0 u16 LE | div1 u16 LE | div2 u16 LE |
//   div3 u16 LE | crc16 BE                                                     (14 bytes)
//
// CRC-16/CCITT-FALSE over bytes 0..11 (same CRC and byte order as the 0x5C control
// block). The FPGA latches it only with a correct CRC and every field in range, and
// echoes {gen, probe_mode} in MISO bytes 3-4 of every following 0x5C read frame.
//
// The state machine below decides when the SPI task sends the block and whether the
// FPGA has confirmed it: the block is sent after every link (re)sync and on every
// change, resent every 100 ms until the echo matches, and after 10 failed tries the
// FPGA error bit 0x08 CONTROL is raised until the echo matches.
//
// gen: incremented for each new config. It wraps 255 -> 1, never 0: 0 is the FPGA reset
// value (and what pre-v3 gateware returns in bytes 3-4), so an echo of gen 0 can never
// confirm a config the ESP sent.
//
// The CRC is sb_fpga_link_crc16() (signalbench_fpga_link.c), the 0x5C block's CRC.
// Pure C, no ESP-IDF dependency, no locking: the caller serialises access.
// Host-tested by tests/test_fpga_cfg.c.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SB_CFG_MAGIC              0xC3u
#define SB_CFG_BLOCK_LEN          14u
#define SB_CFG_CRC_LEN_COVERED    12u
#define SB_CFG_UART_CHANNELS      4u
#define SB_CFG_FPGA_CLK_HZ        12000000u
#define SB_CFG_DIV_MIN            16u
#define SB_CFG_DIV_MAX            65535u

#define SB_CFG_PROBE_UART         0u   // PROBE1 = UART ch3 RX, PROBE2 = edge counter (reset default)
#define SB_CFG_PROBE_DIO          1u   // PROBE1..8 = DIO bit 0..7
#define SB_CFG_PROBE_SPI          2u   // PROBE1 SCK, PROBE2 MOSI, PROBE3 MISO, PROBE4 CS
#define SB_CFG_PROBE_I2C          3u   // PROBE1 SCL, PROBE2 SDA
#define SB_CFG_PROBE_MODES        4u
#define SB_CFG_PROBE_UNCONFIRMED  0xFFu

#define SB_CFG_SPI_CPHA           0x01u
#define SB_CFG_SPI_CPOL           0x02u
#define SB_CFG_SPI_LSB_FIRST      0x04u
#define SB_CFG_SPI_MASK           0x07u

#define SB_CFG_RESEND_MS          100u
#define SB_CFG_MAX_TRIES          10u

// FPGA reset defaults (contract section 3).
#define SB_CFG_RESET_DIV_RS232    1250u   // 9600 baud
#define SB_CFG_RESET_DIV_PROBE    104u    // 115200 baud (nominal)

typedef struct {
    uint8_t gen;
    uint8_t probe_mode;
    uint8_t spi_cfg;
    uint16_t div[SB_CFG_UART_CHANNELS];
} sb_fpga_cfg_t;

// round(12 000 000 / baud). false (and *div untouched) when baud is 0 or the divisor is
// outside 16..65535.
bool sb_fpga_cfg_divisor(uint32_t baud, uint16_t *div);

bool sb_fpga_cfg_valid(const sb_fpga_cfg_t *cfg);

// Encode the 14-byte block. Returns SB_CFG_BLOCK_LEN, or 0 for an invalid config.
size_t sb_fpga_cfg_encode(uint8_t out[SB_CFG_BLOCK_LEN], const sb_fpga_cfg_t *cfg);

// SET_MODE transport -> probe_mode: SPI 2, I2C 3, DIO 1, UART 0. CAN (3) and all (0xFF)
// leave the probe mode unchanged (returns false).
bool sb_fpga_cfg_probe_mode_for_transport(uint8_t transport, uint8_t *probe_mode);

typedef struct {
    sb_fpga_cfg_t want;                          // the config the ESP wants applied
    uint32_t want_baud[SB_CFG_UART_CHANNELS];    // requested bauds behind want.div
    uint32_t want_req;                           // request number of `want` (monotonic)
    sb_fpga_cfg_t applied;                       // last config the FPGA confirmed
    uint32_t applied_baud[SB_CFG_UART_CHANNELS]; // live configured bauds (UART TLV 0x50, GET_BAUD)
    uint32_t applied_req;                        // request number the echo confirmed
    bool confirmed;                              // the latest echo matches `want`
    bool send_now;                               // send at the next opportunity
    uint8_t tries;                               // sends of `want` without a matching echo
    uint32_t last_send_ms;
} sb_fpga_cfg_sm_t;

// want: gen 1, probe_mode 0, spi_cfg 0, divisors from boot_baud (falling back to the
// FPGA reset defaults for an out-of-range baud). applied: the FPGA reset defaults
// (gen 0, 9600/9600/9600/115200). A first send is due immediately.
void sb_fpga_cfg_sm_init(sb_fpga_cfg_sm_t *sm, const uint32_t boot_baud[SB_CFG_UART_CHANNELS]);

// Change requests. Each returns the request number to wait for with
// sb_fpga_cfg_sm_done(), or 0 for an invalid argument. A request that changes nothing
// creates no new generation and returns the current request number.
uint32_t sb_fpga_cfg_sm_set_probe_mode(sb_fpga_cfg_sm_t *sm, uint8_t probe_mode);
uint32_t sb_fpga_cfg_sm_set_baud(sb_fpga_cfg_sm_t *sm, uint8_t channel, uint32_t baud);
uint32_t sb_fpga_cfg_sm_set_spi_cfg(sb_fpga_cfg_sm_t *sm, uint8_t spi_cfg);

// The FPGA has confirmed request `req` (or a later one that includes it).
bool sb_fpga_cfg_sm_done(const sb_fpga_cfg_sm_t *sm, uint32_t req);

// Link (re)sync: send again and wait for a fresh echo.
void sb_fpga_cfg_sm_resync(sb_fpga_cfg_sm_t *sm);

// Should the block be sent now? (a change / resync, or unconfirmed for >= 100 ms)
bool sb_fpga_cfg_sm_due(const sb_fpga_cfg_sm_t *sm, uint32_t now_ms);

// Encode `want` for sending. Returns SB_CFG_BLOCK_LEN. *req (optional) = the request
// number of the encoded block, to hand back to sb_fpga_cfg_sm_sent().
size_t sb_fpga_cfg_sm_block(const sb_fpga_cfg_sm_t *sm, uint8_t out[SB_CFG_BLOCK_LEN], uint32_t *req);

// A send attempt of the block for request `req` finished (transmitted or SPI error alike:
// both count as a try). The block is encoded under the caller's lock but sent outside
// it, so a change request can land in between: then the block on the wire is already
// stale, and this call leaves send_now / tries alone so the new config goes out next.
void sb_fpga_cfg_sm_sent(sb_fpga_cfg_sm_t *sm, uint32_t now_ms, uint32_t req);

// Echo bytes 3-4 of a valid 0x5C read frame. gen 0 = the FPGA is at its reset config
// (power-up / reconfiguration, or pre-v3 gateware): `applied` / applied_baud fall back
// to the reset defaults until our block is confirmed again.
void sb_fpga_cfg_sm_echo(sb_fpga_cfg_sm_t *sm, uint8_t gen, uint8_t probe_mode);

// Roll back a SET_BAUD / SET_SPI_CFG request that was not confirmed in time, so a FAILED
// reply means nothing changed: the field returns to `prev_*` (a new generation) unless a
// later request already replaced the value this one set. Returns true when request `req`
// was confirmed after all (keep it; report OK), false when it was rolled back.
bool sb_fpga_cfg_sm_revert_baud(sb_fpga_cfg_sm_t *sm, uint32_t req, uint8_t channel,
                                uint32_t req_baud, uint32_t prev_baud);
bool sb_fpga_cfg_sm_revert_spi_cfg(sb_fpga_cfg_sm_t *sm, uint32_t req, uint8_t req_cfg, uint8_t prev_cfg);

// FPGA error 0x08 CONTROL: unconfirmed after SB_CFG_MAX_TRIES sends.
bool sb_fpga_cfg_sm_error(const sb_fpga_cfg_sm_t *sm);

// GET_STATUS fields: current generation, and the FPGA-confirmed probe_mode (0xFF until
// the echo matches).
uint8_t sb_fpga_cfg_sm_gen(const sb_fpga_cfg_sm_t *sm);
uint8_t sb_fpga_cfg_sm_mode_confirmed(const sb_fpga_cfg_sm_t *sm);
