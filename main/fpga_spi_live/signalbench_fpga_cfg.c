#include "signalbench_fpga_cfg.h"

#include <string.h>

#include "signalbench_fpga_link.h"

// SET_MODE transport numbers (sb_bus_type_t / control protocol).
#define TRANSPORT_I2C  0u
#define TRANSPORT_SPI  1u
#define TRANSPORT_DIO  2u
#define TRANSPORT_UART 4u

static const uint16_t k_reset_div[SB_CFG_UART_CHANNELS] = {
    SB_CFG_RESET_DIV_RS232, SB_CFG_RESET_DIV_RS232, SB_CFG_RESET_DIV_RS232, SB_CFG_RESET_DIV_PROBE,
};
static const uint32_t k_reset_baud[SB_CFG_UART_CHANNELS] = { 9600u, 9600u, 9600u, 115200u };

bool sb_fpga_cfg_divisor(uint32_t baud, uint16_t *div)
{
    if (div == NULL || baud == 0u) {
        return false;
    }
    // Round to nearest in 64-bit: (12e6 + baud/2) / baud.
    const uint64_t d = ((uint64_t)SB_CFG_FPGA_CLK_HZ + (uint64_t)(baud / 2u)) / (uint64_t)baud;
    if (d < SB_CFG_DIV_MIN || d > SB_CFG_DIV_MAX) {
        return false;
    }
    *div = (uint16_t)d;
    return true;
}

bool sb_fpga_cfg_valid(const sb_fpga_cfg_t *cfg)
{
    if (cfg == NULL || cfg->probe_mode >= SB_CFG_PROBE_MODES ||
        (cfg->spi_cfg & (uint8_t)~SB_CFG_SPI_MASK) != 0u) {
        return false;
    }
    for (size_t i = 0u; i < SB_CFG_UART_CHANNELS; i++) {
        if (cfg->div[i] < SB_CFG_DIV_MIN) {   // u16 cannot exceed SB_CFG_DIV_MAX
            return false;
        }
    }
    return true;
}

size_t sb_fpga_cfg_encode(uint8_t out[SB_CFG_BLOCK_LEN], const sb_fpga_cfg_t *cfg)
{
    if (out == NULL || !sb_fpga_cfg_valid(cfg)) {
        return 0u;
    }
    out[0] = SB_CFG_MAGIC;
    out[1] = cfg->gen;
    out[2] = cfg->probe_mode;
    out[3] = cfg->spi_cfg;
    for (size_t i = 0u; i < SB_CFG_UART_CHANNELS; i++) {
        out[4u + 2u * i] = (uint8_t)(cfg->div[i] & 0xFFu);
        out[5u + 2u * i] = (uint8_t)(cfg->div[i] >> 8);
    }
    const uint16_t crc = sb_fpga_link_crc16(out, SB_CFG_CRC_LEN_COVERED);
    out[12] = (uint8_t)(crc >> 8);     // big-endian, as the 0x5C block
    out[13] = (uint8_t)(crc & 0xFFu);
    return SB_CFG_BLOCK_LEN;
}

bool sb_fpga_cfg_probe_mode_for_transport(uint8_t transport, uint8_t *probe_mode)
{
    uint8_t m;

    switch (transport) {
    case TRANSPORT_I2C:  m = SB_CFG_PROBE_I2C;  break;
    case TRANSPORT_SPI:  m = SB_CFG_PROBE_SPI;  break;
    case TRANSPORT_DIO:  m = SB_CFG_PROBE_DIO;  break;
    case TRANSPORT_UART: m = SB_CFG_PROBE_UART; break;
    default:             return false;   // CAN, all (0xFF), anything else: unchanged
    }
    if (probe_mode != NULL) {
        *probe_mode = m;
    }
    return true;
}

void sb_fpga_cfg_sm_init(sb_fpga_cfg_sm_t *sm, const uint32_t boot_baud[SB_CFG_UART_CHANNELS])
{
    if (sm == NULL) {
        return;
    }
    memset(sm, 0, sizeof(*sm));
    for (size_t i = 0u; i < SB_CFG_UART_CHANNELS; i++) {
        uint16_t d = k_reset_div[i];
        uint32_t b = k_reset_baud[i];
        if (boot_baud != NULL && sb_fpga_cfg_divisor(boot_baud[i], &d)) {
            b = boot_baud[i];
        } else {
            d = k_reset_div[i];
        }
        sm->want.div[i] = d;
        sm->want_baud[i] = b;
        sm->applied.div[i] = k_reset_div[i];
        sm->applied_baud[i] = k_reset_baud[i];
    }
    sm->want.gen = 1u;
    sm->want_req = 1u;
    sm->send_now = true;
}

static uint32_t new_generation(sb_fpga_cfg_sm_t *sm)
{
    sm->want.gen = (uint8_t)(sm->want.gen + 1u);
    if (sm->want.gen == 0u) {
        sm->want.gen = 1u;   // 0 = FPGA reset / pre-v3 echo: never a valid confirmation
    }
    sm->want_req++;
    sm->confirmed = false;
    sm->send_now = true;
    sm->tries = 0u;
    return sm->want_req;
}

uint32_t sb_fpga_cfg_sm_set_probe_mode(sb_fpga_cfg_sm_t *sm, uint8_t probe_mode)
{
    if (sm == NULL || probe_mode >= SB_CFG_PROBE_MODES) {
        return 0u;
    }
    if (sm->want.probe_mode == probe_mode) {
        return sm->want_req;
    }
    sm->want.probe_mode = probe_mode;
    return new_generation(sm);
}

uint32_t sb_fpga_cfg_sm_set_baud(sb_fpga_cfg_sm_t *sm, uint8_t channel, uint32_t baud)
{
    uint16_t d = 0u;

    if (sm == NULL || channel >= SB_CFG_UART_CHANNELS || !sb_fpga_cfg_divisor(baud, &d)) {
        return 0u;
    }
    if (sm->want.div[channel] == d && sm->want_baud[channel] == baud) {
        return sm->want_req;
    }
    sm->want.div[channel] = d;
    sm->want_baud[channel] = baud;
    return new_generation(sm);
}

uint32_t sb_fpga_cfg_sm_set_spi_cfg(sb_fpga_cfg_sm_t *sm, uint8_t spi_cfg)
{
    if (sm == NULL || (spi_cfg & (uint8_t)~SB_CFG_SPI_MASK) != 0u) {
        return 0u;
    }
    if (sm->want.spi_cfg == spi_cfg) {
        return sm->want_req;
    }
    sm->want.spi_cfg = spi_cfg;
    return new_generation(sm);
}

bool sb_fpga_cfg_sm_done(const sb_fpga_cfg_sm_t *sm, uint32_t req)
{
    return sm != NULL && req != 0u && sm->applied_req >= req;
}

void sb_fpga_cfg_sm_resync(sb_fpga_cfg_sm_t *sm)
{
    if (sm != NULL) {
        sm->confirmed = false;
        sm->send_now = true;
        sm->tries = 0u;
    }
}

bool sb_fpga_cfg_sm_due(const sb_fpga_cfg_sm_t *sm, uint32_t now_ms)
{
    if (sm == NULL) {
        return false;
    }
    return sm->send_now || (!sm->confirmed && (uint32_t)(now_ms - sm->last_send_ms) >= SB_CFG_RESEND_MS);
}

size_t sb_fpga_cfg_sm_block(const sb_fpga_cfg_sm_t *sm, uint8_t out[SB_CFG_BLOCK_LEN], uint32_t *req)
{
    if (sm == NULL) {
        return 0u;
    }
    if (req != NULL) {
        *req = sm->want_req;
    }
    return sb_fpga_cfg_encode(out, &sm->want);
}

void sb_fpga_cfg_sm_sent(sb_fpga_cfg_sm_t *sm, uint32_t now_ms, uint32_t req)
{
    if (sm == NULL || req != sm->want_req) {
        return;   // a newer request arrived during the transfer: it is still due
    }
    sm->send_now = false;
    sm->last_send_ms = now_ms;
    if (sm->tries < 0xFFu) {
        sm->tries++;
    }
}

void sb_fpga_cfg_sm_echo(sb_fpga_cfg_sm_t *sm, uint8_t gen, uint8_t probe_mode)
{
    if (sm == NULL) {
        return;
    }
    if (gen == 0u) {
        // FPGA reset config: whatever it confirmed before is gone.
        sm->applied.gen = 0u;
        sm->applied.probe_mode = SB_CFG_PROBE_UART;
        sm->applied.spi_cfg = 0u;
        for (size_t i = 0u; i < SB_CFG_UART_CHANNELS; i++) {
            sm->applied.div[i] = k_reset_div[i];
            sm->applied_baud[i] = k_reset_baud[i];
        }
    }
    if (gen == sm->want.gen && probe_mode == sm->want.probe_mode) {
        if (!sm->confirmed) {
            sm->confirmed = true;
            sm->tries = 0u;
            sm->applied = sm->want;
            memcpy(sm->applied_baud, sm->want_baud, sizeof(sm->applied_baud));
            sm->applied_req = sm->want_req;
        }
    } else if (sm->confirmed) {
        // The FPGA no longer holds our config (reconfigured / reset without a link
        // resync being seen): send it again at once.
        sm->confirmed = false;
        sm->send_now = true;
        sm->tries = 0u;
    }
}

bool sb_fpga_cfg_sm_revert_baud(sb_fpga_cfg_sm_t *sm, uint32_t req, uint8_t channel,
                                uint32_t req_baud, uint32_t prev_baud)
{
    if (sm == NULL || channel >= SB_CFG_UART_CHANNELS) {
        return false;
    }
    if (sb_fpga_cfg_sm_done(sm, req)) {
        return true;
    }
    if (sm->want_baud[channel] == req_baud) {
        (void)sb_fpga_cfg_sm_set_baud(sm, channel, prev_baud);   // prev came from want: always valid
    }
    return false;
}

bool sb_fpga_cfg_sm_revert_spi_cfg(sb_fpga_cfg_sm_t *sm, uint32_t req, uint8_t req_cfg, uint8_t prev_cfg)
{
    if (sm == NULL) {
        return false;
    }
    if (sb_fpga_cfg_sm_done(sm, req)) {
        return true;
    }
    if (sm->want.spi_cfg == req_cfg) {
        (void)sb_fpga_cfg_sm_set_spi_cfg(sm, prev_cfg);
    }
    return false;
}

bool sb_fpga_cfg_sm_error(const sb_fpga_cfg_sm_t *sm)
{
    return sm != NULL && !sm->confirmed && sm->tries >= SB_CFG_MAX_TRIES;
}

uint8_t sb_fpga_cfg_sm_gen(const sb_fpga_cfg_sm_t *sm)
{
    return (sm != NULL) ? sm->want.gen : 0u;
}

uint8_t sb_fpga_cfg_sm_mode_confirmed(const sb_fpga_cfg_sm_t *sm)
{
    return (sm != NULL && sm->confirmed) ? sm->want.probe_mode : SB_CFG_PROBE_UNCONFIRMED;
}
