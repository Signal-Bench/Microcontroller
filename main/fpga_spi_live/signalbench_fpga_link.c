#include "signalbench_fpga_link.h"

#include <string.h>

static uint16_t s_crc_table[256];
static bool s_crc_table_ready;

static void crc_table_init(void)
{
    for (unsigned i = 0; i < 256u; i++) {
        uint16_t c = (uint16_t)(i << 8);
        for (unsigned b = 0; b < 8u; b++) {
            c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
        }
        s_crc_table[i] = c;
    }
    s_crc_table_ready = true;
}

// Table-driven: a 2 KB read every few ms would cost several percent of the
// CPU bit by bit.
uint16_t sb_fpga_link_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;

    if (!s_crc_table_ready) {
        crc_table_init();
    }
    for (size_t i = 0; i < len; i++) {
        crc = (uint16_t)((crc << 8) ^ s_crc_table[((crc >> 8) ^ data[i]) & 0xFFu]);
    }
    return crc;
}

static uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

void sb_fpga_link_init(sb_fpga_link_t *link)
{
    memset(link, 0, sizeof(*link));
}

void sb_fpga_link_unsync(sb_fpga_link_t *link)
{
    link->synced = false;
}

void sb_fpga_link_rewind_unsync(sb_fpga_link_t *link)
{
    link->expected = link->prev_expected;
    link->synced = false;
}

void sb_fpga_link_expect_reject(sb_fpga_link_t *link)
{
    link->reject_expected = true;
}

void sb_fpga_link_build_ctrl(const sb_fpga_link_t *link, const sb_fpga_regop_t *op,
                             uint8_t *tx, size_t read_len)
{
    uint8_t flags = link->synced ? SB_FPGA_LINK_FLAG_ACK_VALID : 0u;
    uint8_t addr = 0u;
    uint32_t value = 0u;

    if (op != NULL && op->kind == SB_FPGA_REGOP_WRITE) {
        flags |= SB_FPGA_LINK_FLAG_REG_WRITE;
        addr = op->addr;
        value = op->value;
    } else if (op != NULL && op->kind == SB_FPGA_REGOP_READ) {
        flags |= SB_FPGA_LINK_FLAG_REG_READ;
        addr = op->addr;
    }

    memset(tx, 0, read_len);
    tx[0] = SB_FPGA_LINK_CTRL_MAGIC;
    put_le32(&tx[1], link->expected);
    tx[5] = (uint8_t)(read_len);
    tx[6] = (uint8_t)(read_len >> 8);
    tx[7] = flags;
    tx[8] = addr;
    put_le32(&tx[9], value);
    const uint16_t crc = sb_fpga_link_crc16(tx, 13u);
    tx[13] = (uint8_t)(crc >> 8);
    tx[14] = (uint8_t)crc;
}

sb_fpga_link_result_t sb_fpga_link_process(sb_fpga_link_t *link, const uint8_t *rx, size_t read_len,
                                           sb_fpga_link_frame_t *frame)
{
    if (read_len < SB_FPGA_LINK_OVERHEAD ||
        rx[0] != 0xA5u || rx[1] != 0x5Au || rx[2] != SB_FPGA_LINK_VERSION) {
        link->stats.bad_sync++;
        return SB_FPGA_LINK_BAD_SYNC;
    }

    const uint16_t count = get_le16(&rx[20]);
    const size_t crc_at = SB_FPGA_LINK_HDR_LEN + 2u * (size_t)count;
    if (crc_at + 2u > read_len) {
        link->stats.bad_len++;
        return SB_FPGA_LINK_BAD_LEN;
    }
    const uint16_t crc_rx = (uint16_t)(((uint16_t)rx[crc_at] << 8) | rx[crc_at + 1u]);
    if (sb_fpga_link_crc16(rx, crc_at) != crc_rx) {
        link->stats.bad_crc++;
        return SB_FPGA_LINK_BAD_CRC;
    }

    const uint32_t start = get_le32(&rx[16]);
    const uint32_t dropped = get_le32(&rx[22]);
    const uint8_t status = rx[26];
    const bool rejected = (status & SB_FPGA_LINK_ST_ACK_REJECTED) != 0u;
    bool resynced = false;
    bool jumped = false;
    bool lost = false;

    link->prev_expected = link->expected;
    link->stats.frames_ok++;
    if (status & SB_FPGA_LINK_ST_CTRL_BAD) {
        link->stats.ctrl_bad++;
    }

    // First frame, after a planned unsync, or the FPGA no longer recognises
    // our position (restart / reboot): take the stream from wherever it starts.
    if (!link->synced || rejected) {
        resynced = true;
        jumped = link->has_position && start != link->expected;
        if (link->synced && rejected && !link->reject_expected) {
            // Not caused by one of our writes: the FPGA lost our position.
            link->stats.ack_rejected++;
            link->stats.resyncs++;
            lost = true;
        }
        link->synced = true;
        link->has_position = true;
        link->expected = start;
    }
    link->reject_expected = false;
    link->stats.fpga_dropped = dropped;

    // Samples of this frame we already have: the FPGA resends from its oldest
    // unacknowledged sample, which is behind us if it missed our last ack.
    int32_t behind = (int32_t)(link->expected - start);
    if (behind < 0) {
        // The FPGA freed samples we never acknowledged. The protocol cannot
        // produce this; resynchronise rather than wait on data that is gone.
        link->stats.resyncs++;
        link->expected = start;
        resynced = true;
        jumped = true;
        lost = true;
        behind = 0;
    }
    const uint16_t skip = ((uint32_t)behind > count) ? count : (uint16_t)behind;
    const uint16_t fresh = (uint16_t)(count - skip);

    link->stats.samples_dup += skip;
    link->stats.samples_new += fresh;
    if ((uint32_t)behind < count) {
        link->expected = start + count;
    }

    if (frame != NULL) {
        frame->start = start;
        frame->count = count;
        frame->dropped = dropped;
        frame->status = status;
        frame->cap_status = rx[27];
        frame->reg_addr = rx[28];
        frame->reg_value = get_le32(&rx[29]);
        frame->payload = &rx[SB_FPGA_LINK_HDR_LEN + 2u * (size_t)skip];
        frame->payload_len = 2u * (size_t)fresh;
        frame->full = (count >= (read_len - SB_FPGA_LINK_OVERHEAD) / 2u);
        frame->resynced = resynced;
        frame->jumped = jumped;
        frame->lost = lost;
    }
    return SB_FPGA_LINK_OK;
}
