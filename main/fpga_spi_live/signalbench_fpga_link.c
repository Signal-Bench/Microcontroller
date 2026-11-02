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

// Table-driven: a 2 KB read every few ms at 1 Mbps would cost several percent
// of the CPU bit by bit.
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

void sb_fpga_link_init(sb_fpga_link_t *link, bool check_counter)
{
    memset(link, 0, sizeof(*link));
    link->check_counter = check_counter;
}

void sb_fpga_link_unsync(sb_fpga_link_t *link)
{
    link->synced = false;
    link->counter_primed = false;
}

void sb_fpga_link_build_ctrl(const sb_fpga_link_t *link, uint8_t *tx, size_t read_len)
{
    uint16_t crc;

    memset(tx, 0, read_len);
    tx[0] = SB_FPGA_LINK_CTRL_MAGIC;
    tx[1] = (uint8_t)(link->expected);
    tx[2] = (uint8_t)(link->expected >> 8);
    tx[3] = (uint8_t)(link->expected >> 16);
    tx[4] = (uint8_t)(link->expected >> 24);
    tx[5] = (uint8_t)(read_len);
    tx[6] = (uint8_t)(read_len >> 8);
    tx[7] = link->synced ? SB_FPGA_LINK_FLAG_ACK_VALID : 0u;
    crc = sb_fpga_link_crc16(tx, 8);
    tx[8] = (uint8_t)(crc >> 8);
    tx[9] = (uint8_t)crc;
}

// Walk the new samples of the test counter. A jump is fine only if the FPGA
// has reported at least that many drops; anything beyond is transport loss.
static void check_counter(sb_fpga_link_t *link, const uint8_t *payload, size_t samples)
{
    for (size_t i = 0; i < samples; i++) {
        const uint16_t v = get_le16(&payload[2u * i]);

        if (link->counter_primed) {
            const uint16_t gap = (uint16_t)(v - link->counter_next);
            if (gap != 0u) {
                link->stats.counter_gaps++;
                link->stats.counter_missing += gap;
                if (gap <= link->drop_credit) {
                    link->drop_credit -= gap;
                } else {
                    link->stats.unexplained += gap - link->drop_credit;
                    link->drop_credit = 0;
                }
            }
        }
        link->counter_next = (uint16_t)(v + 1u);
        link->counter_primed = true;
    }
}

sb_fpga_link_result_t sb_fpga_link_process(sb_fpga_link_t *link, const uint8_t *rx, size_t read_len,
                                           sb_fpga_link_frame_t *frame)
{
    if (read_len < SB_FPGA_LINK_OVERHEAD ||
        rx[0] != 0xA5u || rx[1] != 0x5Au || rx[2] != SB_FPGA_LINK_VERSION) {
        link->stats.bad_sync++;
        return SB_FPGA_LINK_BAD_SYNC;
    }

    const uint16_t count = get_le16(&rx[15]);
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

    const uint32_t start = get_le32(&rx[11]);
    const uint32_t dropped = get_le32(&rx[17]);
    const uint8_t status = rx[21];

    link->stats.frames_ok++;
    if (status & SB_FPGA_LINK_ST_CTRL_BAD) {
        link->stats.ctrl_bad++;
    }
    if (status & SB_FPGA_LINK_ST_ACK_REJECTED) {
        link->stats.ack_rejected++;
    }

    // First frame, or the FPGA no longer recognises our position (it was
    // reconfigured): take the stream from wherever it starts.
    if (!link->synced || (status & SB_FPGA_LINK_ST_ACK_REJECTED)) {
        if (link->synced) {
            link->stats.resyncs++;
        }
        link->synced = true;
        link->expected = start;
        link->counter_primed = false;
        link->last_dropped = dropped;
        link->drop_credit = 0;
    }

    link->drop_credit += dropped - link->last_dropped;
    link->last_dropped = dropped;
    link->stats.fpga_dropped = dropped;

    // Samples of this frame we already have: the FPGA resends from its oldest
    // unacknowledged sample, which is behind us if it missed our last ack.
    int32_t behind = (int32_t)(link->expected - start);
    if (behind < 0) {
        // The FPGA freed samples we never acknowledged. The protocol cannot
        // produce this; resynchronise rather than wait on data that is gone.
        link->stats.resyncs++;
        link->expected = start;
        link->counter_primed = false;
        behind = 0;
    }
    const uint16_t skip = ((uint32_t)behind > count) ? count : (uint16_t)behind;
    const uint16_t fresh = (uint16_t)(count - skip);

    link->stats.samples_dup += skip;
    link->stats.samples_new += fresh;
    if ((uint32_t)behind < count) {
        link->expected = start + count;
    }

    const uint8_t *payload = &rx[SB_FPGA_LINK_HDR_LEN + 2u * (size_t)skip];
    if (link->check_counter) {
        check_counter(link, payload, fresh);
    }

    if (frame != NULL) {
        frame->start = start;
        frame->count = count;
        frame->dropped = dropped;
        frame->status = status;
        frame->payload = payload;
        frame->payload_len = 2u * (size_t)fresh;
        frame->full = (count >= (read_len - SB_FPGA_LINK_OVERHEAD) / 2u);
        frame->cfg_gen = rx[SB_FPGA_LINK_ECHO_GEN_AT];
        frame->cfg_probe_mode = rx[SB_FPGA_LINK_ECHO_MODE_AT];
    }
    return SB_FPGA_LINK_OK;
}

sb_fpga_link_result_t sb_fpga_link_peek(const sb_fpga_link_t *link, const uint8_t *rx, size_t read_len,
                                        sb_fpga_link_frame_t *frame)
{
    if (link == NULL || rx == NULL) {
        return SB_FPGA_LINK_BAD_SYNC;
    }
    sb_fpga_link_t scratch = *link;   // process() on a copy: the real link never moves
    return sb_fpga_link_process(&scratch, rx, read_len, frame);
}
