// Host tests for the framed FPGA link (signalbench_fpga_link.c).
//
// Two parts:
//   1. Unit tests on frames built here.
//   2. Replay of vectors/fpga_frames.txt: every SPI transfer from the FPGA
//      testbench (spi_frame_stream, `make vectors`), MOSI and MISO, run
//      through this parser. The control block this code builds must match
//      the testbench's byte for byte, and after each frame the stream
//      position must match the testbench's MCU model. So the C parser is
//      checked against frames the real RTL produced, not frames it made.

#define _POSIX_C_SOURCE 200809L   // getline

#include "signalbench_fpga_link.h"

#include <assert.h>
#include <sys/types.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ---------------------------------------------------------------------------
// Unit tests
// ---------------------------------------------------------------------------

static void put_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_le32(uint8_t *p, uint32_t v) { put_le16(p, (uint16_t)v); put_le16(p + 2, (uint16_t)(v >> 16)); }

// A valid frame of `count` counter samples starting at value `first_value`.
static void make_frame(uint8_t *rx, size_t len, uint32_t start, uint16_t count, uint32_t dropped,
                       uint8_t status, uint16_t first_value)
{
    size_t crc_at = SB_FPGA_LINK_HDR_LEN + 2u * count;
    uint16_t crc;

    assert(crc_at + 2u <= len);
    memset(rx, 0xFF, len);
    memset(rx, 0x00, SB_FPGA_LINK_HDR_LEN);
    rx[0] = 0xA5;
    rx[1] = 0x5A;
    rx[2] = SB_FPGA_LINK_VERSION;
    put_le32(&rx[11], start);
    put_le16(&rx[15], count);
    put_le32(&rx[17], dropped);
    rx[21] = status;
    for (uint16_t i = 0; i < count; i++) {
        put_le16(&rx[SB_FPGA_LINK_HDR_LEN + 2u * i], (uint16_t)(first_value + i));
    }
    crc = sb_fpga_link_crc16(rx, crc_at);
    rx[crc_at] = (uint8_t)(crc >> 8);
    rx[crc_at + 1u] = (uint8_t)crc;
}

static void test_crc_check_value(void)
{
    assert(sb_fpga_link_crc16((const uint8_t *)"123456789", 9) == 0x29B1);
}

static void test_ctrl_layout(void)
{
    sb_fpga_link_t link;
    uint8_t big[256];
    // First control block the FPGA testbench sent: unsynced, ack 0, 256-byte read.
    const uint8_t golden[] = {0x5c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0xd8, 0xdc};

    sb_fpga_link_init(&link, true);
    sb_fpga_link_build_ctrl(&link, big, sizeof(big));
    assert(memcmp(big, golden, sizeof(golden)) == 0);
    for (size_t i = sizeof(golden); i < sizeof(big); i++) {
        assert(big[i] == 0);
    }

    link.synced = true;
    link.expected = 0x12345678u;
    sb_fpga_link_build_ctrl(&link, big, sizeof(big));
    assert(big[1] == 0x78 && big[2] == 0x56 && big[3] == 0x34 && big[4] == 0x12);
    assert(big[7] == SB_FPGA_LINK_FLAG_ACK_VALID);
    assert(sb_fpga_link_crc16(big, 8) == (uint16_t)((big[8] << 8) | big[9]));
}

static void test_bad_frames_leave_state_alone(void)
{
    sb_fpga_link_t link;
    sb_fpga_link_frame_t f;
    uint8_t rx[256];

    sb_fpga_link_init(&link, true);
    make_frame(rx, sizeof(rx), 100, 10, 0, 0, 100);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.expected == 110);

    make_frame(rx, sizeof(rx), 110, 10, 0, SB_FPGA_LINK_ST_ACK_APPLIED, 110);
    rx[0] = 0xFF;                                       // no sync
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_BAD_SYNC);

    make_frame(rx, sizeof(rx), 110, 10, 0, SB_FPGA_LINK_ST_ACK_APPLIED, 110);
    put_le16(&rx[15], 200);                             // claims more than fits
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_BAD_LEN);

    make_frame(rx, sizeof(rx), 110, 10, 0, SB_FPGA_LINK_ST_ACK_APPLIED, 110);
    rx[30] ^= 0x01;                                     // one bit flipped in a sample
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_BAD_CRC);

    assert(link.expected == 110 && link.stats.samples_new == 10);
    assert(link.stats.bad_sync == 1 && link.stats.bad_len == 1 && link.stats.bad_crc == 1);
}

static void test_resend_overlap_is_skipped(void)
{
    sb_fpga_link_t link;
    sb_fpga_link_frame_t f;
    uint8_t rx[256];

    sb_fpga_link_init(&link, true);
    make_frame(rx, sizeof(rx), 0, 20, 0, 0, 0);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.expected == 20);

    // The FPGA missed our ack and resends from 10: 10 old samples, 15 new.
    make_frame(rx, sizeof(rx), 10, 25, 0, SB_FPGA_LINK_ST_CTRL_BAD, 10);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.expected == 35);
    assert(f.payload == &rx[SB_FPGA_LINK_HDR_LEN + 2u * 10u] && f.payload_len == 30);
    assert(link.stats.samples_dup == 10 && link.stats.samples_new == 35);

    // Entirely old: nothing new, position unchanged.
    make_frame(rx, sizeof(rx), 30, 5, 0, 0, 30);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.expected == 35 && f.payload_len == 0);
    assert(link.stats.unexplained == 0 && link.stats.counter_gaps == 0);
}

static void test_ack_rejected_resyncs(void)
{
    sb_fpga_link_t link;
    sb_fpga_link_frame_t f;
    uint8_t rx[256];

    sb_fpga_link_init(&link, false);
    make_frame(rx, sizeof(rx), 5000, 10, 0, 0, 0);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.expected == 5010);

    // FPGA reconfigured: offsets back at 0, our ack 5010 refused.
    make_frame(rx, sizeof(rx), 0, 8, 0, SB_FPGA_LINK_ST_ACK_REJECTED, 0);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.expected == 8 && f.payload_len == 16);
    assert(link.stats.resyncs == 1 && link.stats.ack_rejected == 1);
}

static void test_offset_wrap(void)
{
    sb_fpga_link_t link;
    sb_fpga_link_frame_t f;
    uint8_t rx[256];

    sb_fpga_link_init(&link, true);
    make_frame(rx, sizeof(rx), 0xFFFFFFF0u, 32, 0, 0, 0xFFF0);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.expected == 0x10u);

    // Overlap straddling the wrap: resend from 0xFFFFFFF8, 8 old samples.
    make_frame(rx, sizeof(rx), 0xFFFFFFF8u, 40, 0, 0, 0xFFF8);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.expected == 0x20u && f.payload_len == 2u * 16u);
    assert(link.stats.unexplained == 0);
}

static void test_counter_accounting(void)
{
    sb_fpga_link_t link;
    sb_fpga_link_frame_t f;
    uint8_t rx[256];

    sb_fpga_link_init(&link, true);
    make_frame(rx, sizeof(rx), 0, 10, 0, 0, 0);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);

    // The FPGA dropped 5 samples; values jump by 5. Explained.
    make_frame(rx, sizeof(rx), 10, 10, 5, SB_FPGA_LINK_ST_DROPPED, 15);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.stats.counter_missing == 5 && link.stats.unexplained == 0);

    // A 3-sample jump the FPGA did not report: transport loss.
    make_frame(rx, sizeof(rx), 20, 10, 5, 0, 28);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK);
    assert(link.stats.counter_missing == 8 && link.stats.unexplained == 3);
}

static void test_full_flag(void)
{
    sb_fpga_link_t link;
    sb_fpga_link_frame_t f;
    uint8_t rx[64];   // (64 - 24) / 2 = 20 samples fit

    sb_fpga_link_init(&link, false);
    make_frame(rx, sizeof(rx), 0, 20, 0, 0, 0);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK && f.full);
    make_frame(rx, sizeof(rx), 20, 19, 0, 0, 20);
    assert(sb_fpga_link_process(&link, rx, sizeof(rx), &f) == SB_FPGA_LINK_OK && !f.full);
}

// ---------------------------------------------------------------------------
// Vector replay
// ---------------------------------------------------------------------------

static size_t read_hex_line(FILE *fp, char tag, uint8_t *out, size_t max)
{
    char *line = NULL;
    size_t cap = 0, n = 0;
    ssize_t got = getline(&line, &cap, fp);
    char *p, *end;

    assert(got > 0 && line[0] == tag);
    p = line + 1;
    for (;;) {
        unsigned long v = strtoul(p, &end, 16);
        if (end == p) {
            break;
        }
        assert(n < max && v <= 0xFF);
        out[n++] = (uint8_t)v;
        p = end;
    }
    free(line);
    return n;
}

static void test_replay(const char *path)
{
    static uint8_t mosi[16], miso[SB_FPGA_LINK_MAX_READ], tx[SB_FPGA_LINK_MAX_READ];
    FILE *fp = fopen(path, "r");
    sb_fpga_link_t link;
    sb_fpga_link_frame_t f;
    unsigned records = 0, compared = 0, tb_total_gap = 0;
    char kind[32];
    int len;

    assert(fp != NULL && "run `make vectors` in fpga-code/spi_frame_stream and copy frames.txt");
    sb_fpga_link_init(&link, true);

    while (fscanf(fp, " T %d %31s\n", &len, kind) == 2) {
        unsigned exp_after, synced_after, gap_after;
        size_t nm, ns;

        nm = read_hex_line(fp, 'M', mosi, sizeof(mosi));
        ns = read_hex_line(fp, 'S', miso, sizeof(miso));
        assert(fscanf(fp, " E %x %u %u\n", &exp_after, &synced_after, &gap_after) == 3);
        assert(nm == SB_FPGA_LINK_CTRL_LEN);
        records++;

        if (strcmp(kind, "abort") == 0) {
            continue;   // a cut-off transfer: the testbench never parsed it either
        }
        if (strcmp(kind, "reboot") == 0) {
            sb_fpga_link_unsync(&link);
        }

        // The control block we would send must be exactly what the
        // testbench's MCU model sent — except where it injected a fault.
        if (strcmp(kind, "clean") == 0 || strcmp(kind, "reboot") == 0) {
            sb_fpga_link_build_ctrl(&link, tx, (size_t)len);
            if (memcmp(tx, mosi, SB_FPGA_LINK_CTRL_LEN) != 0) {
                fprintf(stderr, "record %u: control block differs from the testbench's\n", records);
                assert(0);
            }
            compared++;
        }

        assert(ns == (size_t)len);
        const sb_fpga_link_result_t r = sb_fpga_link_process(&link, miso, (size_t)len, &f);
        if (strcmp(kind, "miso_corrupt") == 0) {
            assert(r == SB_FPGA_LINK_BAD_CRC);
        } else if (r != SB_FPGA_LINK_OK) {
            fprintf(stderr, "record %u (%s): result %d\n", records, kind, (int)r);
            assert(0);
        }
        if (link.expected != exp_after || link.synced != (synced_after != 0)) {
            fprintf(stderr, "record %u (%s): expected %08x synced %d, testbench has %08x %u\n",
                    records, kind, (unsigned)link.expected, link.synced, exp_after, synced_after);
            assert(0);
        }
        tb_total_gap = gap_after;
    }
    fclose(fp);

    assert(records >= 50 && compared >= 40);
    // Every missing value is one the FPGA reported dropped, and the parser
    // counts exactly the gaps the testbench counted.
    assert(link.stats.counter_missing == tb_total_gap);
    assert(link.stats.unexplained == 0);
    assert(link.stats.counter_missing > 0 && link.stats.fpga_dropped == tb_total_gap);
    printf("replay: %u transfers, %u control blocks byte-identical, %u samples, %u dropped by the FPGA and accounted for\n",
           records, compared, (unsigned)link.stats.samples_new, (unsigned)link.stats.fpga_dropped);
}

int main(int argc, char **argv)
{
    test_crc_check_value();
    test_ctrl_layout();
    test_bad_frames_leave_state_alone();
    test_resend_overlap_is_skipped();
    test_ack_rejected_resyncs();
    test_offset_wrap();
    test_counter_accounting();
    test_full_flag();
    test_replay(argc > 1 ? argv[1] : "vectors/fpga_frames.txt");
    printf("PASS: FPGA link CRC, control block, bad-frame rejection, resend overlap, resync, wrap, counter accounting, RTL vector replay\n");
    return 0;
}
