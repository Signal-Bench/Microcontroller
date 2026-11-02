// Replay v5-vectors/fpga/*.txt (X lines) through the firmware link and TLV
// encoder, and write v5-vectors/mcu/*.txt. Each FPGA file is one power-up
// simulation. Usage: replay_fpga_vectors <fpga_dir> <mcu_dir>
#include <ctype.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "signalbench_fpga_link.h"
#include "signalbench_fpga_ctl.h"
#include "signalbench_link_records.h"
#include "../signalbench_wire_format.h"

#define QCAP 64u

static int hex_nibble(int c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static int parse_hex(const char *s, uint8_t *out, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        int hi = hex_nibble(s[0]);
        int lo = hex_nibble(s[1]);
        if (hi < 0 || lo < 0) return -1;
        out[i] = (uint8_t)((hi << 4) | lo);
        s += 2;
    }
    return s[0] == '\0' ? 0 : -1;
}

static void hex_line(FILE *out, const uint8_t *b, size_t n)
{
    fputs("D ", out);
    for (size_t i = 0; i < n; i++) fprintf(out, "%02X", b[i]);
    fputc('\n', out);
}

static uint8_t live_errors(const sb_fpga_link_t *link, uint8_t cap)
{
    uint8_t fe = 0;
    const sb_fpga_link_stats_t *ls = &link->stats;
    if (ls->bad_sync || ls->bad_len || ls->bad_crc) fe |= SB_FPGA_ERROR_LINK_FRAME;
    if (ls->ctrl_bad || ls->ack_rejected) fe |= SB_FPGA_ERROR_CONTROL;
    if (ls->fpga_dropped) fe |= SB_FPGA_ERROR_DROPPED;
    if (ls->resyncs) fe |= SB_FPGA_ERROR_LINK_OTHER;
    if (cap & SB_FSTATUS_RATE_ERR) fe |= SB_FPGA_ERROR_RATE;
    if (cap & SB_FSTATUS_BUS_STUCK) fe |= SB_FPGA_ERROR_BUS_STUCK;
    if (cap & SB_FSTATUS_FRAME_ERR) fe |= SB_FPGA_ERROR_CAPTURE;
    if (cap & SB_FSTATUS_DROPPED) fe |= SB_FPGA_ERROR_DROPPED;
    return fe;
}

static void drain(FILE *out, sb_rec_t *q, size_t *qn, uint32_t baud, uint8_t fe, int *nd)
{
    while (*qn > 0u) {
        uint8_t pkt[SB_WIRE_MAX_FRAME_LEN];
        size_t packed = 0;
        size_t len = sb_rec_encode_packet(pkt, sizeof(pkt), baud, q, *qn, 0, false, &packed);
        if (len == 0u || packed == 0u) {
            fprintf(stderr, "replay: packet encode failed with %zu records queued\n", *qn);
            exit(1);
        }
        const sb_wire_status_t st = {
            .battery_pct = SB_WIRE_BATTERY_UNKNOWN, .fpga_errors = fe, .mcu_errors = 0};
        if (!sb_wire_prepare_notification(pkt, len, true, &st)) {
            fprintf(stderr, "replay: prepare_notification rejected a packet\n");
            exit(1);
        }
        hex_line(out, pkt, len);
        (*nd)++;
        memmove(q, q + packed, (*qn - packed) * sizeof(q[0]));
        *qn -= packed;
    }
}

static int replay_file(const char *path, const char *out_path)
{
    FILE *in = fopen(path, "r");
    FILE *out = fopen(out_path, "w");
    if (in == NULL || out == NULL) {
        fprintf(stderr, "replay: open %s -> %s failed\n", path, out_path);
        return 1;
    }
    const char *base = strrchr(path, '/');
    base = (base == NULL) ? path : base + 1;
    fprintf(out, "# Replayed from v5-vectors/fpga/%s through the MCU link parser and TLV encoder.\n", base);
    fprintf(out, "# Battery is FF: a link transfer does not carry the gauge.\n");

    sb_fpga_link_t link;
    sb_link_rec_parser_t parser;
    sb_rec_t q[QCAP];
    size_t qn = 0;
    uint32_t baud = 115200u;
    bool restarted_prev = false;
    int nd = 0;
    int bad = 0;
    char line[8192];

    sb_fpga_link_init(&link);
    sb_link_rec_parser_init(&parser);

    while (fgets(line, sizeof(line), in) != NULL) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') {
            if (line[0] == '#') fputs(line, out);
            continue;
        }
        if (line[0] != 'X' || line[1] != ' ') continue;
        char *sp = strchr(line, '\n');
        if (sp != NULL) *sp = '\0';
        unsigned len = 0;
        char mosi_hex[7000];
        char miso_hex[7000];
        if (sscanf(line + 2, "%u %6999s %6999s", &len, mosi_hex, miso_hex) != 3 ||
            len < SB_FPGA_LINK_OVERHEAD || len > 4096u) {
            fprintf(stderr, "replay: bad X line in %s\n", base);
            bad++;
            continue;
        }
        uint8_t *mosi = malloc(len);
        uint8_t *miso = malloc(len);
        if (mosi == NULL || miso == NULL ||
            parse_hex(mosi_hex, mosi, len) != 0 || parse_hex(miso_hex, miso, len) != 0) {
            fprintf(stderr, "replay: bad hex in %s (len %u)\n", base, len);
            free(mosi);
            free(miso);
            bad++;
            continue;
        }
        sb_fpga_link_frame_t frame;
        if (sb_fpga_link_process(&link, miso, len, &frame) != SB_FPGA_LINK_OK) {
            fprintf(stderr, "replay: %s frame rejected by the link parser\n", base);
            bad++;
            free(mosi);
            free(miso);
            continue;
        }
        if ((mosi[7] & SB_FPGA_LINK_FLAG_REG_WRITE) != 0u &&
            (frame.status & SB_FPGA_LINK_ST_REG_OK) != 0u && frame.reg_addr == mosi[8] &&
            mosi[8] == SB_FREG_UART_BAUD) {
            baud = (uint32_t)mosi[9] | ((uint32_t)mosi[10] << 8) | ((uint32_t)mosi[11] << 16) |
                   ((uint32_t)mosi[12] << 24);
        }
        const bool restarted = (frame.cap_status & SB_FSTATUS_RESTARTED) != 0u;
        if (restarted && !restarted_prev) {
            // Same rule as the engine: drop this frame and take the next start.
            sb_fpga_link_rewind_unsync(&link);
            sb_link_rec_parser_reset(&parser);
            qn = 0;
        } else if (frame.payload_len > 0u) {
            size_t used = sb_link_rec_feed(&parser, frame.payload, frame.payload_len, q, QCAP, &qn);
            if (used < frame.payload_len) {
                fprintf(stderr, "replay: %s record queue overflow\n", base);
                bad++;
            }
            drain(out, q, &qn, baud, live_errors(&link, frame.cap_status), &nd);
        }
        restarted_prev = restarted;
        free(mosi);
        free(miso);
    }
    fclose(in);
    fclose(out);
    printf("replay: %s -> %s (%d data packets, %d bad frames)\n", base, out_path, nd, bad);
    return bad == 0 ? 0 : 1;
}

int main(int argc, char **argv)
{
    if (argc != 3) {
        fprintf(stderr, "usage: %s <fpga_dir> <mcu_dir>\n", argv[0]);
        return 2;
    }
    DIR *d = opendir(argv[1]);
    if (d == NULL) {
        perror(argv[1]);
        return 1;
    }
    int rc = 0;
    int nfiles = 0;
    struct dirent *ent;
    while ((ent = readdir(d)) != NULL) {
        size_t n = strlen(ent->d_name);
        if (n < 5 || strcmp(ent->d_name + n - 4, ".txt") != 0) continue;
        char in_path[512];
        char out_path[512];
        snprintf(in_path, sizeof(in_path), "%s/%s", argv[1], ent->d_name);
        snprintf(out_path, sizeof(out_path), "%s/%s", argv[2], ent->d_name);
        rc |= replay_file(in_path, out_path);
        nfiles++;
    }
    closedir(d);
    if (nfiles == 0) {
        fprintf(stderr, "replay: no .txt files in %s\n", argv[1]);
        return 1;
    }
    return rc;
}
