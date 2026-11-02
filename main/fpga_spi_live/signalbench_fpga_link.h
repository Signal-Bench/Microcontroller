#pragma once

// Framed, acknowledged FPGA -> MCU link.
//
// Canonical spec: spi_frame_stream/README.md in the fpga-code repo. Keep the
// constants and rules here in step with it; the host test replays frames the
// FPGA testbench actually produced (tests/vectors/fpga_frames.txt).
//
// MISO frame header: A5 5A 01 | gen | probe_mode | 6 x 00 | start u32 LE | count u16 LE |
// dropped u32 LE | status | samples... | crc16 BE. Bytes 3-10 are not checked (bytes 3-4
// carry the protocol v3 config echo; 5-10 stay 00) and are covered by the CRC.
//
// Every SPI read is one frame. The MCU opens each read with a control block
// on MOSI that acknowledges everything it has received so far; the FPGA only
// frees acknowledged samples, so a corrupted, short or missed read is resent
// rather than lost. This module is pure C with no ESP-IDF dependency.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SB_FPGA_LINK_VERSION        0x01u
#define SB_FPGA_LINK_CTRL_MAGIC     0x5Cu
#define SB_FPGA_LINK_CTRL_LEN       10u
#define SB_FPGA_LINK_HDR_LEN        22u     // bytes before the first sample
#define SB_FPGA_LINK_OVERHEAD       24u     // header + CRC
#define SB_FPGA_LINK_ECHO_GEN_AT    3u
#define SB_FPGA_LINK_ECHO_MODE_AT   4u
#define SB_FPGA_LINK_MAX_READ       4096u   // FPGA MAX_FRAME_SAMPLES = (4096 - 24) / 2

#define SB_FPGA_LINK_FLAG_ACK_VALID 0x01u

#define SB_FPGA_LINK_ST_ACK_APPLIED  0x01u  // the FPGA freed what we acked
#define SB_FPGA_LINK_ST_CTRL_BAD     0x02u  // our control block arrived corrupt
#define SB_FPGA_LINK_ST_ACK_REJECTED 0x04u  // our ack was outside what it sent (FPGA restarted)
#define SB_FPGA_LINK_ST_DROPPED      0x08u  // buffer-full drops since the previous frame

typedef enum {
    SB_FPGA_LINK_OK = 0,
    SB_FPGA_LINK_BAD_SYNC,   // no A5 5A 01 at the start: wiring, FPGA image, or not running
    SB_FPGA_LINK_BAD_LEN,    // declared count does not fit the read
    SB_FPGA_LINK_BAD_CRC,    // bit errors on MISO
} sb_fpga_link_result_t;

typedef struct {
    uint32_t start;          // stream offset of the frame's first sample
    uint16_t count;          // samples in the frame
    uint32_t dropped;        // FPGA's cumulative buffer-full drop count
    uint8_t status;
    const uint8_t *payload;  // first sample not received before, inside the rx buffer
    size_t payload_len;      // bytes of new samples (2 per sample, little-endian)
    bool full;               // frame filled the read: more data is probably waiting
    // Protocol v3 config echo, MISO header bytes 3-4 (0x00 0x00 on pre-v3 gateware and
    // after an FPGA reset). Covered by the frame CRC; the parser never checks their value.
    uint8_t cfg_gen;         // byte 3: gen of the last config block the FPGA applied
    uint8_t cfg_probe_mode;  // byte 4: probe_mode it applied
} sb_fpga_link_frame_t;

typedef struct {
    uint32_t frames_ok;
    uint32_t bad_sync;
    uint32_t bad_len;
    uint32_t bad_crc;
    uint32_t samples_new;
    uint32_t samples_dup;     // resent samples we already had, skipped
    uint32_t ctrl_bad;        // FPGA reported our control block corrupt
    uint32_t ack_rejected;
    uint32_t resyncs;
    uint32_t fpga_dropped;    // latest cumulative value from the FPGA
    // Test-counter check (fake sensor only; see sb_fpga_link_init).
    uint32_t counter_gaps;    // discontinuities in the sample values
    uint32_t counter_missing; // values missing in total
    uint32_t unexplained;     // missing values the FPGA did NOT report dropped: must stay 0
} sb_fpga_link_stats_t;

typedef struct {
    bool synced;
    uint32_t expected;        // next sample offset needed; sent as the ack
    bool check_counter;
    bool counter_primed;
    uint16_t counter_next;
    uint32_t last_dropped;
    uint32_t drop_credit;     // reported drops not yet seen as gaps
    sb_fpga_link_stats_t stats;
} sb_fpga_link_t;

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF): "123456789" -> 0x29B1.
uint16_t sb_fpga_link_crc16(const uint8_t *data, size_t len);

// check_counter: the payload is the FPGA's test counter (spi_frame_stream's
// fake sensor), so verify every sample is the previous one plus one except
// where the FPGA reported drops. Disable for real data.
void sb_fpga_link_init(sb_fpga_link_t *link, bool check_counter);

// Forget the stream position, as after an MCU restart, but keep statistics.
// The next frame resynchronises at the FPGA's oldest unacknowledged sample.
void sb_fpga_link_unsync(sb_fpga_link_t *link);

// Fill tx[0..read_len) with the control block for the next read, zero-padded.
void sb_fpga_link_build_ctrl(const sb_fpga_link_t *link, uint8_t *tx, size_t read_len);

// Check and apply one received read. On anything but SB_FPGA_LINK_OK the
// link state is unchanged and *frame is not filled in: the next read
// re-acknowledges the same point and the FPGA resends.
sb_fpga_link_result_t sb_fpga_link_process(sb_fpga_link_t *link, const uint8_t *rx, size_t read_len,
                                           sb_fpga_link_frame_t *frame);

// Check one received read like sb_fpga_link_process() and fill *frame (config echo,
// status, payload view), but leave the link untouched: position, ack and statistics stay
// as they were, so the next control block acknowledges the same point and the FPGA
// resends every sample of this frame. Used for the config-echo read while the record
// stream is disabled: nothing is delivered and nothing is acked away.
sb_fpga_link_result_t sb_fpga_link_peek(const sb_fpga_link_t *link, const uint8_t *rx, size_t read_len,
                                        sb_fpga_link_frame_t *frame);
