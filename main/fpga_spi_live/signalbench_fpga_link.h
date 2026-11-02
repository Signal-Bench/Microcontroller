#pragma once

// Framed, acknowledged FPGA -> MCU link, version 2 (V5).
//
// Canonical spec: notes/V5_FPGA_SPEC.md section 4 (link v2), built on nm's
// spi_frame_stream (fpga-code spi_frame_stream/README.md). Same SPI mode 0,
// CRC-16/CCITT-FALSE, little-endian fields and ack/resend rules as v1; v2 adds
// one register operation per transfer and the FPGA capture status in every
// frame.
//
// Every SPI read is one frame. The MCU opens each read with a control block
// on MOSI that acknowledges everything it has received so far and may carry
// one register write or read; the FPGA only frees acknowledged samples, so a
// corrupted, short or missed read is resent rather than lost. Pure C, no
// ESP-IDF dependency (host-tested by tests/test_fpga_link.c).
//
// MOSI control block (15 bytes, then 0x00 to the end of the transfer):
//   0      0x5D
//   1-4    ack u32 LE: offset of the next sample the MCU needs
//   5-6    read_len u16 LE
//   7      flags: bit0 ACK_VALID, bit1 REG_WRITE, bit2 REG_READ
//   8      register address
//   9-12   register value u32 LE (writes; 0 for reads)
//   13-14  CRC-16 over bytes 0-12, big-endian (as v1)
//
// MISO frame:
//   0-2    A5 5A 02
//   3-15   0x00
//   16-19  start u32 LE
//   20-21  count u16 LE
//   22-25  dropped u32 LE (records dropped since FPGA reset)
//   26     link status: ACK_APPLIED, CTRL_BAD, ACK_REJECTED, DROPPED, REG_OK, REG_BAD_ADDR
//   27     capture status (FPGA STATUS register low byte)
//   28     register address echoed
//   29-32  register value u32 LE (value read, or value now in the register after a write)
//   33...  count x u16 samples, little-endian
//   ...    CRC-16 over everything before it, big-endian, then 0xFF fill

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SB_FPGA_LINK_VERSION        0x02u
#define SB_FPGA_LINK_CTRL_MAGIC     0x5Du
#define SB_FPGA_LINK_CTRL_LEN       15u
#define SB_FPGA_LINK_HDR_LEN        33u     // bytes before the first sample
#define SB_FPGA_LINK_OVERHEAD       35u     // header + CRC
#define SB_FPGA_LINK_MAX_READ       4096u

#define SB_FPGA_LINK_FLAG_ACK_VALID 0x01u
#define SB_FPGA_LINK_FLAG_REG_WRITE 0x02u
#define SB_FPGA_LINK_FLAG_REG_READ  0x04u

#define SB_FPGA_LINK_ST_ACK_APPLIED  0x01u  // the FPGA freed what we acked
#define SB_FPGA_LINK_ST_CTRL_BAD     0x02u  // our control block arrived corrupt (nothing applied)
#define SB_FPGA_LINK_ST_ACK_REJECTED 0x04u  // our ack was outside what it sent (restart / reboot)
#define SB_FPGA_LINK_ST_DROPPED      0x08u  // buffer-full drops since the previous frame
#define SB_FPGA_LINK_ST_REG_OK       0x10u  // the register operation was applied
#define SB_FPGA_LINK_ST_REG_BAD_ADDR 0x20u  // no such register (or not writable)

typedef enum {
    SB_FPGA_REGOP_NONE = 0,
    SB_FPGA_REGOP_WRITE,
    SB_FPGA_REGOP_READ,
} sb_fpga_regop_kind_t;

// One register operation for a control block.
typedef struct {
    uint8_t kind;            // sb_fpga_regop_kind_t
    uint8_t addr;
    uint32_t value;          // writes only
} sb_fpga_regop_t;

typedef enum {
    SB_FPGA_LINK_OK = 0,
    SB_FPGA_LINK_BAD_SYNC,   // no A5 5A 02 at the start: wiring, FPGA image, or not running
    SB_FPGA_LINK_BAD_LEN,    // declared count does not fit the read
    SB_FPGA_LINK_BAD_CRC,    // bit errors on MISO
} sb_fpga_link_result_t;

typedef struct {
    uint32_t start;          // stream offset of the frame's first sample
    uint16_t count;          // samples in the frame
    uint32_t dropped;        // FPGA's cumulative buffer-full drop count
    uint8_t status;          // byte 26, link status
    uint8_t cap_status;      // byte 27, capture status (STATUS low byte)
    uint8_t reg_addr;        // byte 28
    uint32_t reg_value;      // bytes 29-32
    const uint8_t *payload;  // first sample not received before, inside the rx buffer
    size_t payload_len;      // bytes of new samples (2 per sample, little-endian)
    bool full;               // frame filled the read: more data is probably waiting
    bool resynced;           // the stream position was taken from `start` (not synced / ACK_REJECTED)
    bool jumped;             // ... and it differs from where we were: drop any partial record
    bool lost;               // an unexpected discontinuity (counted in stats.resyncs): data may be lost
} sb_fpga_link_frame_t;

typedef struct {
    uint32_t frames_ok;
    uint32_t bad_sync;
    uint32_t bad_len;
    uint32_t bad_crc;
    uint32_t samples_new;
    uint32_t samples_dup;     // resent samples we already had, skipped
    uint32_t ctrl_bad;        // FPGA reported our control block corrupt
    uint32_t ack_rejected;    // unexpected ACK_REJECTED (expected ones are not counted)
    uint32_t resyncs;         // unexpected discontinuities
    uint32_t fpga_dropped;    // latest cumulative value from the FPGA
} sb_fpga_link_stats_t;

typedef struct {
    bool synced;
    bool has_position;        // `expected` is meaningful (we received a frame before)
    bool reject_expected;     // one-shot: an ACK_REJECTED in the next good frame is a planned restart
    uint32_t expected;        // next sample offset needed; sent as the ack
    uint32_t prev_expected;   // `expected` before the last processed frame
    sb_fpga_link_stats_t stats;
} sb_fpga_link_t;

// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF): "123456789" -> 0x29B1.
uint16_t sb_fpga_link_crc16(const uint8_t *data, size_t len);

void sb_fpga_link_init(sb_fpga_link_t *link);

// Forget the stream position, as after an MCU restart, but keep statistics.
// The next frame resynchronises at the FPGA's oldest unacknowledged sample.
void sb_fpga_link_unsync(sb_fpga_link_t *link);

// Restart handling (FPGA spec section 5, "Why offset 0 is safe"): forget the
// payload of the frame just processed (its samples are not acknowledged, so
// the FPGA resends them if it did not restart) and resynchronise from the next
// frame. If that frame starts where we were, nothing was lost or restarted and
// any partial record continues (frame.jumped = false); if the FPGA restarted,
// its offset went back to 0 and frame.jumped = true. Never counted as an error.
void sb_fpga_link_rewind_unsync(sb_fpga_link_t *link);

// The next transfer may hit a restart we did not see confirmed (its frame was
// lost): an ACK_REJECTED in the next good frame is then not counted as an error.
void sb_fpga_link_expect_reject(sb_fpga_link_t *link);

// Fill tx[0..read_len) with the control block for the next read, zero-padded.
// op may be NULL (no register operation).
void sb_fpga_link_build_ctrl(const sb_fpga_link_t *link, const sb_fpga_regop_t *op,
                             uint8_t *tx, size_t read_len);

// Check and apply one received read. On anything but SB_FPGA_LINK_OK the
// link state is unchanged and *frame is not filled in: the next read
// re-acknowledges the same point and the FPGA resends.
sb_fpga_link_result_t sb_fpga_link_process(sb_fpga_link_t *link, const uint8_t *rx, size_t read_len,
                                           sb_fpga_link_frame_t *frame);
