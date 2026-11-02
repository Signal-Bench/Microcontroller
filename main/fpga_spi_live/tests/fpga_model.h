#pragma once

// Host model of the V5 FPGA side of link v2, written from notes/V5_FPGA_SPEC.md
// sections 4-6 (not from the MCU code): ring with ack/resend, register file,
// capture state machine, restart rule (offset back to 0), record mode with
// download. Used by the MCU host tests and by gen_v5_vectors.c until the FPGA
// testbench vectors (v5-vectors/fpga/) exist.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FM_RING 65536u
#define FM_REC_CAP 65536u              // record-mode memory, in u16 samples (128 KB)
#define FM_MAX_FRAME_SAMPLES 2036u

typedef struct {
    uint16_t ring[FM_RING];            // stream offsets [rd, wr), index = offset % FM_RING
    uint32_t rd, wr, sent_hi;
    uint32_t dropped;                  // records dropped since reset
    bool dropped_since_frame;
    uint16_t rec[FM_REC_CAP];          // recording (record mode)
    uint32_t rec_n;
    uint32_t regs[256];
    uint8_t state;
    bool restarted;
    uint8_t err_flags;                 // STATUS bits 4..7 (RATE_ERR, FRAME_ERR, DROPPED, BUS_STUCK)
    uint32_t clamp_mask[256];          // stored value = written value & mask (default all ones)
    bool no_reg[256];                  // pretend this register does not exist
    // fault injection (consumed per transfer)
    int corrupt_frames;                // flip a CRC byte of the next N frames
    int bad_sync_frames;               // break the sync of the next N frames
    // counters
    int transfers, restarts, ctrl_bad, ack_rejected, writes_applied;
    int last_ctrl;                     // last CTRL command applied
    uint8_t last_flags;                // flags byte of the last good control block
} fm_t;

void fm_init(fm_t *f);
// FPGA reset (power glitch): registers back to defaults, IDLE, ring empty, offset 0.
void fm_reset(fm_t *f);
// A decoder produced a record: into the ring (STREAMING), the recording
// (RECORDING; ARMED with TRIG_LEN 0 starts recording), else ignored.
// Returns false if it was dropped or ignored.
bool fm_push_record(fm_t *f, const uint8_t *rec, size_t len);
// The trigger matched while ARMED: start recording.
void fm_trigger(fm_t *f);
// Recording memory full / done.
void fm_record_done(fm_t *f);
// One SPI transfer: mosi[n] in, miso[n] out.
void fm_transfer(fm_t *f, const uint8_t *mosi, uint8_t *miso, size_t n);
uint8_t fm_status_low(const fm_t *f);
uint32_t fm_buffered(const fm_t *f);
