#include "fpga_model.h"

#include <string.h>

enum { R_ID = 0x00, R_VERSION = 0x01, R_CTRL = 0x02, R_STATUS = 0x03, R_PROTO = 0x04, R_ERR_CNT = 0x05,
       R_REC_BYTES = 0x06, R_UBAUD = 0x10, R_UFMT = 0x11, R_USRC = 0x14, R_BRP = 0x20, R_SPIMODE = 0x30,
       R_SPIRATE = 0x34, R_I2CRATE = 0x40, R_TRIG = 0x50, R_TRIGLEN = 0x51 };
enum { S_IDLE = 0, S_STREAMING, S_ARMED, S_RECORDING, S_DONE, S_DOWNLOADING };

static uint16_t crc16(const uint8_t *p, size_t n)
{
    uint16_t c = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; b++) {
            c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
        }
    }
    return c;
}

static uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static bool writable(uint8_t a)
{
    return a == R_CTRL || a == R_PROTO || a == R_UBAUD || a == R_UFMT || a == R_USRC || a == R_BRP ||
           a == R_SPIMODE || a == R_SPIRATE || a == R_I2CRATE || a == R_TRIG || a == R_TRIGLEN;
}

static bool readable(uint8_t a)
{
    return (writable(a) && a != R_CTRL) || a == R_ID || a == R_VERSION || a == R_STATUS || a == R_ERR_CNT ||
           a == R_REC_BYTES;
}

static void defaults(fm_t *f)
{
    memset(f->regs, 0, sizeof(f->regs));
    f->regs[R_ID] = 0x5B;
    f->regs[R_VERSION] = 0x05;
    f->regs[R_PROTO] = 0xFF;
    f->regs[R_UBAUD] = 115200;
    f->regs[R_UFMT] = 0x08;
    f->regs[R_BRP] = 3;
}

void fm_reset(fm_t *f)
{
    defaults(f);
    f->state = S_IDLE;
    f->rd = f->wr = f->sent_hi = 0;
    f->dropped = 0;
    f->rec_n = 0;
    f->restarted = false;
    f->err_flags = 0;
}

void fm_init(fm_t *f)
{
    memset(f, 0, sizeof(*f));
    for (int i = 0; i < 256; i++) f->clamp_mask[i] = 0xFFFFFFFFu;
    fm_reset(f);
}

uint32_t fm_buffered(const fm_t *f)
{
    return f->wr - f->rd;
}

uint8_t fm_status_low(const fm_t *f)
{
    return (uint8_t)(f->state | (f->restarted ? 0x08u : 0u) | f->err_flags);
}

static void flush_ring(fm_t *f, bool offset_zero)
{
    if (offset_zero) {
        f->rd = f->wr = f->sent_hi = 0;
    } else {
        f->rd = f->wr;
        f->sent_hi = f->wr;
    }
}

static bool ring_push(fm_t *f, const uint8_t *rec, size_t len)
{
    const uint32_t samples = (uint32_t)(len / 2u);
    if (f->wr - f->rd + samples > FM_RING) {
        f->dropped++;
        f->dropped_since_frame = true;
        return false;
    }
    for (uint32_t k = 0; k < samples; k++) {
        f->ring[(f->wr + k) % FM_RING] = (uint16_t)(rec[2u * k] | (rec[2u * k + 1u] << 8));
    }
    f->wr += samples;
    return true;
}

static void dio_snapshot(fm_t *f)
{
    if (f->regs[R_PROTO] == 2u) {
        const uint8_t r[8] = {0xD1, 0x05, 0x00, 0, 0, 0, 0, 0x1D};   // IDC1 + IDC3 high, timestamp 0
        (void)ring_push(f, r, sizeof(r));
    }
}

bool fm_push_record(fm_t *f, const uint8_t *rec, size_t len)
{
    if (f->state == S_STREAMING) {
        return ring_push(f, rec, len);
    }
    if (f->state == S_ARMED && (f->regs[R_TRIGLEN] & 7u) == 0u) {
        f->state = S_RECORDING;   // TRIG_LEN 0 = record now
    }
    if (f->state == S_RECORDING) {
        const uint32_t samples = (uint32_t)(len / 2u);
        if (f->rec_n + samples > FM_REC_CAP) {
            f->state = S_DONE;   // memory full
            return false;
        }
        for (uint32_t k = 0; k < samples; k++) {
            f->rec[f->rec_n++] = (uint16_t)(rec[2u * k] | (rec[2u * k + 1u] << 8));
        }
        f->regs[R_REC_BYTES] = f->rec_n * 2u;
        return true;
    }
    return false;
}

void fm_trigger(fm_t *f)
{
    if (f->state == S_ARMED) f->state = S_RECORDING;
}

void fm_record_done(fm_t *f)
{
    if (f->state == S_RECORDING || f->state == S_ARMED) f->state = S_DONE;
}

static void restart(fm_t *f)
{
    f->restarts++;
    f->restarted = true;
    f->err_flags &= (uint8_t)~0x10u;   // RATE_ERR cleared on restart
    flush_ring(f, true);
    switch (f->state) {
    case S_DONE:
    case S_DOWNLOADING:
        f->state = S_IDLE;   // recording discarded
        f->rec_n = 0;
        f->regs[R_REC_BYTES] = 0;
        break;
    case S_RECORDING:
    case S_ARMED:
        f->state = S_ARMED;  // re-arm
        f->rec_n = 0;
        f->regs[R_REC_BYTES] = 0;
        break;
    case S_STREAMING:
        dio_snapshot(f);
        break;
    default:
        break;
    }
}

static void ctrl(fm_t *f, uint32_t cmd)
{
    f->last_ctrl = (int)cmd;
    switch (cmd) {
    case 1:   // STREAM
        if (f->state == S_IDLE) {
            f->state = S_STREAMING;
            flush_ring(f, true);
            dio_snapshot(f);
        }
        break;
    case 2:   // ARM_RECORD
        if (f->state == S_IDLE) {
            f->state = S_ARMED;
            f->rec_n = 0;
            f->regs[R_REC_BYTES] = 0;
        }
        break;
    case 3:   // STOP
        if (f->state == S_STREAMING || f->state == S_ARMED) {
            f->state = S_IDLE;
            flush_ring(f, false);
        } else if (f->state == S_RECORDING) {
            f->state = S_DONE;
        } else if (f->state == S_DONE || f->state == S_DOWNLOADING) {
            f->state = S_IDLE;
            f->rec_n = 0;
            f->regs[R_REC_BYTES] = 0;
            flush_ring(f, false);
        }
        break;
    case 4:   // DOWNLOAD
        if (f->state == S_DONE) {
            f->state = S_DOWNLOADING;
            flush_ring(f, true);
            for (uint32_t k = 0; k < f->rec_n; k++) {
                f->ring[k % FM_RING] = f->rec[k];
            }
            f->wr = f->rec_n;
            f->rec_n = 0;
        }
        break;
    default:
        break;
    }
}

void fm_transfer(fm_t *f, const uint8_t *mosi, uint8_t *miso, size_t n)
{
    uint8_t ls = 0;
    uint8_t raddr = 0;
    uint32_t rval = 0;
    bool restarted_now = false;

    f->transfers++;
    memset(miso, 0xFF, n);
    const bool ok = n >= 15 && mosi[0] == 0x5D && crc16(mosi, 13) == (uint16_t)((mosi[13] << 8) | mosi[14]);
    if (!ok) {
        ls |= 0x02;
        f->ctrl_bad++;
    } else {
        const uint32_t ack = le32(&mosi[1]);
        const uint8_t flags = mosi[7];
        const uint8_t addr = mosi[8];
        const uint32_t val = le32(&mosi[9]);
        f->last_flags = flags;
        if (flags & 0x01) {
            if (ack >= f->rd && ack <= f->sent_hi) {
                f->rd = ack;
                ls |= 0x01;
            } else {
                ls |= 0x04;
                f->ack_rejected++;
            }
        }
        if (flags & 0x02) {   // write
            raddr = addr;
            if (!writable(addr) || f->no_reg[addr]) {
                ls |= 0x20;
            } else if (addr == R_CTRL) {
                ctrl(f, val);
                ls |= 0x10;
                rval = val;
                f->writes_applied++;
            } else {
                const uint32_t v = val & f->clamp_mask[addr];
                const bool capture = f->state == S_STREAMING || f->state == S_ARMED || f->state == S_RECORDING ||
                                     f->state == S_DONE || f->state == S_DOWNLOADING;
                const bool trig = addr == R_TRIG || addr == R_TRIGLEN;
                const bool changed = v != f->regs[addr];
                f->regs[addr] = v;
                if (changed && capture &&
                    (!trig || f->state == S_ARMED || f->state == S_RECORDING)) {
                    restart(f);
                    restarted_now = true;
                }
                ls |= 0x10;
                rval = v;
                f->writes_applied++;
            }
        } else if (flags & 0x04) {   // read
            raddr = addr;
            if (!readable(addr) || f->no_reg[addr]) {
                ls |= 0x20;
            } else if (addr == R_STATUS) {
                rval = fm_status_low(f) | ((f->regs[R_PROTO] & 0xFFu) << 8);
                ls |= 0x10;
                f->restarted = false;   // sticky until read
            } else {
                rval = f->regs[addr];
                ls |= 0x10;
            }
        }
    }

    uint32_t count = 0;
    if (ok && !restarted_now && f->state != S_DONE && f->state != S_ARMED) {
        count = f->wr - f->rd;
        const uint32_t room = (uint32_t)((n - 35u) / 2u);
        if (count > room) count = room;
        if (count > FM_MAX_FRAME_SAMPLES) count = FM_MAX_FRAME_SAMPLES;
    }
    if (f->dropped_since_frame) {
        ls |= 0x08;
        f->dropped_since_frame = false;
    }
    miso[0] = 0xA5;
    miso[1] = 0x5A;
    miso[2] = 0x02;
    memset(&miso[3], 0, 13);
    put32(&miso[16], f->rd);
    miso[20] = (uint8_t)count;
    miso[21] = (uint8_t)(count >> 8);
    put32(&miso[22], f->dropped);
    miso[26] = ls;
    miso[27] = (uint8_t)(fm_status_low(f) | (restarted_now ? 0x08u : 0u));
    miso[28] = raddr;
    put32(&miso[29], rval);
    for (uint32_t k = 0; k < count; k++) {
        const uint16_t s = f->ring[(f->rd + k) % FM_RING];
        miso[33 + 2 * k] = (uint8_t)s;
        miso[34 + 2 * k] = (uint8_t)(s >> 8);
    }
    const size_t crc_at = 33u + 2u * count;
    const uint16_t c = crc16(miso, crc_at);
    miso[crc_at] = (uint8_t)(c >> 8);
    miso[crc_at + 1] = (uint8_t)c;
    if (f->rd + count > f->sent_hi) f->sent_hi = f->rd + count;

    if (f->corrupt_frames > 0) {
        f->corrupt_frames--;
        miso[crc_at] ^= 0x01;
    }
    if (f->bad_sync_frames > 0) {
        f->bad_sync_frames--;
        miso[0] = 0x00;
    }
    // Download finished once everything was acknowledged.
    if (f->state == S_DOWNLOADING && f->rd == f->wr && (f->wr == 0 || (ls & 0x01))) {
        f->state = S_IDLE;
    }
}
