#include "signalbench_fpga_ctl.h"

#include <string.h>

// Write order: PROTO_SEL first, then the protocol settings, then the trigger.
// All writes come before any CTRL command, so a capture never starts with
// half-applied settings.
const uint8_t sb_fctl_set_addr[SB_FCTL_NSET] = {
    SB_FREG_PROTO_SEL, SB_FREG_UART_BAUD, SB_FREG_UART_FORMAT, SB_FREG_UART_SRC, SB_FREG_CAN_BRP,
    SB_FREG_SPI_MODE, SB_FREG_SPI_RATE, SB_FREG_I2C_RATE, SB_FREG_TRIG, SB_FREG_TRIG_LEN,
};

enum { I_PROTO = 0, I_UBAUD, I_UFMT, I_USRC, I_CANBRP, I_SPIMODE, I_SPIRATE, I_I2CRATE, I_TRIG, I_TRIGLEN };

#define MISMATCH_RETRIES 3u

static int set_index(uint8_t addr)
{
    for (unsigned i = 0; i < SB_FCTL_NSET; i++) {
        if (sb_fctl_set_addr[i] == addr) {
            return (int)i;
        }
    }
    return -1;
}

void sb_fctl_init(sb_fctl_t *c)
{
    memset(c, 0, sizeof(*c));
    c->want[I_PROTO] = SB_FPROTO_NONE;
    c->want[I_UBAUD] = SB_FDEF_UART_BAUD;
    c->want[I_UFMT] = SB_FDEF_UART_FORMAT;
    c->want[I_USRC] = SB_USRC_RS232;
    c->want[I_CANBRP] = SB_FDEF_CAN_BRP;
    memcpy(c->fpga, c->want, sizeof(c->fpga));
    c->stream_enabled = true;
}

// ---------------------------------------------------------------------------
// Queries and pure helpers
// ---------------------------------------------------------------------------

uint8_t sb_fctl_proto(const sb_fctl_t *c)
{
    return (uint8_t)c->want[I_PROTO];
}

bool sb_fctl_stream_enabled(const sb_fctl_t *c)
{
    return c->stream_enabled;
}

uint32_t sb_fctl_want(const sb_fctl_t *c, uint8_t addr)
{
    const int i = set_index(addr);
    return (i < 0) ? 0u : c->want[i];
}

static bool proto_valid(uint32_t p)
{
    return p <= SB_BUS_UART;
}

static unsigned uart_frame_bits(uint32_t fmt)
{
    const unsigned data = fmt & SB_UFMT_DATA_MASK;
    const unsigned parity = ((fmt & SB_UFMT_PARITY_MASK) >> SB_UFMT_PARITY_SHIFT) ? 1u : 0u;
    const unsigned stop = (fmt & SB_UFMT_STOP2) ? 2u : 1u;
    return 1u + data + parity + stop;
}

// Saturated bus, full-size frames (spec A3). Per protocol: bits on BLE and on
// the link per unit of bus time, compared as integers.
bool sb_fctl_cutoff_ok(uint8_t proto, const uint32_t want[SB_FCTL_NSET])
{
    const uint64_t ble = SB_CUTOFF_BLE_BPS;
    const uint64_t lnk = SB_CUTOFF_LINK_BPS;

    switch (proto) {
    case SB_BUS_UART: {
        // Per byte: 8 B record on the link (64 bits), ~1.08 B on BLE (8.64 bits).
        const uint64_t lines = (want[I_USRC] == SB_USRC_RS485) ? 1u : 2u;
        const uint64_t baud = want[I_UBAUD];
        const uint64_t fb = uart_frame_bits(want[I_UFMT]);
        return (64u * lines * baud < lnk * fb) && (864u * lines * baud < ble * 100u * fb);
    }
    case SB_BUS_CAN: {
        // DLC-8 frame = 114 bits min; 29 B group on BLE, 20 B record on the link.
        const uint64_t rate = SB_FPGA_CORE_HZ / ((uint64_t)(want[I_CANBRP] + 1u) * 12u);
        return (232u * rate < ble * 114u) && (160u * rate < lnk * 114u);
    }
    case SB_BUS_I2C: {
        // 8-byte transaction = 83 SCL clocks; 26 B group on BLE, 20 B record on the link.
        const uint64_t f = want[I_I2CRATE];
        return f == 0u || ((208u * f < ble * 83u) && (160u * f < lnk * 83u));
    }
    case SB_BUS_SPI: {
        // 8-byte transfer = 64 SCK clocks; 29 B group on BLE, 24 B record on the link.
        const uint64_t f = want[I_SPIRATE];
        return f == 0u || ((232u * f < ble * 64u) && (192u * f < lnk * 64u));
    }
    default:
        return true;   // DIO is slow; none streams nothing
    }
}

bool sb_fctl_stream_allowed(const sb_fctl_t *c)
{
    return sb_fctl_cutoff_ok((uint8_t)c->want[I_PROTO], c->want);
}

uint8_t sb_fctl_mode(const sb_fctl_t *c)
{
    if (c->rec_phase != SB_FREC_NONE) {
        return SB_FMODE_RECORD;
    }
    if (c->stream_enabled && proto_valid(c->want[I_PROTO]) && sb_fctl_stream_allowed(c)) {
        return SB_FMODE_STREAM;
    }
    return SB_FMODE_STOPPED;
}

static uint32_t baud_max(uint32_t src)
{
    return (src == SB_USRC_RS232) ? SB_BAUD_MAX_RS232 : SB_BAUD_MAX_FPGA;
}

sb_ctl_status_t sb_fctl_validate_setting(const sb_fctl_t *c, uint8_t addr, uint32_t v)
{
    switch (addr) {
    case SB_FREG_UART_BAUD:
        return (v >= SB_BAUD_MIN && v <= baud_max(c->want[I_USRC])) ? SB_CTL_ST_OK : SB_CTL_ST_BAD_ARGUMENT;
    case SB_FREG_UART_FORMAT: {
        const uint32_t data = v & SB_UFMT_DATA_MASK;
        const uint32_t parity = (v & SB_UFMT_PARITY_MASK) >> SB_UFMT_PARITY_SHIFT;
        return ((v & ~0xFFu) == 0u && data >= 5u && data <= 9u && parity <= 4u) ? SB_CTL_ST_OK
                                                                                : SB_CTL_ST_BAD_ARGUMENT;
    }
    case SB_FREG_UART_SRC:
        // The current baud must fit the new interface (RS-232 <= 250 kbit/s).
        return (v <= SB_USRC_TTL && c->want[I_UBAUD] <= baud_max(v)) ? SB_CTL_ST_OK : SB_CTL_ST_BAD_ARGUMENT;
    case SB_FREG_CAN_BRP:
        return (v >= 1u && v <= 255u) ? SB_CTL_ST_OK : SB_CTL_ST_BAD_ARGUMENT;
    case SB_FREG_SPI_MODE:
        return (v <= 0x0Fu) ? SB_CTL_ST_OK : SB_CTL_ST_BAD_ARGUMENT;
    case SB_FREG_SPI_RATE:
    case SB_FREG_I2C_RATE:
        return SB_CTL_ST_OK;   // Hz the user entered; 0 = not set
    default:
        return SB_CTL_ST_BAD_ARGUMENT;   // not a settings register (PROTO_SEL: 02, TRIG: 0A)
    }
}

sb_ctl_status_t sb_fctl_validate_trigger(const sb_fctl_t *c, uint8_t trig_len, uint32_t trig)
{
    const uint8_t len = trig_len & SB_TRIGLEN_LEN_MASK;

    if ((trig_len & ~(SB_TRIGLEN_LEN_MASK | SB_TRIGLEN_LINE)) != 0u || len > 4u) {
        return SB_CTL_ST_BAD_ARGUMENT;
    }
    switch (c->want[I_PROTO]) {
    case SB_BUS_CAN:
        if (len > 1u || (trig_len & SB_TRIGLEN_LINE) || (trig & 0x60000000u) ||
            (!(trig & SB_TRIG_CAN_IDE) && (trig & 0x1FFFFFFFu) > 0x7FFu)) {
            return SB_CTL_ST_BAD_ARGUMENT;
        }
        return SB_CTL_ST_OK;
    case SB_BUS_I2C:
        return (len <= 1u && !(trig_len & SB_TRIGLEN_LINE) && trig <= 0x7Fu) ? SB_CTL_ST_OK
                                                                            : SB_CTL_ST_BAD_ARGUMENT;
    case SB_BUS_DIO:
        return SB_CTL_ST_NOT_SUPPORTED;   // DIO triggers are app-side only
    default:
        return SB_CTL_ST_OK;              // SPI, UART (1-4 bytes) or not selected yet
    }
}

static bool settled(const sb_fctl_t *c, unsigned i)
{
    return ((c->known_mask >> i) & 1u) && c->fpga[i] == c->want[i];
}

static bool writes_pending(const sb_fctl_t *c)
{
    for (unsigned i = 0; i < SB_FCTL_NSET; i++) {
        if (((c->set_mask >> i) & 1u) && !settled(c, i)) {
            return true;
        }
    }
    return false;
}

bool sb_fctl_busy(const sb_fctl_t *c)
{
    return c->pending_stop || c->pending_download || c->inflight_valid || writes_pending(c) ||
           c->ctrl_settle != 0u;
}

// The FPGA lost what we wrote (glitch, reset): write everything again.
static void invalidate(sb_fctl_t *c)
{
    c->known_mask = 0u;
    c->stats.rewrites++;
}

// ---------------------------------------------------------------------------
// SPI task side
// ---------------------------------------------------------------------------

static void make_write(sb_fpga_regop_t *op, uint8_t addr, uint32_t value)
{
    op->kind = SB_FPGA_REGOP_WRITE;
    op->addr = addr;
    op->value = value;
}

static void make_read(sb_fpga_regop_t *op, uint8_t addr)
{
    op->kind = SB_FPGA_REGOP_READ;
    op->addr = addr;
    op->value = 0u;
}

// CTRL value the wanted mode needs now, or 0.
static uint8_t mode_ctrl(sb_fctl_t *c)
{
    const uint8_t s = c->state;

    switch (sb_fctl_mode(c)) {
    case SB_FMODE_STREAM:
        if (s == SB_FSTATE_IDLE) return SB_FCTRL_STREAM;
        if (s == SB_FSTATE_STREAMING) return 0u;
        return SB_FCTRL_STOP;   // leave record mode first (a waiting recording is discarded)
    case SB_FMODE_RECORD:
        if (c->rec_phase != SB_FREC_ARM) return 0u;
        if (s == SB_FSTATE_IDLE) return SB_FCTRL_ARM_RECORD;
        if (s == SB_FSTATE_ARMED || s == SB_FSTATE_RECORDING) {
            c->arm_fresh = false;   // already armed
            return 0u;
        }
        if (s == SB_FSTATE_STREAMING || c->arm_fresh) return SB_FCTRL_STOP;   // incl. an old recording
        return 0u;
    default:
        if (s == SB_FSTATE_STREAMING || s == SB_FSTATE_ARMED || s == SB_FSTATE_RECORDING) {
            return SB_FCTRL_STOP;
        }
        return 0u;   // IDLE, or a recording waiting / downloading
    }
}

void sb_fctl_next_op(sb_fctl_t *c, sb_fpga_regop_t *op)
{
    memset(op, 0, sizeof(*op));

    if (c->inflight_valid) {
        if (c->verify_ctrl) {
            return;   // no op: the next frame's state tells whether it took effect
        }
        *op = c->inflight;   // resend (outcome unknown, CTRL_BAD or no reply)
        if (op->kind == SB_FPGA_REGOP_WRITE) c->stats.writes++; else c->stats.reads++;
        return;
    }
    c->inflight_idle = false;
    c->inflight_cmd_read = false;

    if (c->pending_stop) {
        make_write(op, SB_FREG_CTRL, SB_FCTRL_STOP);
    } else if (c->pending_download && c->state_valid && c->state == SB_FSTATE_DONE) {
        make_write(op, SB_FREG_CTRL, SB_FCTRL_DOWNLOAD);
    } else {
        for (unsigned i = 0; i < SB_FCTL_NSET && op->kind == SB_FPGA_REGOP_NONE; i++) {
            if (((c->set_mask >> i) & 1u) && !settled(c, i)) {
                make_write(op, sb_fctl_set_addr[i], c->want[i]);
            }
        }
        if (op->kind == SB_FPGA_REGOP_NONE && c->state_valid && c->ctrl_settle == 0u) {
            const uint8_t ctrl = mode_ctrl(c);
            if (ctrl != 0u) {
                make_write(op, SB_FREG_CTRL, ctrl);
            }
        }
        if (op->kind == SB_FPGA_REGOP_NONE && c->cmd.kind == SB_FCMD_READ && !c->cmd.done &&
            c->cmd.rd_done < c->cmd.rd_n) {
            make_read(op, c->cmd.rd_addr[c->cmd.rd_done]);
            c->inflight_cmd_read = true;
        }
        if (op->kind == SB_FPGA_REGOP_NONE) {
            make_read(op, SB_FREG_STATUS);   // idle: watch the active protocol, clear RESTARTED
            c->inflight_idle = true;
        }
    }
    c->inflight = *op;
    c->inflight_valid = true;
    if (op->kind == SB_FPGA_REGOP_WRITE) c->stats.writes++; else c->stats.reads++;
}

static void cmd_fail(sb_fctl_t *c)
{
    if (c->cmd.kind != SB_FCMD_NONE && !c->cmd.done) {
        c->cmd.failed = true;
        c->cmd.done = true;
    }
}

static void cmd_ok(sb_fctl_t *c, uint8_t kind)
{
    if (c->cmd.kind == kind && !c->cmd.done) {
        c->cmd.done = true;
    }
}

static void ctrl_confirmed(sb_fctl_t *c, uint32_t value)
{
    c->ctrl_settle = 1u;
    switch (value) {
    case SB_FCTRL_STOP:
        c->pending_stop = false;
        c->streaming_seen = false;
        c->armed_seen = false;
        cmd_ok(c, SB_FCMD_STOP);
        break;
    case SB_FCTRL_DOWNLOAD:
        c->pending_download = false;
        c->rec_phase = SB_FREC_DOWNLOAD;
        cmd_ok(c, SB_FCMD_DOWNLOAD);
        break;
    case SB_FCTRL_ARM_RECORD:
        c->arm_fresh = false;
        break;
    default:
        break;
    }
}

// A CTRL write whose frame was lost: did it take effect? (pre -> after state)
static bool ctrl_effect_seen(uint32_t value, uint8_t pre, uint8_t after)
{
    switch (value) {
    case SB_FCTRL_STOP:
        if (pre == SB_FSTATE_DONE || pre == SB_FSTATE_DOWNLOADING) return after == SB_FSTATE_IDLE;
        return after == SB_FSTATE_IDLE || after == SB_FSTATE_DONE;
    case SB_FCTRL_STREAM:
        return after == SB_FSTATE_STREAMING;
    case SB_FCTRL_ARM_RECORD:
        return after == SB_FSTATE_ARMED || after == SB_FSTATE_RECORDING || after == SB_FSTATE_DONE;
    case SB_FCTRL_DOWNLOAD:
        return after == SB_FSTATE_DOWNLOADING || after == SB_FSTATE_IDLE;
    default:
        return true;
    }
}

static void on_status_read(sb_fctl_t *c, uint32_t v)
{
    c->status_reg = v;
    c->status_reg_valid = true;
    // Wrong active protocol (e.g. the FPGA lost its settings): rewrite.
    const uint32_t active = (v >> 8) & 0xFFu;
    if (((c->set_mask >> I_PROTO) & 1u) && settled(c, I_PROTO) && active != c->want[I_PROTO]) {
        invalidate(c);
    }
}

static uint32_t on_reply(sb_fctl_t *c, const sb_fpga_link_frame_t *f)
{
    const sb_fpga_regop_t *op = &c->inflight;
    uint32_t ev = 0u;

    if (c->verify_ctrl) {
        c->verify_ctrl = false;
        if (ctrl_effect_seen(op->value, c->ctrl_pre_state, c->state)) {
            ctrl_confirmed(c, op->value);
            c->ctrl_settle = 0u;   // this frame already shows the new state
            c->inflight_valid = false;
        }
        return 0u;   // else: inflight stays valid and is resent
    }
    if (f->status & SB_FPGA_LINK_ST_CTRL_BAD) {
        if (c->inflight_idle) c->inflight_valid = false;
        return 0u;   // nothing applied: resend
    }
    if ((f->status & SB_FPGA_LINK_ST_REG_BAD_ADDR) && f->reg_addr == op->addr) {
        c->stats.bad_addr++;
        c->inflight_valid = false;
        if (op->kind == SB_FPGA_REGOP_WRITE) {
            const int i = set_index(op->addr);
            if (i >= 0) {
                // The FPGA has no such register: stop writing it until the app sets it again.
                c->set_mask &= (uint16_t)~(1u << i);
            } else if (op->addr == SB_FREG_CTRL) {
                c->pending_stop = false;
                c->pending_download = false;
            }
            cmd_fail(c);
        } else if (c->inflight_cmd_read) {
            cmd_fail(c);
        }
        return 0u;
    }
    if (!(f->status & SB_FPGA_LINK_ST_REG_OK) || f->reg_addr != op->addr) {
        if (c->inflight_idle) c->inflight_valid = false;
        return 0u;   // no reply to our op: resend
    }

    c->inflight_valid = false;
    if (op->kind == SB_FPGA_REGOP_READ) {
        if (op->addr == SB_FREG_STATUS) {
            on_status_read(c, f->reg_value);
        }
        if (c->inflight_cmd_read && c->cmd.kind == SB_FCMD_READ && c->cmd.rd_done < c->cmd.rd_n) {
            c->cmd.rd_val[c->cmd.rd_done++] = f->reg_value;
        }
        return 0u;
    }

    // CTRL does not reset the stream offset (FPGA spec section 5).
    if (op->addr == SB_FREG_CTRL) {
        ctrl_confirmed(c, op->value);
        return ev;
    }
    const int i = set_index(op->addr);
    if (i < 0) {
        return ev;
    }
    const uint32_t prev = c->fpga[i];
    const bool changing = (f->reg_value != prev);
    c->fpga[i] = f->reg_value;
    c->known_mask |= (uint16_t)(1u << i);
    // Resync once, on the REG_OK of a write that changed the register (lead
    // decision 3), including a read-back the FPGA clamped. A same-value retry
    // is not a restart; a lost confirm arrives as ACK_REJECTED.
    if (changing) {
        ev |= SB_FCTL_EV_UNSYNC;
        // Changed setting while a recording waits or downloads: the FPGA goes
        // IDLE and drops it. Stay idle; the app re-arms (M6, F1). arm_fresh
        // means ARM was asked for and not written yet, so a settings write
        // while still IDLE must not cancel the arm.
        if (c->state == SB_FSTATE_IDLE && !c->arm_fresh &&
            (c->rec_phase == SB_FREC_ARM || c->rec_phase == SB_FREC_DONE ||
             c->rec_phase == SB_FREC_DOWNLOAD)) {
            c->rec_phase = SB_FREC_NONE;
            c->armed_seen = false;
            c->pending_download = false;
        }
    }
    if (f->reg_value == op->value) {
        c->stats.confirmed++;
        c->mism[i] = 0u;
    } else {
        c->stats.mismatches++;
        if (++c->mism[i] >= MISMATCH_RETRIES) {
            // The FPGA keeps a different value: take it, and fail the command.
            c->mism[i] = 0u;
            c->want[i] = f->reg_value;
            if (c->cmd.kind == SB_FCMD_REGS && ((c->cmd.regs >> i) & 1u)) {
                cmd_fail(c);
            }
        }
    }
    return ev;
}

static void track_state(sb_fctl_t *c)
{
    const uint8_t s = c->state;
    const uint8_t mode = sb_fctl_mode(c);

    if (c->ctrl_settle != 0u) {
        return;
    }
    if (mode == SB_FMODE_STREAM) {
        if (s == SB_FSTATE_STREAMING) {
            c->streaming_seen = true;
        } else if (s == SB_FSTATE_IDLE && c->streaming_seen) {
            // Streaming stopped without our STOP: the FPGA lost its state.
            c->streaming_seen = false;
            invalidate(c);
        }
        return;
    }
    switch (c->rec_phase) {
    case SB_FREC_ARM:
        if (s == SB_FSTATE_ARMED || s == SB_FSTATE_RECORDING) {
            c->armed_seen = true;
        } else if (s == SB_FSTATE_DONE && !c->arm_fresh) {
            c->rec_phase = SB_FREC_DONE;
        } else if (s == SB_FSTATE_IDLE && c->armed_seen) {
            c->armed_seen = false;   // glitch: rewrite and re-arm
            invalidate(c);
        }
        break;
    case SB_FREC_DONE:
        if (s == SB_FSTATE_IDLE) {
            c->rec_phase = SB_FREC_NONE;   // discarded by a settings change (or lost)
        }
        break;
    case SB_FREC_DOWNLOAD:
        if (s == SB_FSTATE_IDLE) {
            c->rec_phase = SB_FREC_NONE;   // everything acked: download finished
            c->stats.downloads_done++;
        } else if (s == SB_FSTATE_DONE && !c->pending_download) {
            c->pending_download = true;    // DOWNLOAD did not take: write it again
        }
        break;
    default:
        break;
    }
}

static void cmd_eval(sb_fctl_t *c)
{
    if (c->cmd.kind == SB_FCMD_NONE || c->cmd.done) {
        return;
    }
    const bool fresh = c->frames > c->cmd.start_frame;
    switch (c->cmd.kind) {
    case SB_FCMD_REGS: {
        bool all = true;
        for (unsigned i = 0; i < SB_FCTL_NSET; i++) {
            if (((c->cmd.regs >> i) & 1u) && !settled(c, i)) all = false;
        }
        if (all) c->cmd.done = true;
        break;
    }
    case SB_FCMD_STREAM_ON:
        if (sb_fctl_mode(c) != SB_FMODE_STREAM) {
            c->cmd.done = true;   // nothing to stream yet (no protocol): setting remembered
        } else if (fresh && !sb_fctl_busy(c) && c->state == SB_FSTATE_STREAMING) {
            c->cmd.done = true;
        }
        break;
    case SB_FCMD_ARM:
        if (c->rec_phase == SB_FREC_NONE) {
            cmd_fail(c);   // cancelled by a protocol change
        } else if (fresh && !sb_fctl_busy(c) && !c->arm_fresh &&
                   (c->state == SB_FSTATE_ARMED || c->state == SB_FSTATE_RECORDING ||
                    c->state == SB_FSTATE_DONE)) {
            c->cmd.done = true;
        }
        break;
    case SB_FCMD_READ:
        if (c->cmd.rd_done >= c->cmd.rd_n) c->cmd.done = true;
        break;
    default:
        break;   // STOP / DOWNLOAD complete when their CTRL write is confirmed
    }
}

uint32_t sb_fctl_on_frame(sb_fctl_t *c, const sb_fpga_link_frame_t *f)
{
    uint32_t ev = 0u;
    const bool restarted = (f->cap_status & SB_FSTATUS_RESTARTED) != 0u;

    c->frames++;
    if (c->ctrl_settle != 0u) {
        c->ctrl_settle--;
    }
    c->cap_status = f->cap_status;
    c->state = f->cap_status & SB_FSTATUS_STATE_MASK;
    c->state_valid = true;

    // RESTARTED stays set until a STATUS read. Resync once per restart:
    // the REG_OK of our changing write, or ACK_REJECTED if that frame was
    // lost. Later frames that still show RESTARTED are not another resync.
    if (restarted && !c->restarted_prev) {
        c->stats.restarts++;
    }
    c->restarted_prev = restarted;
    // A lost confirm: we asked the link to expect ACK_REJECTED. That frame's
    // samples are dropped (f->lost stays clear) and the next frame is the new
    // stream. An unexpected reject (reboot, f->lost) is already taken by the
    // link as expected = start, and its payload is real data.
    if ((f->status & SB_FPGA_LINK_ST_ACK_REJECTED) != 0u && !f->lost) {
        ev |= SB_FCTL_EV_UNSYNC;
    }

    if (c->inflight_valid) {
        ev |= on_reply(c, f);
    }
    track_state(c);
    cmd_eval(c);
    return ev;
}

uint32_t sb_fctl_on_bad_frame(sb_fctl_t *c)
{
    if (!c->inflight_valid) {
        return 0u;
    }
    if (c->inflight.kind == SB_FPGA_REGOP_READ) {
        if (c->inflight_idle) c->inflight_valid = false;   // just poll again later
        return 0u;
    }
    // A write may or may not have been applied (and may have restarted the
    // capture). If it restarted, our next ack is beyond what the FPGA sent and
    // it answers ACK_REJECTED: expected, not an error (FPGA spec section 5).
    if (c->inflight.addr == SB_FREG_CTRL && c->state_valid) {
        c->verify_ctrl = true;   // repeating some commands is not harmless (STOP in DONE)
        c->ctrl_pre_state = c->state;
    }
    return SB_FCTL_EV_EXPECT_REJECT;
}

// ---------------------------------------------------------------------------
// Command side
// ---------------------------------------------------------------------------

static void cmd_start(sb_fctl_t *c, uint8_t kind, uint8_t op)
{
    memset(&c->cmd, 0, sizeof(c->cmd));
    c->cmd.kind = kind;
    c->cmd.op = op;
    c->cmd.start_frame = c->frames;
}

static void want_set(sb_fctl_t *c, unsigned i, uint32_t v)
{
    c->want[i] = v;
    c->set_mask |= (uint16_t)(1u << i);
    c->mism[i] = 0u;
    c->cmd.regs |= (uint16_t)(1u << i);
}

static sb_ctl_status_t begin_read(sb_fctl_t *c, uint8_t op, const uint8_t *addrs, uint8_t n)
{
    cmd_start(c, SB_FCMD_READ, op);
    memcpy(c->cmd.rd_addr, addrs, n);
    c->cmd.rd_n = n;
    return SB_CTL_ST_OK;
}

static void begin_stop(sb_fctl_t *c, uint8_t op)
{
    cmd_start(c, SB_FCMD_STOP, op);
    c->stream_enabled = false;
    c->rec_phase = SB_FREC_NONE;
    c->arm_fresh = false;
    c->pending_download = false;
    c->pending_stop = true;
}

static bool readable(uint8_t addr)
{
    return addr == SB_FREG_ID || addr == SB_FREG_VERSION || (addr >= SB_FREG_STATUS && addr <= SB_FREG_REC_BYTES) ||
           (set_index(addr) >= 0);
}

sb_ctl_status_t sb_fctl_cmd_begin(sb_fctl_t *c, const sb_ctl_cmd_t *cmd)
{
    sb_ctl_status_t st;

    if (c == NULL || cmd == NULL) {
        return SB_CTL_ST_FAILED;
    }
    switch (cmd->opcode) {
    case SB_CTL_OP_SET_MODE: {
        const uint8_t p = cmd->transport;
        if (!proto_valid(p) && p != SB_FPROTO_NONE) {
            return SB_CTL_ST_BAD_ARGUMENT;
        }
        cmd_start(c, SB_FCMD_REGS, cmd->opcode);
        want_set(c, I_PROTO, p);
        if (c->rec_phase == SB_FREC_ARM && (p == SB_BUS_DIO || p == SB_FPROTO_NONE)) {
            c->rec_phase = SB_FREC_NONE;   // no FPGA recording for DIO / no protocol
        }
        break;
    }
    case SB_CTL_OP_STREAM_ENABLE:
        if (cmd->enable) {
            if (!sb_fctl_stream_allowed(c)) {
                return SB_CTL_ST_BAD_ARGUMENT;   // over the streaming cutoff: record only
            }
            cmd_start(c, SB_FCMD_STREAM_ON, cmd->opcode);
            c->stream_enabled = true;
            c->rec_phase = SB_FREC_NONE;
            c->arm_fresh = false;
            c->pending_download = false;
        } else {
            begin_stop(c, cmd->opcode);   // 03 00 writes CTRL = STOP, like 0C
        }
        break;
    case SB_CTL_OP_STOP:
        begin_stop(c, cmd->opcode);
        break;
    case SB_CTL_OP_SET_BAUD:
        st = sb_fctl_validate_setting(c, SB_FREG_UART_BAUD, cmd->baud);
        if (st != SB_CTL_ST_OK) return st;
        cmd_start(c, SB_FCMD_REGS, cmd->opcode);
        want_set(c, I_UBAUD, cmd->baud);
        break;
    case SB_CTL_OP_GET_BAUD: {
        const uint8_t a = SB_FREG_UART_BAUD;
        return begin_read(c, cmd->opcode, &a, 1u);
    }
    case SB_CTL_OP_SET_SETTING: {
        st = sb_fctl_validate_setting(c, cmd->setting, cmd->value);
        if (st != SB_CTL_ST_OK) return st;
        cmd_start(c, SB_FCMD_REGS, cmd->opcode);
        want_set(c, (unsigned)set_index(cmd->setting), cmd->value);
        break;
    }
    case SB_CTL_OP_GET_SETTING:
        if (!readable(cmd->setting)) return SB_CTL_ST_BAD_ARGUMENT;
        return begin_read(c, cmd->opcode, &cmd->setting, 1u);
    case SB_CTL_OP_SET_TRIGGER:
        st = sb_fctl_validate_trigger(c, cmd->trig_len, cmd->trig);
        if (st != SB_CTL_ST_OK) return st;
        cmd_start(c, SB_FCMD_REGS, cmd->opcode);
        want_set(c, I_TRIG, cmd->trig);
        want_set(c, I_TRIGLEN, cmd->trig_len);
        break;
    case SB_CTL_OP_ARM_RECORD:
        if (!proto_valid(c->want[I_PROTO])) return SB_CTL_ST_BAD_ARGUMENT;   // no protocol selected
        if (c->want[I_PROTO] == SB_BUS_DIO) return SB_CTL_ST_NOT_SUPPORTED;  // DIO streams only
        cmd_start(c, SB_FCMD_ARM, cmd->opcode);
        c->stream_enabled = false;
        c->rec_phase = SB_FREC_ARM;
        c->arm_fresh = true;
        c->armed_seen = false;
        c->pending_download = false;
        break;
    case SB_CTL_OP_GET_CAPTURE_STATUS: {
        const uint8_t a[3] = {SB_FREG_STATUS, SB_FREG_REC_BYTES, SB_FREG_ERR_CNT};
        return begin_read(c, cmd->opcode, a, 3u);
    }
    case SB_CTL_OP_DOWNLOAD:
        if (!c->state_valid) return SB_CTL_ST_FAILED;
        if (c->state == SB_FSTATE_ARMED || c->state == SB_FSTATE_RECORDING ||
            c->state == SB_FSTATE_DOWNLOADING) {
            return SB_CTL_ST_BUSY;     // still recording (or already downloading)
        }
        if (c->state != SB_FSTATE_DONE) return SB_CTL_ST_FAILED;   // no recording waiting
        cmd_start(c, SB_FCMD_DOWNLOAD, cmd->opcode);
        c->stream_enabled = false;
        c->pending_download = true;
        break;
    default:
        return SB_CTL_ST_NOT_SUPPORTED;
    }
    cmd_eval(c);
    return SB_CTL_ST_OK;
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

int sb_fctl_cmd_finish(sb_fctl_t *c, uint8_t *data, size_t *data_len)
{
    if (data_len != NULL) {
        *data_len = 0u;
    }
    if (c->cmd.kind == SB_FCMD_NONE) {
        return SB_CTL_ST_FAILED;
    }
    if (!c->cmd.done) {
        return SB_FCTL_PENDING;
    }
    const int st = c->cmd.failed ? SB_CTL_ST_FAILED : SB_CTL_ST_OK;
    if (st == SB_CTL_ST_OK && c->cmd.kind == SB_FCMD_READ && data != NULL && data_len != NULL) {
        for (unsigned i = 0; i < c->cmd.rd_n; i++) {
            put_le32(&data[4u * i], c->cmd.rd_val[i]);
        }
        *data_len = 4u * (size_t)c->cmd.rd_n;
    }
    c->cmd.kind = SB_FCMD_NONE;
    return st;
}

void sb_fctl_cmd_cancel(sb_fctl_t *c)
{
    c->cmd.kind = SB_FCMD_NONE;
}
