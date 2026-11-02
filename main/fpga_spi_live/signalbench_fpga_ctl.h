#pragma once

// FPGA register controller (V5): keeps the FPGA in line with what the app wants.
//
// Spec: notes/V5_MCU_APP_SPEC.md M2-M6, notes/V5_FPGA_SPEC.md sections 4-6.
//
// The MCU stores the app's wanted settings and capture mode here. Every link
// transfer can carry one register operation (link v2), and every frame
// carries the FPGA's capture state. Before each transfer the SPI task asks
// sb_fctl_next_op() what to put in the control block; after it, the frame
// goes to sb_fctl_on_frame() (or sb_fctl_on_bad_frame() if it failed its
// checks). The controller:
//   - writes each setting the app changed, and confirms it from the reply
//     (REG_OK + the value now in the register = the read-back, M2);
//   - drives CTRL so the FPGA state matches the wanted mode (stream / record /
//     stopped), and corrects it when a frame shows otherwise (e.g. IDLE after
//     a glitch: all app settings are rewritten, then the mode);
//   - reads STATUS when it has nothing else to do, which also catches a wrong
//     active protocol (STATUS bits 15:8) and clears the sticky RESTARTED bit;
//   - tells the caller when to resync the link after a restart (EV_UNSYNC).
//
// BLE commands start with sb_fctl_cmd_begin() (validation happens there; an
// error leaves everything unchanged) and finish when sb_fctl_cmd_finish()
// stops returning SB_FCTL_PENDING. The firmware calls both under one mutex
// from the control task; the SPI task holds the same mutex around next_op /
// on_frame. Pure C, no ESP-IDF dependency (host-tested by tests/test_fpga_ctl.c).

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "signalbench_fpga_link.h"
#include "../signalbench_ble_control_proto.h"
#include "../signalbench_stream_types.h"

// ---- FPGA registers (V5_FPGA_SPEC section 5) ----
#define SB_FREG_ID          0x00u
#define SB_FREG_VERSION     0x01u
#define SB_FREG_CTRL        0x02u
#define SB_FREG_STATUS      0x03u
#define SB_FREG_PROTO_SEL   0x04u
#define SB_FREG_ERR_CNT     0x05u
#define SB_FREG_REC_BYTES   0x06u
#define SB_FREG_UART_BAUD   0x10u
#define SB_FREG_UART_FORMAT 0x11u
#define SB_FREG_UART_SRC    0x14u
#define SB_FREG_CAN_BRP     0x20u
#define SB_FREG_SPI_MODE    0x30u
#define SB_FREG_SPI_RATE    0x34u
#define SB_FREG_I2C_RATE    0x40u
#define SB_FREG_TRIG        0x50u
#define SB_FREG_TRIG_LEN    0x51u

#define SB_FCTRL_STREAM     1u
#define SB_FCTRL_ARM_RECORD 2u
#define SB_FCTRL_STOP       3u
#define SB_FCTRL_DOWNLOAD   4u

// STATUS bits 2:0 / frame byte 27 bits 2:0
#define SB_FSTATE_IDLE        0u
#define SB_FSTATE_STREAMING   1u
#define SB_FSTATE_ARMED       2u
#define SB_FSTATE_RECORDING   3u
#define SB_FSTATE_DONE        4u
#define SB_FSTATE_DOWNLOADING 5u
#define SB_FSTATUS_STATE_MASK 0x07u
#define SB_FSTATUS_RESTARTED  0x08u
#define SB_FSTATUS_RATE_ERR   0x10u
#define SB_FSTATUS_FRAME_ERR  0x20u
#define SB_FSTATUS_DROPPED    0x40u
#define SB_FSTATUS_BUS_STUCK  0x80u

#define SB_FPROTO_NONE        0xFFu   // PROTO_SEL power-up value; same codes as the BLE header

// FPGA power-up defaults (V5_FPGA_SPEC section 5)
#define SB_FDEF_UART_BAUD     115200u
#define SB_FDEF_UART_FORMAT   0x08u   // 8 data bits, no parity, 1 stop bit
#define SB_FDEF_CAN_BRP       3u      // 500 kbit/s at 24 MHz, 12 tq/bit

// UART_FORMAT fields
#define SB_UFMT_DATA_MASK     0x0Fu
#define SB_UFMT_PARITY_SHIFT  4u
#define SB_UFMT_PARITY_MASK   0x70u
#define SB_UFMT_STOP2         0x80u

// UART_SRC
#define SB_USRC_RS232         0u
#define SB_USRC_RS485         1u
#define SB_USRC_TTL           2u

// Baud limits per interface (MCU/app spec A3)
#define SB_BAUD_MIN           300u
#define SB_BAUD_MAX_RS232     250000u
#define SB_BAUD_MAX_FPGA      1500000u

// TRIG_LEN fields
#define SB_TRIGLEN_LEN_MASK   0x07u
#define SB_TRIGLEN_LINE       0x10u
#define SB_TRIG_CAN_IDE       0x80000000u

// Streaming cutoff (MCU/app spec A3): stream only if both estimates are below.
#define SB_CUTOFF_BLE_BPS     2000000u
#define SB_CUTOFF_LINK_BPS    2800000u
#define SB_FPGA_CORE_HZ       24000000u

// The settings the controller writes (index = position in this list).
#define SB_FCTL_NSET          10u
extern const uint8_t sb_fctl_set_addr[SB_FCTL_NSET];

#define SB_FCTL_PENDING       (-1)

// Events returned by sb_fctl_on_frame / sb_fctl_on_bad_frame.
#define SB_FCTL_EV_UNSYNC         0x01u  // call sb_fpga_link_rewind_unsync() and drop this frame's payload
#define SB_FCTL_EV_EXPECT_REJECT  0x02u  // call sb_fpga_link_expect_reject() before the next transfer

typedef enum {
    SB_FREC_NONE = 0,     // not in record mode
    SB_FREC_ARM,          // armed (or recording): FPGA should be ARMED / RECORDING
    SB_FREC_DONE,         // a recording waits in the FPGA
    SB_FREC_DOWNLOAD,     // DOWNLOAD written: FPGA sends the recording
} sb_frec_phase_t;

typedef enum {
    SB_FMODE_STOPPED = 0,
    SB_FMODE_STREAM,
    SB_FMODE_RECORD,
} sb_fmode_t;

typedef enum {
    SB_FCMD_NONE = 0,
    SB_FCMD_REGS,         // wait until the settings in cmd.regs are confirmed
    SB_FCMD_STREAM_ON,
    SB_FCMD_STOP,
    SB_FCMD_ARM,
    SB_FCMD_DOWNLOAD,
    SB_FCMD_READ,
} sb_fcmd_kind_t;

typedef struct {
    uint32_t writes;          // register writes sent (incl. retries)
    uint32_t reads;
    uint32_t confirmed;       // writes confirmed by REG_OK with the wanted value
    uint32_t mismatches;      // REG_OK but a different value read back
    uint32_t bad_addr;
    uint32_t rewrites;        // times all settings were rewritten (FPGA state lost)
    uint32_t restarts;        // RESTARTED rising edges seen
    uint32_t downloads_done;
} sb_fctl_stats_t;

typedef struct {
    // wanted (app) and confirmed (FPGA) settings
    uint32_t want[SB_FCTL_NSET];
    uint32_t fpga[SB_FCTL_NSET];
    uint16_t set_mask;        // settings the app wrote (only these are ever written)
    uint16_t known_mask;      // fpga[] is the FPGA's confirmed value
    uint8_t mism[SB_FCTL_NSET];
    bool stream_enabled;      // 03 STREAM_ENABLE, default on, survives reconnects
    uint8_t rec_phase;        // sb_frec_phase_t
    bool arm_fresh;           // ARM requested, not yet written
    bool pending_stop;
    bool pending_download;

    // the register operation in the current transfer
    bool inflight_valid;
    bool inflight_idle;       // idle STATUS poll (not retried)
    bool inflight_cmd_read;   // a read for the current command
    bool verify_ctrl;         // CTRL write outcome unknown: check the next frame's state first
    uint8_t ctrl_pre_state;
    sb_fpga_regop_t inflight;

    // what the frames show
    bool state_valid;
    uint8_t cap_status;       // last frame byte 27
    uint8_t state;
    bool restarted_prev;
    bool streaming_seen;
    bool armed_seen;
    uint8_t ctrl_settle;      // frames to wait after a CTRL write before judging the state
    uint32_t status_reg;      // last STATUS read (u32)
    bool status_reg_valid;
    uint32_t frames;          // good frames seen

    // current command
    struct {
        uint8_t kind;         // sb_fcmd_kind_t
        uint8_t op;           // BLE opcode (reply data layout)
        uint16_t regs;
        bool failed;
        bool done;
        uint32_t start_frame;
        uint8_t rd_addr[3];
        uint32_t rd_val[3];
        uint8_t rd_n;
        uint8_t rd_done;
    } cmd;

    sb_fctl_stats_t stats;
} sb_fctl_t;

void sb_fctl_init(sb_fctl_t *c);

// ---- SPI task side ----
// The register operation for the next control block (kind NONE = no op).
void sb_fctl_next_op(sb_fctl_t *c, sb_fpga_regop_t *op);
// A frame passed its checks. Returns SB_FCTL_EV_* flags.
uint32_t sb_fctl_on_frame(sb_fctl_t *c, const sb_fpga_link_frame_t *f);
// The frame of the last transfer failed its checks: the op's outcome is unknown.
uint32_t sb_fctl_on_bad_frame(sb_fctl_t *c);

// ---- command side ----
// Validate and start a parsed BLE command (ops 02-05, 08-0E). OK = started,
// poll sb_fctl_cmd_finish(); anything else = rejected, nothing changed.
sb_ctl_status_t sb_fctl_cmd_begin(sb_fctl_t *c, const sb_ctl_cmd_t *cmd);
// SB_FCTL_PENDING while running; else the final status, with the reply data
// (data[] >= 12 bytes) for GET_BAUD / GET_SETTING / GET_CAPTURE_STATUS.
int sb_fctl_cmd_finish(sb_fctl_t *c, uint8_t *data, size_t *data_len);
// Give up waiting (timeout): the wanted state stays and is still applied.
void sb_fctl_cmd_cancel(sb_fctl_t *c);

// ---- queries ----
uint8_t sb_fctl_proto(const sb_fctl_t *c);           // wanted PROTO_SEL (0xFF none)
bool sb_fctl_stream_enabled(const sb_fctl_t *c);
uint32_t sb_fctl_want(const sb_fctl_t *c, uint8_t addr);   // wanted value (default if never set)
uint8_t sb_fctl_mode(const sb_fctl_t *c);            // sb_fmode_t wanted now
bool sb_fctl_stream_allowed(const sb_fctl_t *c);     // cutoff for the wanted protocol + settings
bool sb_fctl_busy(const sb_fctl_t *c);               // writes or CTRL still to do

// Pure helpers (exposed for tests).
// Streaming cutoff for a protocol with the given settings (want[] layout).
bool sb_fctl_cutoff_ok(uint8_t proto, const uint32_t want[SB_FCTL_NSET]);
// Setting validation against the other wanted values: OK or BAD_ARGUMENT.
sb_ctl_status_t sb_fctl_validate_setting(const sb_fctl_t *c, uint8_t addr, uint32_t value);
sb_ctl_status_t sb_fctl_validate_trigger(const sb_fctl_t *c, uint8_t trig_len, uint32_t trig);
