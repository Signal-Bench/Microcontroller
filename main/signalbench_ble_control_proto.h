/*
 * signalbench_ble_control_proto.h - SignalBench BLE control channel, protocol v2 (V5).
 *
 * Spec of record: docs/BLE_CONTROL_PROTOCOL.md. Firmware notes: docs/BLE_CONTROL_FIRMWARE.md.
 *
 * Pure C (no ESP-IDF includes) so the whole command path - parse, validate,
 * dispatch, encode - is host-tested in main/ble_control_tests/. The board-specific
 * actions are reached through sb_ctl_platform_t (implemented in
 * signalbench_ble_control.c on the target, and by a fake in the host test).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SB_CTL_PROTOCOL_VERSION   2u    /* 2 = V5: FPGA register commands 08-0E */
#define SB_CTL_MAX_WRITE_LEN      20u   /* fits the default 23-byte ATT MTU */
#define SB_CTL_REPLY_HDR_LEN      3u    /* opcode|0x80, request_id, status */
#define SB_CTL_MAX_REPLY_LEN      (SB_CTL_REPLY_HDR_LEN + 12u) /* GET_CAPTURE_STATUS is the largest */
#define SB_CTL_REPLY_FLAG         0x80u
#define SB_CTL_LEGACY_REQUEST_ID  0u
#define SB_CTL_TRANSPORT_ALL      0xFFu
#define SB_CTL_TRANSPORT_COUNT    5u    /* 0 I2C, 1 SPI, 2 DIO, 3 CAN, 4 UART */
#define SB_CTL_UART_CHANNELS      4u    /* SET_BAUD / GET_BAUD channel argument range (V5: all map to UART_BAUD) */
#define SB_CTL_UART_LINES         2u    /* V5: RX and TX of the selected interface */
#define SB_CTL_BAUD_MIN           300u
#define SB_CTL_BAUD_MAX           1500000u  /* FPGA limit at 24 MHz; per-interface limits in the controller */
#define SB_CTL_TRIGGER_MAX_BYTES  4u
#define SB_CTL_POWER_OFF_CONFIRM  0xA5u

/* Data-stream transport numbers (same as sb_bus_type_t and the TLV 0x01 value). */
#define SB_CTL_TRANSPORT_I2C      0u
#define SB_CTL_TRANSPORT_SPI      1u
#define SB_CTL_TRANSPORT_DIO      2u
#define SB_CTL_TRANSPORT_CAN      3u
#define SB_CTL_TRANSPORT_UART     4u

/* GET_STATUS "unknown" sentinels. */
#define SB_CTL_BATTERY_UNKNOWN    0xFFu
#define SB_CTL_VBAT_UNKNOWN       0xFFFFu
#define SB_CTL_CURRENT_UNKNOWN    ((int16_t)0x7FFF)

/* GET_INFO capability bits. */
#define SB_CTL_CAP_SET_MODE       0x01u
#define SB_CTL_CAP_STREAM_ENABLE  0x02u
#define SB_CTL_CAP_SET_BAUD       0x04u  /* set only when runtime baud really works */
#define SB_CTL_CAP_POWER_OFF      0x08u
#define SB_CTL_CAP_GET_STATUS     0x10u
#define SB_CTL_CAP_GET_BAUD       0x20u
#define SB_CTL_CAP_V5_CAPTURE     0x40u  /* V5 FPGA settings/trigger/record ops 08-0E */

typedef enum {
    SB_CTL_OP_GET_INFO      = 0x01,
    SB_CTL_OP_SET_MODE      = 0x02,
    SB_CTL_OP_STREAM_ENABLE = 0x03,
    SB_CTL_OP_SET_BAUD      = 0x04,
    SB_CTL_OP_GET_BAUD      = 0x05,
    SB_CTL_OP_GET_STATUS    = 0x06,
    SB_CTL_OP_POWER_OFF     = 0x07,
    SB_CTL_OP_SET_SETTING   = 0x08,
    SB_CTL_OP_GET_SETTING   = 0x09,
    SB_CTL_OP_SET_TRIGGER   = 0x0A,
    SB_CTL_OP_ARM_RECORD    = 0x0B,
    SB_CTL_OP_STOP          = 0x0C,
    SB_CTL_OP_GET_CAPTURE_STATUS = 0x0D,
    SB_CTL_OP_DOWNLOAD      = 0x0E,
} sb_ctl_opcode_t;

typedef enum {
    SB_CTL_ST_OK              = 0x00,
    SB_CTL_ST_UNKNOWN_COMMAND = 0x01,
    SB_CTL_ST_BAD_LENGTH      = 0x02,
    SB_CTL_ST_BAD_ARGUMENT    = 0x03,
    SB_CTL_ST_NOT_SUPPORTED   = 0x04,
    SB_CTL_ST_BUSY            = 0x05,
    SB_CTL_ST_FAILED          = 0x06,
} sb_ctl_status_t;

/* POWER_OFF reply outcome byte. */
typedef enum {
    SB_CTL_POWEROFF_OFF_NOW     = 0, /* battery: the board cuts its own power */
    SB_CTL_POWEROFF_LOOKS_OFF   = 1, /* USB holds the rail up: board goes to "looks off" */
    SB_CTL_POWEROFF_ALREADY_OFF = 2, /* already in "looks off" (charge display) */
} sb_ctl_poweroff_outcome_t;

/* Parsed command. Only the argument fields of `opcode` are meaningful. */
typedef struct {
    uint8_t  opcode;
    uint8_t  request_id;   /* 0 only for a legacy one-byte write */
    bool     legacy;       /* came from a one-byte picker write */
    uint8_t  transport;    /* SET_MODE */
    uint8_t  enable;       /* STREAM_ENABLE: 0 or 1 */
    uint8_t  channel;      /* SET_BAUD / GET_BAUD: 0..3 */
    uint32_t baud;         /* SET_BAUD */
    uint8_t  setting;      /* SET_SETTING / GET_SETTING: FPGA register address */
    uint32_t value;        /* SET_SETTING */
    uint8_t  trig_len;     /* SET_TRIGGER: TRIG_LEN register value */
    uint32_t trig;         /* SET_TRIGGER: TRIG value (bytes after trig_len, LE, zero-extended) */
} sb_ctl_cmd_t;

typedef enum {
    SB_CTL_PARSE_OK = 0,   /* *cmd is valid: dispatch it */
    SB_CTL_PARSE_IGNORE,   /* no reply at all (empty write, unknown 1-byte write) */
    SB_CTL_PARSE_ERROR,    /* reply with *err_status, do not execute */
} sb_ctl_parse_result_t;

/* GET_STATUS fields, already in wire meaning (sentinels applied by the caller). */
typedef struct {
    uint8_t  battery_pct;  /* 0..100, SB_CTL_BATTERY_UNKNOWN */
    uint16_t vbat_mv;      /* SB_CTL_VBAT_UNKNOWN */
    int16_t  current_ma;   /* + = charging, SB_CTL_CURRENT_UNKNOWN */
    uint8_t  power_state;  /* 0 running, 1 looks off / charge display */
    uint8_t  usb_present;
    uint8_t  charging;
    uint8_t  charge_full;
    uint8_t  fpga_errors;
    uint8_t  mcu_errors;
} sb_ctl_board_status_t;

/* GET_INFO fields. */
typedef struct {
    uint8_t  payload_mode;   /* 0 raw/simulated, 1 sniffer records */
    uint8_t  capabilities;   /* SB_CTL_CAP_* */
    uint8_t  mode;           /* current SET_MODE value, 0xFF = all */
    uint8_t  stream_enabled; /* 0/1 */
    uint8_t  uart_channels;  /* 2 (RX, TX) in the V5 FPGA build, else 0 */
    uint16_t fw_build_id;    /* 0 if unknown */
} sb_ctl_info_t;

/* What the caller must do after the reply has been sent. */
typedef enum {
    SB_CTL_POST_NONE = 0,
    SB_CTL_POST_POWER_OFF,   /* wait ~300 ms, then request the power-off */
} sb_ctl_post_action_t;

/*
 * Board actions. Every function pointer must be non-NULL (sb_ctl_dispatch returns
 * FAILED for a NULL one). `ctx` is passed through unchanged.
 */
typedef struct {
    void *ctx;
    bool  records_build;           /* V5 FPGA build (live FPGA link, register control) */
    bool  baud_runtime_supported;  /* the SET_BAUD hook can really change a baud */
    uint16_t fw_build_id;

    /* V5 build: the wanted FPGA protocol (0..4, 0xFF none). set_filter is
     * called after a successful SET_MODE (kept for the session state). */
    uint8_t         (*get_filter)(void *ctx);
    void            (*set_filter)(void *ctx, uint8_t transport);
    /* raw build: the active stream source (0..4). */
    uint8_t         (*get_active_source)(void *ctx);
    sb_ctl_status_t (*select_source)(void *ctx, uint8_t transport);

    bool            (*get_stream_enabled)(void *ctx);
    void            (*set_stream_enabled)(void *ctx, bool enable);

    /* Validated args only. Returns NOT_SUPPORTED until the FPGA can do it. */
    sb_ctl_status_t (*set_uart_baud)(void *ctx, uint8_t channel, uint32_t baud);
    /* records build only: the baud the gateware was built with. */
    uint32_t        (*get_uart_baud)(void *ctx, uint8_t channel);

    sb_ctl_status_t (*get_board_status)(void *ctx, sb_ctl_board_status_t *out);
    /* POWER_OFF pre-check: BUSY if a power-off is already pending, else OK + outcome.
     * Must not act: the action happens after the reply (SB_CTL_POST_POWER_OFF). */
    sb_ctl_status_t (*power_off_check)(void *ctx, sb_ctl_poweroff_outcome_t *outcome);

    /* V5 build: execute an FPGA command (02 SET_MODE, 03, 04, 05, 08-0E) through
     * the register controller (sb_fctl_cmd_begin / _finish) and wait for it.
     * Fills data[0..*data_len) (cap 12) with reply data on OK. May be NULL in
     * other builds (those ops then reply NOT_SUPPORTED, SET_MODE uses select_source). */
    sb_ctl_status_t (*fpga_cmd)(void *ctx, const sb_ctl_cmd_t *cmd, uint8_t *data, size_t *data_len);
} sb_ctl_platform_t;

/* Parse and validate one write to the Command characteristic. */
sb_ctl_parse_result_t sb_ctl_parse(const uint8_t *buf, size_t len, sb_ctl_cmd_t *cmd,
                                   uint8_t *opcode_out, uint8_t *request_id_out,
                                   sb_ctl_status_t *err_status);

/*
 * Full command path: parse, execute through `plat`, encode the reply into `out`.
 * Returns the reply length (0 = send nothing). *post receives the follow-up action.
 * `out_cap` must be >= SB_CTL_MAX_REPLY_LEN.
 */
size_t sb_ctl_dispatch(const uint8_t *buf, size_t len, const sb_ctl_platform_t *plat,
                       uint8_t *out, size_t out_cap, sb_ctl_post_action_t *post);

/* Reply = opcode|0x80, request_id, status, then `data` only when status == OK. Returns length or 0. */
size_t sb_ctl_encode_reply(uint8_t *out, size_t out_cap, uint8_t opcode, uint8_t request_id,
                           sb_ctl_status_t status, const uint8_t *data, size_t data_len);

/* Fixed-size reply-data encoders (little-endian). Return bytes written (8 / 11 / 4). */
/* true for the ops a V5 build routes to plat->fpga_cmd. */
bool sb_ctl_is_fpga_op(uint8_t opcode);
size_t sb_ctl_encode_info(uint8_t out[8], const sb_ctl_info_t *info);
size_t sb_ctl_encode_board_status(uint8_t out[11], const sb_ctl_board_status_t *st);
size_t sb_ctl_encode_u32(uint8_t out[4], uint32_t v);

/* POWER_OFF outcome from the board state: CHGDISP -> 2, USB known present -> 1, else 0. */
sb_ctl_poweroff_outcome_t sb_ctl_poweroff_outcome(bool looks_off, bool usb_known_present);

#ifdef __cplusplus
}
#endif
