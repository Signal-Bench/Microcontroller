/*
 * signalbench_ble_control_proto.c - BLE control channel: parse, dispatch, encode
 * (protocol v3 command set).
 *
 * Spec of record: docs/BLE_CONTROL_PROTOCOL.md. Pure C, no ESP-IDF includes, no
 * dynamic memory, no recursion. Host test: main/ble_control_tests/.
 *
 * Validation order for a write of 2+ bytes (first failure wins):
 *   1. opcode known                      else UNKNOWN_COMMAND
 *   2. length == 2 + args(opcode)        else BAD_LENGTH
 *   3. request_id != 0 (reserved)        else BAD_ARGUMENT
 *   4. argument ranges                   else BAD_ARGUMENT
 *   5. build-specific support            else NOT_SUPPORTED (in sb_ctl_dispatch)
 */
#include "signalbench_ble_control_proto.h"

#include <string.h>

#include "signalbench_wire_format.h"

#define SB_CTL_INFO_LEN    8u
#define SB_CTL_BAUD_LEN    4u
#define SB_CTL_HDR_LEN     2u   /* opcode, request_id */

_Static_assert(SB_CTL_MAX_REPLY_LEN <= SB_CTL_MAX_WRITE_LEN,
               "a reply must fit one notification at the default 23-byte MTU");
_Static_assert(SB_CTL_MAX_REPLY_LEN == SB_CTL_REPLY_HDR_LEN + SB_CTL_STATUS_LEN,
               "GET_STATUS is the largest reply");

/* Argument byte count for a known opcode; -1 for an unknown one. */
static int arg_len(uint8_t opcode)
{
    switch (opcode) {
    case SB_CTL_OP_GET_INFO:      return 0;
    case SB_CTL_OP_SET_MODE:      return 1;
    case SB_CTL_OP_STREAM_ENABLE: return 1;
    case SB_CTL_OP_SET_BAUD:      return 5;
    case SB_CTL_OP_GET_BAUD:      return 1;
    case SB_CTL_OP_GET_STATUS:    return 0;
    case SB_CTL_OP_POWER_OFF:     return 1;
    case SB_CTL_OP_SET_SPI_CFG:   return 1;
    default:                      return -1;
    }
}

static uint32_t rd_u32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr_u16le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

bool sb_ctl_baud_divisor_ok(uint32_t baud)
{
    if (baud == 0u) {
        return false;
    }
    const uint64_t div = ((uint64_t)SB_CTL_FPGA_CLK_HZ + (uint64_t)(baud / 2u)) / (uint64_t)baud;
    return (div >= SB_CTL_DIV_MIN) && (div <= SB_CTL_DIV_MAX);
}

static bool transport_valid(uint8_t t)
{
    return (t < SB_CTL_TRANSPORT_COUNT) || (t == SB_CTL_TRANSPORT_ALL);
}

sb_ctl_parse_result_t sb_ctl_parse(const uint8_t *buf, size_t len, sb_ctl_cmd_t *cmd,
                                   uint8_t *opcode_out, uint8_t *request_id_out,
                                   sb_ctl_status_t *err_status)
{
    if ((buf == NULL) || (cmd == NULL) || (opcode_out == NULL) || (request_id_out == NULL) ||
        (err_status == NULL) || (len == 0u)) {
        return SB_CTL_PARSE_IGNORE;
    }
    memset(cmd, 0, sizeof(*cmd));

    /* Legacy one-byte picker write: 0x00..0x04 = SET_MODE <transport>, request_id 0. */
    if (len == 1u) {
        if (buf[0] < SB_CTL_TRANSPORT_COUNT) {
            cmd->opcode = SB_CTL_OP_SET_MODE;
            cmd->request_id = SB_CTL_LEGACY_REQUEST_ID;
            cmd->legacy = true;
            cmd->transport = buf[0];
            *opcode_out = SB_CTL_OP_SET_MODE;
            *request_id_out = SB_CTL_LEGACY_REQUEST_ID;
            return SB_CTL_PARSE_OK;
        }
        return SB_CTL_PARSE_IGNORE;
    }

    const uint8_t opcode = buf[0];
    const uint8_t request_id = buf[1];
    *opcode_out = opcode;
    *request_id_out = request_id;

    const int nargs = arg_len(opcode);
    if (nargs < 0) {
        *err_status = SB_CTL_ST_UNKNOWN_COMMAND;
        return SB_CTL_PARSE_ERROR;
    }
    if ((len > SB_CTL_MAX_WRITE_LEN) || (len != (SB_CTL_HDR_LEN + (size_t)nargs))) {
        *err_status = SB_CTL_ST_BAD_LENGTH;
        return SB_CTL_PARSE_ERROR;
    }
    if (request_id == SB_CTL_LEGACY_REQUEST_ID) {
        *err_status = SB_CTL_ST_BAD_ARGUMENT;   /* 0 is reserved for legacy replies */
        return SB_CTL_PARSE_ERROR;
    }

    const uint8_t *a = &buf[SB_CTL_HDR_LEN];
    cmd->opcode = opcode;
    cmd->request_id = request_id;
    *err_status = SB_CTL_ST_BAD_ARGUMENT;

    switch (opcode) {
    case SB_CTL_OP_SET_MODE:
        if (!transport_valid(a[0])) {
            return SB_CTL_PARSE_ERROR;
        }
        cmd->transport = a[0];
        break;
    case SB_CTL_OP_STREAM_ENABLE:
        if (a[0] > 1u) {
            return SB_CTL_PARSE_ERROR;
        }
        cmd->enable = a[0];
        break;
    case SB_CTL_OP_SET_BAUD:
        cmd->channel = a[0];
        cmd->baud = rd_u32le(&a[1]);
        if ((cmd->channel >= SB_CTL_UART_CHANNELS) || !sb_ctl_baud_divisor_ok(cmd->baud)) {
            return SB_CTL_PARSE_ERROR;
        }
        break;
    case SB_CTL_OP_SET_SPI_CFG:
        if ((a[0] & (uint8_t)~SB_CTL_SPI_CFG_MASK) != 0u) {
            return SB_CTL_PARSE_ERROR;
        }
        cmd->spi_cfg = a[0];
        break;
    case SB_CTL_OP_GET_BAUD:
        if (a[0] >= SB_CTL_UART_CHANNELS) {
            return SB_CTL_PARSE_ERROR;
        }
        cmd->channel = a[0];
        break;
    case SB_CTL_OP_POWER_OFF:
        if (a[0] != SB_CTL_POWER_OFF_CONFIRM) {
            return SB_CTL_PARSE_ERROR;
        }
        break;
    case SB_CTL_OP_GET_INFO:   /* no arguments */
    case SB_CTL_OP_GET_STATUS: /* no arguments */
    default:
        break;
    }
    *err_status = SB_CTL_ST_OK;
    return SB_CTL_PARSE_OK;
}

size_t sb_ctl_encode_reply(uint8_t *out, size_t out_cap, uint8_t opcode, uint8_t request_id,
                           sb_ctl_status_t status, const uint8_t *data, size_t data_len)
{
    const size_t n = (status == SB_CTL_ST_OK) ? data_len : 0u;

    if ((out == NULL) || (out_cap < (SB_CTL_REPLY_HDR_LEN + n)) ||
        ((n > 0u) && (data == NULL))) {
        return 0u;
    }
    out[0] = (uint8_t)(opcode | SB_CTL_REPLY_FLAG);
    out[1] = request_id;
    out[2] = (uint8_t)status;
    if (n > 0u) {
        memcpy(&out[SB_CTL_REPLY_HDR_LEN], data, n);
    }
    return SB_CTL_REPLY_HDR_LEN + n;
}

size_t sb_ctl_encode_info(uint8_t out[8], const sb_ctl_info_t *info)
{
    if ((out == NULL) || (info == NULL)) {
        return 0u;
    }
    out[0] = SB_CTL_PROTOCOL_VERSION;
    out[1] = info->payload_mode;
    out[2] = info->capabilities;
    out[3] = info->mode;
    out[4] = info->stream_enabled;
    out[5] = info->uart_channels;
    wr_u16le(&out[6], info->fw_build_id);
    return SB_CTL_INFO_LEN;
}

size_t sb_ctl_encode_board_status(uint8_t out[SB_CTL_STATUS_LEN], const sb_ctl_board_status_t *st)
{
    if ((out == NULL) || (st == NULL)) {
        return 0u;
    }
    out[0] = st->battery_pct;
    wr_u16le(&out[1], st->vbat_mv);
    wr_u16le(&out[3], (uint16_t)st->current_ma);   /* two's complement, LE */
    out[5] = st->power_state;
    out[6] = st->usb_present;
    out[7] = st->charging;
    out[8] = st->charge_full;
    out[9] = st->fpga_errors;
    out[10] = st->mcu_errors;
    out[11] = st->cfg_gen;
    out[12] = st->probe_mode_confirmed;
    return SB_CTL_STATUS_LEN;
}

size_t sb_ctl_encode_u32(uint8_t out[4], uint32_t v)
{
    if (out == NULL) {
        return 0u;
    }
    out[0] = (uint8_t)(v & 0xFFu);
    out[1] = (uint8_t)((v >> 8) & 0xFFu);
    out[2] = (uint8_t)((v >> 16) & 0xFFu);
    out[3] = (uint8_t)((v >> 24) & 0xFFu);
    return SB_CTL_BAUD_LEN;
}

sb_ctl_poweroff_outcome_t sb_ctl_poweroff_outcome(bool looks_off, bool usb_known_present)
{
    if (looks_off) {
        return SB_CTL_POWEROFF_ALREADY_OFF;
    }
    return usb_known_present ? SB_CTL_POWEROFF_LOOKS_OFF : SB_CTL_POWEROFF_OFF_NOW;
}

bool sb_ctl_filter_pass(uint8_t filter, const uint8_t *frame, size_t len)
{
    if (frame == NULL || len < SB_WIRE_HEADER_LEN || len > SB_WIRE_MAX_FRAME_LEN ||
        frame[SB_WIRE_LENGTH_OFFSET] != len - SB_WIRE_HEADER_LEN) {
        return false;
    }
    return sb_ctl_transport_forwarded(filter, frame[SB_WIRE_PROTOCOL_OFFSET]);
}

bool sb_ctl_transport_forwarded(uint8_t filter, uint8_t transport)
{
    if ((filter == SB_CTL_TRANSPORT_ALL) || (transport >= SB_CTL_TRANSPORT_COUNT)) {
        return true;   /* everything, or not a data transport (e.g. System 0x10) */
    }
    return transport == filter;
}

static bool platform_complete(const sb_ctl_platform_t *p)
{
    return (p != NULL) && (p->get_filter != NULL) && (p->set_filter != NULL) &&
           (p->get_active_source != NULL) && (p->select_source != NULL) &&
           (p->get_stream_enabled != NULL) && (p->set_stream_enabled != NULL) &&
           (p->set_probe_mode != NULL) && (p->set_uart_baud != NULL) &&
           (p->get_uart_baud != NULL) && (p->set_spi_cfg != NULL) &&
           (p->get_board_status != NULL) && (p->power_off_check != NULL);
}

/* SET_MODE, by build (spec section 4 "SET_MODE meaning, by build"). */
static sb_ctl_status_t do_set_mode(const sb_ctl_platform_t *p, uint8_t transport)
{
    if (p->records_build) {
        /* CAN and the RS-232/RS-485 UARTs always run on the FPGA; SET_MODE filters what
         * BLE forwards and selects the probe_mode of the 8 probes (protocol v3). Never
         * switch the stream source here - that would stop the live FPGA reader. */
        const sb_ctl_status_t st = p->set_probe_mode(p->ctx, transport);
        if (st != SB_CTL_ST_OK) {
            return st;
        }
        p->set_filter(p->ctx, transport);
        return SB_CTL_ST_OK;
    }
    if (transport == SB_CTL_TRANSPORT_ALL) {
        return SB_CTL_ST_BAD_ARGUMENT;        /* only one source runs at a time */
    }
    return p->select_source(p->ctx, transport);
}

size_t sb_ctl_dispatch(const uint8_t *buf, size_t len, const sb_ctl_platform_t *plat,
                       uint8_t *out, size_t out_cap, sb_ctl_post_action_t *post)
{
    sb_ctl_cmd_t cmd;
    uint8_t opcode = 0u;
    uint8_t request_id = 0u;
    sb_ctl_status_t st = SB_CTL_ST_FAILED;
    uint8_t data[SB_CTL_MAX_REPLY_LEN - SB_CTL_REPLY_HDR_LEN];
    size_t data_len = 0u;

    if (post != NULL) {
        *post = SB_CTL_POST_NONE;
    }
    if ((out == NULL) || (out_cap < SB_CTL_MAX_REPLY_LEN) || (post == NULL)) {
        return 0u;
    }

    const sb_ctl_parse_result_t pr = sb_ctl_parse(buf, len, &cmd, &opcode, &request_id, &st);
    if (pr == SB_CTL_PARSE_IGNORE) {
        return 0u;
    }
    if (pr == SB_CTL_PARSE_ERROR) {
        return sb_ctl_encode_reply(out, out_cap, opcode, request_id, st, NULL, 0u);
    }
    if (!platform_complete(plat)) {
        return sb_ctl_encode_reply(out, out_cap, opcode, request_id, SB_CTL_ST_FAILED, NULL, 0u);
    }

    switch (cmd.opcode) {
    case SB_CTL_OP_GET_INFO: {
        sb_ctl_info_t info = {
            .payload_mode = plat->records_build ? 1u : 0u,
            .capabilities = (uint8_t)(SB_CTL_CAP_SET_MODE | SB_CTL_CAP_STREAM_ENABLE |
                                      SB_CTL_CAP_POWER_OFF | SB_CTL_CAP_GET_STATUS),
            .mode = plat->records_build ? plat->get_filter(plat->ctx)
                                        : plat->get_active_source(plat->ctx),
            .stream_enabled = plat->get_stream_enabled(plat->ctx) ? 1u : 0u,
            .uart_channels = plat->records_build ? (uint8_t)SB_CTL_UART_CHANNELS : 0u,
            .fw_build_id = plat->fw_build_id,
        };
        if (plat->baud_runtime_supported) {
            info.capabilities |= SB_CTL_CAP_SET_BAUD;
        }
        if (plat->records_build) {
            info.capabilities |= (uint8_t)(SB_CTL_CAP_GET_BAUD | SB_CTL_CAP_SET_SPI_CFG);
        }
        data_len = sb_ctl_encode_info(data, &info);
        st = SB_CTL_ST_OK;
        break;
    }
    case SB_CTL_OP_SET_MODE:
        st = do_set_mode(plat, cmd.transport);
        break;
    case SB_CTL_OP_STREAM_ENABLE:
        plat->set_stream_enabled(plat->ctx, cmd.enable != 0u);
        st = SB_CTL_ST_OK;
        break;
    case SB_CTL_OP_SET_BAUD:
        st = plat->set_uart_baud(plat->ctx, cmd.channel, cmd.baud);
        break;
    case SB_CTL_OP_GET_BAUD:
        if (!plat->records_build) {
            st = SB_CTL_ST_NOT_SUPPORTED;     /* no UART sniffer in the raw build */
            break;
        }
        data_len = sb_ctl_encode_u32(data, plat->get_uart_baud(plat->ctx, cmd.channel));
        st = SB_CTL_ST_OK;
        break;
    case SB_CTL_OP_GET_STATUS: {
        sb_ctl_board_status_t bs;
        memset(&bs, 0, sizeof(bs));
        st = plat->get_board_status(plat->ctx, &bs);
        if (st == SB_CTL_ST_OK) {
            data_len = sb_ctl_encode_board_status(data, &bs);
        }
        break;
    }
    case SB_CTL_OP_SET_SPI_CFG:
        st = plat->records_build ? plat->set_spi_cfg(plat->ctx, cmd.spi_cfg) : SB_CTL_ST_NOT_SUPPORTED;
        break;
    case SB_CTL_OP_POWER_OFF: {
        sb_ctl_poweroff_outcome_t outcome = SB_CTL_POWEROFF_OFF_NOW;
        st = plat->power_off_check(plat->ctx, &outcome);
        if (st == SB_CTL_ST_OK) {
            data[0] = (uint8_t)outcome;
            data_len = 1u;
            /* Already looking off: nothing to do (sbb treats it as a no-op anyway). */
            *post = (outcome == SB_CTL_POWEROFF_ALREADY_OFF) ? SB_CTL_POST_NONE : SB_CTL_POST_POWER_OFF;
        }
        break;
    }
    default:
        st = SB_CTL_ST_UNKNOWN_COMMAND;       /* unreachable: parse rejects unknown opcodes */
        break;
    }
    return sb_ctl_encode_reply(out, out_cap, cmd.opcode, cmd.request_id, st, data, data_len);
}
