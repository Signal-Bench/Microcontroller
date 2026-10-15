#include "signalbench_stream_frame.h"

#include <string.h>

#include "esp_log.h"
#include "sdkconfig.h"

#ifndef CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS 0
#endif

#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#include "esp_log_buffer.h"
#endif

#ifndef CONFIG_LOG_MAXIMUM_LEVEL
#define CONFIG_LOG_MAXIMUM_LEVEL ESP_LOG_INFO
#endif

#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
static void frame_dump_hex(const char *tag, const uint8_t *frame, size_t frame_len)
{
    ESP_LOGI(tag, "TX frame (%u bytes)", (unsigned)frame_len);
    esp_log_buffer_hexdump_internal(tag, frame, frame_len, ESP_LOG_INFO);
}
#endif

bool sb_frame_output_ready(const sb_stream_output_t *output)
{
    if (output == NULL || output->tx == NULL) {
        return false;
    }
    if (output->is_ready == NULL) {
        return true;
    }
    return output->is_ready();
}

void sb_frame_reset(sb_frame_ctx_t *frame)
{
    frame->len = SB_STREAM_FRAME_HDR_LEN;
    frame->tlv_len = 0;
    frame->flags = 0;
    frame->user_tlv_count = 0;
    memset(frame->buf, 0, SB_STREAM_FRAME_HDR_LEN);
}

void sb_frame_init(sb_frame_ctx_t *frame, sb_bus_type_t bus_type)
{
    memset(frame, 0, sizeof(*frame));
    frame->bus_type = bus_type;
    sb_frame_reset(frame);
}

static bool append_tlv_raw(sb_frame_ctx_t *frame, uint8_t type, const uint8_t *value, uint8_t value_len)
{
    if (value_len > 0 && value == NULL) {
        return false;
    }
    if ((frame->len + 2u + value_len) > SB_STREAM_MAX_PAYLOAD) {
        ESP_LOGE("SB_FRAME", "TLV too large for frame, type=0x%02X len=%u", type, value_len);
        return false;
    }

    frame->buf[frame->len++] = type;
    frame->buf[frame->len++] = value_len;
    if (value_len > 0 && value != NULL) {
        memcpy(&frame->buf[frame->len], value, value_len);
        frame->len += value_len;
    }
    frame->tlv_len += (size_t)(2u + value_len);
    frame->user_tlv_count++;
    return true;
}

bool sb_frame_send(sb_frame_ctx_t *frame, const sb_stream_output_t *output, uint32_t *frames_sent, const char *tag)
{
    bool sent_ok;

    if (frame->user_tlv_count == 0) {
        return true;
    }
    if (!sb_wire_write_header(frame->buf, frame->len, (uint8_t)frame->bus_type,
                              frame->flags, frame->seq)) {
        return false;
    }

    if (!sb_frame_output_ready(output)) {
        frame->seq++;
        sb_frame_reset(frame);
        return true;
    }

#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
    frame_dump_hex(tag, frame->buf, frame->len);
#endif
    sent_ok = output->tx(frame->buf, frame->len);
    if (sent_ok && frames_sent != NULL) {
        (*frames_sent)++;
    } else if (!sent_ok) {
        // A congested BLE link refuses every retry; logging each one would
        // flood the console and slow the caller down.
        static uint32_t tx_fail_count;
        if (tx_fail_count++ % 1000u == 0u) {
            ESP_LOGW(tag, "output tx callback failed (%u times so far; BLE congested or not ready)",
                     (unsigned)tx_fail_count);
        }
    }

    frame->seq++;
    sb_frame_reset(frame);
    return sent_ok;
}

bool sb_frame_append_tlv(sb_frame_ctx_t *frame, uint8_t type, const uint8_t *value, uint8_t value_len,
                         const sb_stream_output_t *output, uint32_t *frames_sent, const char *tag)
{
    if (type == SB_TLV_TRANSPORT_TYPE || (value_len > 0 && value == NULL)) {
        return false;
    }

    if ((frame->len + 2u + value_len) > SB_STREAM_MAX_PAYLOAD) {
        if (!sb_frame_send(frame, output, frames_sent, tag)) {
            return false;
        }
    }

    return append_tlv_raw(frame, type, value, value_len);
}
