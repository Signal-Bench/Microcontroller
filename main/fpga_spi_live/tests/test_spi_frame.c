#include "signalbench_stream_frame.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t sent_frame[SB_STREAM_MAX_PAYLOAD];
static size_t sent_len;
static bool ready = true;
static bool tx_ok = true;
static uint32_t tx_calls;

static bool capture_frame(const uint8_t *data, size_t len)
{
    assert(len <= sizeof(sent_frame));
    memcpy(sent_frame, data, len);
    sent_len = len;
    tx_calls++;
    return tx_ok;
}

static bool output_ready(void)
{
    return ready;
}

static const sb_stream_output_t output = {
    .tx = capture_frame,
    .is_ready = output_ready,
};

static void append_raw_spi(sb_frame_ctx_t *frame, const uint8_t *data, uint8_t len,
                           uint32_t *frames_sent)
{
    const uint8_t zero = 0;
    assert(sb_frame_append_tlv(frame, SB_TLV_SPI_CHIP_SELECT, &zero, 1, &output, frames_sent, "test"));
    assert(sb_frame_append_tlv(frame, SB_TLV_SPI_MODE, &zero, 1, &output, frames_sent, "test"));
    assert(sb_frame_append_tlv(frame, SB_TLV_SPI_DATA, data, len, &output, frames_sent, "test"));
}

static void check_tlv(const uint8_t *data, uint8_t len)
{
    const uint8_t tlv_prefix[] = {0x01, 0x01, 0x01, 0x20, 0x01, 0x00, 0x21, 0x01, 0x00, 0x22};
    sb_frame_ctx_t frame;
    uint32_t frames_sent = 0;

    sb_frame_init(&frame, SB_BUS_SPI);
    frame.seq = 0x1234;
    append_raw_spi(&frame, data, len, &frames_sent);
    assert(sb_frame_send(&frame, &output, &frames_sent, "test"));
    assert(frames_sent == 1 && frame.seq == 0x1235);
    assert(sent_len == 19u + len);
    const uint8_t header[] = {0x53, 0x42, 0x01, 0x00, 0x34, 0x12, (uint8_t)(11u + len), 0x00};
    assert(memcmp(sent_frame, header, sizeof(header)) == 0);
    assert(memcmp(&sent_frame[8], tlv_prefix, sizeof(tlv_prefix)) == 0);
    assert(sent_frame[18] == len);
    assert(memcmp(&sent_frame[19], data, len) == 0);
}

int main(void)
{
    uint8_t raw[64];
    const uint8_t binary[] = {0x00, 0xFF, 0x2E, 0x53, 0x42, 0x44, 0xFE, 0x0D, 0x0A};
    check_tlv(binary, sizeof(binary));
    for (size_t len = 4; len <= sizeof(raw); len++) {
        for (unsigned start = 0; start <= 255; start++) {
            for (size_t i = 0; i < len; i++) {
                raw[i] = (uint8_t)(start + i);
            }
            check_tlv(raw, (uint8_t)len);
        }
    }
    memset(raw, 0xFF, sizeof(raw));
    check_tlv(raw, sizeof(raw));
    memset(raw, 0, sizeof(raw));
    check_tlv(raw, sizeof(raw));

    sb_frame_ctx_t frame;
    uint32_t frames_sent = 0;
    sb_frame_init(&frame, SB_BUS_SPI);
    frame.seq = 0xFFFF;
    append_raw_spi(&frame, binary, sizeof(binary), &frames_sent);
    assert(sb_frame_send(&frame, &output, &frames_sent, "test"));
    assert(frame.seq == 0 && frames_sent == 1);
    assert(sent_frame[4] == 0xFF && sent_frame[5] == 0xFF);

    const uint32_t calls_before = tx_calls;
    ready = false;
    append_raw_spi(&frame, binary, sizeof(binary), &frames_sent);
    assert(sb_frame_send(&frame, &output, &frames_sent, "test"));
    assert(frame.seq == 1 && frames_sent == 1 && tx_calls == calls_before);
    ready = true;
    tx_ok = false;
    append_raw_spi(&frame, binary, sizeof(binary), &frames_sent);
    assert(!sb_frame_send(&frame, &output, &frames_sent, "test"));
    assert(frame.seq == 2 && frames_sent == 1 && tx_calls == calls_before + 1);
    puts("PASS: full raw SPI TLVs, all byte values, no filtering, sequence wrap/disconnect/failure");
    return 0;
}
