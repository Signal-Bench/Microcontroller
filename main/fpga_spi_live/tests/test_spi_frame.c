#include "signalbench_stream_frame.h"
#include "signalbench_fpga_spi_frame.h"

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
    const uint8_t tlv_prefix[] = {0x20, 0x01, 0x00, 0x21, 0x01, 0x00, 0x22};
    uint16_t sequence = 0x1234;
    uint32_t frames_sent = 0;

    assert(sb_fpga_spi_send_frame(data, len, &sequence, &output, &frames_sent));
    assert(frames_sent == 1 && sequence == 0x1235);
    assert(sent_len == 14u + len);
    const uint8_t header[] = {0xFF, 0x00, 0x00, 0x01, 0x01, 0x01};
    assert(memcmp(sent_frame, header, sizeof(header)) == 0);
    assert(memcmp(&sent_frame[6], tlv_prefix, sizeof(tlv_prefix)) == 0);
    assert(sent_frame[13] == len);
    assert(memcmp(&sent_frame[14], data, len) == 0);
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
    assert(sent_frame[4] == 0x01 && sent_frame[5] == 0x01);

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

    uint16_t sequence = 0xFFFF;
    frames_sent = 0;
    assert(!sb_fpga_spi_send_frame(raw, sizeof(raw), &sequence, &output, &frames_sent));
    assert(sequence == 0xFFFF && frames_sent == 0);
    uint8_t rejected_frame[SB_STREAM_MAX_PAYLOAD];
    memcpy(rejected_frame, sent_frame, sent_len);
    const size_t rejected_len = sent_len;
    tx_ok = true;
    assert(sb_fpga_spi_send_frame(raw, sizeof(raw), &sequence, &output, &frames_sent));
    assert(sequence == 0 && frames_sent == 1);
    assert(sent_len == rejected_len && memcmp(rejected_frame, sent_frame, sent_len) == 0);

    const uint32_t retry_calls = tx_calls;
    ready = false;
    assert(sb_fpga_spi_send_frame(raw, sizeof(raw), &sequence, &output, &frames_sent));
    assert(sequence == 1 && frames_sent == 1 && tx_calls == retry_calls);
    ready = true;

    uint8_t largest[SB_SPI_FRAME_MAX_DATA_LEN + 1u];
    memset(largest, 0xFF, sizeof(largest));
    check_tlv(largest, SB_SPI_FRAME_MAX_DATA_LEN);
    const uint32_t valid_calls = tx_calls;
    assert(!sb_fpga_spi_send_frame(largest, sizeof(largest), &sequence, &output, &frames_sent));
    assert(!sb_fpga_spi_send_frame(NULL, 1, &sequence, &output, &frames_sent));
    assert(!sb_fpga_spi_send_frame(raw, 0, &sequence, &output, &frames_sent));
    assert(!sb_fpga_spi_send_frame(raw, 1, NULL, &output, &frames_sent));
    assert(tx_calls == valid_calls && sequence == 1);

    sb_frame_init(&frame, SB_BUS_SPI);
    assert(!sb_frame_append_tlv(&frame, SB_TLV_SPI_DATA, NULL, 64, &output, &frames_sent, "test"));
    assert(frame.len == SB_STREAM_FRAME_HDR_LEN && frame.tlv_len == 0);
    assert(sb_frame_send(&frame, &output, &frames_sent, "test"));
    assert(tx_calls == valid_calls);

    // Full TLV body, followed by an automatically flushed second frame.
    // Verify transport/flags are encoded once and no sample bytes are lost.
    uint8_t full_body[236];
    memset(full_body, 0xA5, sizeof(full_body));
    sb_frame_init(&frame, SB_BUS_UART);
    frame.seq = 0xFFFF;
    frame.flags = SB_STREAM_FLAG_DROPPED;
    assert(!sb_frame_append_tlv(&frame, SB_TLV_TRANSPORT_TYPE, raw, 1, &output, &frames_sent, "test"));
    assert(sb_frame_append_tlv(&frame, SB_TLV_UART_DATA, full_body, sizeof(full_body), &output, &frames_sent, "test"));
    assert(sb_frame_append_tlv(&frame, 0xEE, NULL, 0, &output, &frames_sent, "test"));
    const uint8_t full_header[] = {0xFF, 0x00, 0x40, 0x01, 0x01, 0x04};
    assert(sent_len == 244 && memcmp(sent_frame, full_header, sizeof(full_header)) == 0);
    assert(sent_frame[6] == SB_TLV_UART_DATA && sent_frame[7] == 236);
    assert(memcmp(&sent_frame[8], full_body, sizeof(full_body)) == 0);
    assert(sb_frame_send(&frame, &output, &frames_sent, "test"));
    const uint8_t next_frame[] = {0xFF, 0x00, 0x00, 0x01, 0x01, 0x04, 0xEE, 0x00};
    assert(sent_len == sizeof(next_frame) && memcmp(sent_frame, next_frame, sizeof(next_frame)) == 0);

    // The BLE-boundary status overlay changes exactly three bytes and preserves
    // packet-specific errors. Unknown battery is FF, never a fabricated zero.
    uint8_t before_status[SB_STREAM_MAX_PAYLOAD];
    memcpy(before_status, sent_frame, sent_len);
    sent_frame[1] = SB_FPGA_ERROR_DROPPED;
    sent_frame[2] = SB_MCU_ERROR_FRAME_LOSS;
    sb_wire_status_t status = {.battery_pct = 57, .fpga_errors = SB_FPGA_ERROR_CRC,
                               .mcu_errors = SB_MCU_ERROR_BLE};
    assert(sb_wire_apply_status(sent_frame, sent_len, &status));
    assert(sent_frame[0] == 57 && sent_frame[1] == 0x14 && sent_frame[2] == 0x48);
    assert(memcmp(sent_frame + 3, before_status + 3, sent_len - 3) == 0);
    status.battery_pct = 101;
    assert(!sb_wire_apply_status(sent_frame, sent_len, &status));
    assert(sent_frame[0] == 57);
    status.battery_pct = SB_WIRE_BATTERY_UNKNOWN;
    assert(sb_wire_apply_status(sent_frame, sent_len, &status) && sent_frame[0] == 0xFF);
    assert(!sb_wire_apply_status(NULL, sent_len, &status));
    assert(!sb_wire_apply_status(sent_frame, 2, &status));

    puts("PASS: production SPI TLVs, binary preservation, bounds, wrap, disconnect, identical retry, invalid TLV rejection");
    return 0;
}
