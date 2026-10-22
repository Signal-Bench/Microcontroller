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
    assert(sb_frame_append_values(frame, data, len, &output, frames_sent, "test"));
}

static void check_values(const uint8_t *data, uint8_t len)
{
    uint16_t sequence = 0x1234;
    uint32_t frames_sent = 0;

    assert(sb_fpga_spi_send_frame(data, len, &sequence, &output, &frames_sent));
    assert(frames_sent == 1 && sequence == 0x1235);
    assert(sent_len == 5u + len);
    const uint8_t header[] = {0xFF, 0x00, 0x00, 0x01, len};
    assert(memcmp(sent_frame, header, sizeof(header)) == 0);
    assert(memcmp(&sent_frame[5], data, len) == 0);
}

static void check_protocol_selection(void)
{
    uint8_t packet[SB_STREAM_MAX_PAYLOAD];
    uint8_t values[239];
    for (size_t i = 0; i < sizeof(values); i++) values[i] = (uint8_t)i;
    const sb_wire_status_t status = {.battery_pct = 57, .fpga_errors = SB_FPGA_ERROR_CRC,
                                      .mcu_errors = SB_MCU_ERROR_BLE};
    for (uint8_t protocol = SB_BUS_I2C; protocol < SB_BUS_COUNT; protocol++) {
        assert(sb_wire_write_header(packet, sizeof(packet), protocol, SB_STREAM_FLAG_DROPPED, 0));
        packet[1] = SB_FPGA_ERROR_DROPPED;
        memcpy(packet + 5, values, sizeof(values));
        assert(sb_wire_prepare_notification(packet, sizeof(packet), SB_BUS_NONE, &status));
        const uint8_t unknown_header[] = {0x39, 0x14, 0xFF, 0xFF, 0xEF};
        assert(memcmp(packet, unknown_header, sizeof(unknown_header)) == 0);
        assert(memcmp(packet + 5, values, sizeof(values)) == 0);
        assert(!sb_wire_prepare_notification(packet, sizeof(packet), SB_BUS_CAN, &status));

        // A valid selection exposes the encoder's actual protocol and error
        // bits, without changing any length or captured byte.
        assert(sb_wire_write_header(packet, sizeof(packet), protocol, SB_STREAM_FLAG_DROPPED, 0));
        assert(sb_wire_prepare_notification(packet, sizeof(packet), SB_BUS_CAN, &status));
        const uint8_t known_header[] = {0x39, 0x04, 0x48, protocol, 0xEF};
        assert(memcmp(packet, known_header, sizeof(known_header)) == 0);
        assert(memcmp(packet + 5, values, sizeof(values)) == 0);
    }
    // Binary data can accompany FF directly, even if it resembles old tags.
    uint8_t unknown[] = {0xFF, 0, 0xFF, 0xFF, 4, 0, 0xFF, 1, 1};
    assert(sb_wire_prepare_notification(unknown, sizeof(unknown), SB_BUS_NONE, &status));
    const uint8_t expected[] = {0x39, 4, 0xFF, 0xFF, 4, 0, 0xFF, 1, 1};
    assert(memcmp(unknown, expected, sizeof(expected)) == 0);
    unknown[4]--;
    assert(!sb_wire_prepare_notification(unknown, sizeof(unknown), SB_BUS_NONE, &status));
    assert(!sb_wire_prepare_notification(NULL, sizeof(unknown), SB_BUS_NONE, &status));
    assert(!sb_wire_prepare_notification(unknown, 4, SB_BUS_NONE, &status));
}

int main(void)
{
    check_protocol_selection();
    uint8_t raw[64];
    const uint8_t binary[] = {0x00, 0xFF, 0x2E, 0x53, 0x42, 0x44, 0xFE, 0x0D, 0x0A};
    check_values(binary, sizeof(binary));
    for (size_t len = 4; len <= sizeof(raw); len++) {
        for (unsigned start = 0; start <= 255; start++) {
            for (size_t i = 0; i < len; i++) {
                raw[i] = (uint8_t)(start + i);
            }
            check_values(raw, (uint8_t)len);
        }
    }
    memset(raw, 0xFF, sizeof(raw));
    check_values(raw, sizeof(raw));
    memset(raw, 0, sizeof(raw));
    check_values(raw, sizeof(raw));

    sb_frame_ctx_t frame;
    uint32_t frames_sent = 0;
    sb_frame_init(&frame, SB_BUS_SPI);
    frame.seq = 0xFFFF;
    append_raw_spi(&frame, binary, sizeof(binary), &frames_sent);
    assert(sb_frame_send(&frame, &output, &frames_sent, "test"));
    assert(frame.seq == 0 && frames_sent == 1);
    assert(sent_frame[3] == 0x01 && sent_frame[4] == sizeof(binary));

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
    check_values(largest, SB_SPI_FRAME_MAX_DATA_LEN);
    const uint32_t valid_calls = tx_calls;
    assert(!sb_fpga_spi_send_frame(largest, sizeof(largest), &sequence, &output, &frames_sent));
    assert(!sb_fpga_spi_send_frame(NULL, 1, &sequence, &output, &frames_sent));
    assert(!sb_fpga_spi_send_frame(raw, 0, &sequence, &output, &frames_sent));
    assert(!sb_fpga_spi_send_frame(raw, 1, NULL, &output, &frames_sent));
    assert(tx_calls == valid_calls && sequence == 1);

    sb_frame_init(&frame, SB_BUS_SPI);
    assert(!sb_frame_append_values(&frame, NULL, 64, &output, &frames_sent, "test"));
    assert(!sb_frame_append_values(&frame, largest, sizeof(largest), &output, &frames_sent, "test"));
    assert(frame.len == SB_STREAM_FRAME_HDR_LEN && frame.value_len == 0);
    assert(sb_frame_send(&frame, &output, &frames_sent, "test"));
    assert(tx_calls == valid_calls);

    // Full value body, followed by an automatically flushed second frame.
    // Verify transport/flags are encoded once and no sample bytes are lost.
    uint8_t full_body[239];
    memset(full_body, 0xA5, sizeof(full_body));
    sb_frame_init(&frame, SB_BUS_UART);
    frame.seq = 0xFFFF;
    frame.flags = SB_STREAM_FLAG_DROPPED;
    assert(sb_frame_append_values(&frame, full_body, sizeof(full_body), &output, &frames_sent, "test"));
    const uint8_t next = 0xEE;
    assert(sb_frame_append_values(&frame, &next, 1, &output, &frames_sent, "test"));
    const uint8_t full_header[] = {0xFF, 0x00, 0x40, 0x04, 0xEF};
    assert(sent_len == 244 && memcmp(sent_frame, full_header, sizeof(full_header)) == 0);
    assert(memcmp(&sent_frame[5], full_body, sizeof(full_body)) == 0);
    assert(sb_frame_send(&frame, &output, &frames_sent, "test"));
    const uint8_t next_frame[] = {0xFF, 0x00, 0x00, 0x04, 0x01, 0xEE};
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
    sent_frame[4]++;
    assert(!sb_wire_apply_status(sent_frame, sent_len, &status));

    puts("PASS: production SPI raw values, binary preservation, bounds, wrap, disconnect, identical retry, invalid value rejection");
    return 0;
}
