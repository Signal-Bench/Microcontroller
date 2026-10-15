#include "signalbench_stream_i2c.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "signalbench_stream_frame.h"

#ifndef CONFIG_FREERTOS_HZ
#define CONFIG_FREERTOS_HZ 1000
#endif

#ifndef CONFIG_LOG_MAXIMUM_LEVEL
#define CONFIG_LOG_MAXIMUM_LEVEL ESP_LOG_INFO
#endif

#ifndef CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS 0
#endif

#define TAG "SB_I2C"

#define SB_FIFO_SIZE 2048
#define SB_MS_TO_TICKS_CEIL(ms) ((TickType_t)(((ms) + portTICK_PERIOD_MS - 1u) / portTICK_PERIOD_MS))

#define SB_TOKEN_I2C_START 0x01
#define SB_TOKEN_I2C_ADDR 0x02
#define SB_TOKEN_I2C_STOP 0x03

#define SB_DEFAULT_ENABLE true
#define SB_DEFAULT_PERIOD_MS 50
#define SB_DEFAULT_I2C_ADDR7 0x3C
#define SB_DEFAULT_DATA_LEN 16

#define SB_STREAM_TASK_STACK 4096
#define SB_SIM_TASK_STACK 3072
#define SB_STREAM_TASK_PRIO 5
#define SB_SIM_TASK_PRIO 4

typedef struct {
    uint32_t bytes_in;
    uint32_t bytes_out;
    uint32_t frames_sent;
    uint32_t parse_errors;
    uint32_t dropped_bytes;
} sb_i2c_stats_t;

typedef struct {
    uint32_t period_ms;
    uint8_t i2c_addr7;
    uint8_t data_len;
    bool enabled;
} sb_i2c_cfg_t;

typedef enum {
    PARSER_WAIT_TOKEN = 0,
    PARSER_WAIT_ADDR,
    PARSER_WAIT_DATA,
} parser_state_t;

typedef struct {
    parser_state_t state;
    uint8_t data_remaining;
} compact_parser_t;

static uint8_t s_fifo[SB_FIFO_SIZE];
static size_t s_fifo_head;
static size_t s_fifo_tail;
static size_t s_fifo_count;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static sb_i2c_cfg_t s_cfg = {
    .period_ms = SB_DEFAULT_PERIOD_MS,
    .i2c_addr7 = SB_DEFAULT_I2C_ADDR7,
    .data_len = SB_DEFAULT_DATA_LEN,
    .enabled = SB_DEFAULT_ENABLE,
};
static sb_i2c_stats_t s_stats;
static uint32_t s_dropped_since_report;
static bool s_tasks_live;
static uint8_t s_next_data_byte;
static TaskHandle_t s_fpga_task_handle;
static TaskHandle_t s_stream_task_handle;
static sb_stream_output_t s_output;

static void fifo_push_bytes(const uint8_t *src, size_t len)
{
    size_t i;
    uint32_t dropped_local = 0;
    uint32_t in_local = 0;

    portENTER_CRITICAL(&s_lock);
    for (i = 0; i < len; i++) {
        if (s_fifo_count >= SB_FIFO_SIZE) {
            dropped_local++;
            continue;
        }
        s_fifo[s_fifo_head] = src[i];
        s_fifo_head = (s_fifo_head + 1) % SB_FIFO_SIZE;
        s_fifo_count++;
        in_local++;
    }
    s_stats.bytes_in += in_local;
    if (dropped_local > 0) {
        s_stats.dropped_bytes += dropped_local;
        s_dropped_since_report += dropped_local;
    }
    portEXIT_CRITICAL(&s_lock);
}

size_t sb_i2c_fpga_spi_read_fifo(uint8_t *dst, size_t max_len)
{
    size_t read_len = 0;

    if (dst == NULL || max_len == 0) {
        return 0;
    }

    portENTER_CRITICAL(&s_lock);
    while (read_len < max_len && s_fifo_count > 0) {
        dst[read_len++] = s_fifo[s_fifo_tail];
        s_fifo_tail = (s_fifo_tail + 1) % SB_FIFO_SIZE;
        s_fifo_count--;
    }
    s_stats.bytes_out += (uint32_t)read_len;
    portEXIT_CRITICAL(&s_lock);

    return read_len;
}

static uint32_t take_dropped_since_report(void)
{
    uint32_t dropped;

    portENTER_CRITICAL(&s_lock);
    dropped = s_dropped_since_report;
    s_dropped_since_report = 0;
    portEXIT_CRITICAL(&s_lock);
    return dropped;
}

static void read_cfg_snapshot(sb_i2c_cfg_t *cfg)
{
    portENTER_CRITICAL(&s_lock);
    *cfg = s_cfg;
    portEXIT_CRITICAL(&s_lock);
}

static bool append_overflow_tlv_if_needed(sb_frame_ctx_t *frame, uint32_t *pending_dropped)
{
    if (*pending_dropped == 0) {
        return true;
    }

    while (*pending_dropped > 0) {
        uint16_t chunk = (*pending_dropped > 0xFFFFu) ? 0xFFFFu : (uint16_t)(*pending_dropped);
        uint8_t value[2];

        value[0] = (uint8_t)(chunk & 0xFF);
        value[1] = (uint8_t)((chunk >> 8) & 0xFF);
        frame->flags |= (SB_STREAM_FLAG_OVERFLOW | SB_STREAM_FLAG_DROPPED);
        if (!sb_frame_append_tlv(frame, SB_TLV_OVERFLOW, value, sizeof(value), &s_output, &s_stats.frames_sent, TAG)) {
            return false;
        }
        *pending_dropped -= chunk;
    }

    return true;
}

static bool flush_pending_data_tlv(sb_frame_ctx_t *frame, uint8_t *pending_data, size_t *pending_len,
                                   uint32_t *pending_dropped)
{
    size_t offset = 0;

    while (offset < *pending_len) {
        uint8_t chunk_len = (uint8_t)((*pending_len - offset) > 255u ? 255u : (*pending_len - offset));

        if (!append_overflow_tlv_if_needed(frame, pending_dropped)) {
            return false;
        }
        if (!sb_frame_append_tlv(frame, SB_TLV_I2C_DATA, &pending_data[offset], chunk_len,
                                 &s_output, &s_stats.frames_sent, TAG)) {
            return false;
        }
        offset += chunk_len;
    }

    *pending_len = 0;
    return true;
}

static bool append_simple_tlv(sb_frame_ctx_t *frame, uint8_t type, const uint8_t *value, uint8_t value_len,
                              uint8_t *pending_data, size_t *pending_len, uint32_t *pending_dropped)
{
    if (!flush_pending_data_tlv(frame, pending_data, pending_len, pending_dropped)) {
        return false;
    }
    if (!append_overflow_tlv_if_needed(frame, pending_dropped)) {
        return false;
    }

    return sb_frame_append_tlv(frame, type, value, value_len, &s_output, &s_stats.frames_sent, TAG);
}

static void parse_compact_byte(compact_parser_t *parser, sb_frame_ctx_t *frame, uint8_t byte,
                               uint8_t *pending_data, size_t *pending_len, uint32_t *pending_dropped)
{
    switch (parser->state) {
    case PARSER_WAIT_TOKEN:
        if (byte == SB_TOKEN_I2C_START) {
            (void)append_simple_tlv(frame, SB_TLV_I2C_START, NULL, 0, pending_data, pending_len, pending_dropped);
            return;
        }
        if (byte == SB_TOKEN_I2C_ADDR) {
            parser->state = PARSER_WAIT_ADDR;
            return;
        }
        if (byte == SB_TOKEN_I2C_STOP) {
            (void)append_simple_tlv(frame, SB_TLV_I2C_STOP, NULL, 0, pending_data, pending_len, pending_dropped);
            (void)sb_frame_send(frame, &s_output, &s_stats.frames_sent, TAG);
            return;
        }
        if ((byte & 0x80u) != 0u) {
            parser->data_remaining = (uint8_t)(byte & 0x7Fu);
            if (parser->data_remaining == 0) {
                return;
            }
            parser->state = PARSER_WAIT_DATA;
            return;
        }
        s_stats.parse_errors++;
        ESP_LOGW(TAG, "unknown compact token 0x%02X (resync)", byte);
        return;

    case PARSER_WAIT_ADDR:
        (void)append_simple_tlv(frame, SB_TLV_I2C_ADDR, &byte, 1, pending_data, pending_len, pending_dropped);
        parser->state = PARSER_WAIT_TOKEN;
        return;

    case PARSER_WAIT_DATA:
        if (*pending_len < 255u) {
            pending_data[*pending_len] = byte;
            (*pending_len)++;
        } else if (flush_pending_data_tlv(frame, pending_data, pending_len, pending_dropped)) {
            pending_data[*pending_len] = byte;
            (*pending_len)++;
        }

        if (parser->data_remaining > 0) {
            parser->data_remaining--;
        }
        if (parser->data_remaining == 0) {
            parser->state = PARSER_WAIT_TOKEN;
        }
        return;
    }
}

static void fpga_sim_task(void *arg)
{
    uint8_t tx_buf[1 + 2 + 1 + 127 + 1];
    TickType_t last_wake = xTaskGetTickCount();
    (void)arg;

    while (1) {
        sb_i2c_cfg_t cfg;
        uint8_t i;
        size_t idx = 0;
        uint8_t data_len;

        if (!s_tasks_live) {
            s_fpga_task_handle = NULL;
            vTaskDelete(NULL);
            return;
        }

        read_cfg_snapshot(&cfg);
        if (!cfg.enabled) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        data_len = cfg.data_len;
        if (data_len == 0) {
            data_len = 1;
        }
        if (data_len > 127u) {
            data_len = 127u;
        }

        tx_buf[idx++] = SB_TOKEN_I2C_START;
        tx_buf[idx++] = SB_TOKEN_I2C_ADDR;
        tx_buf[idx++] = (uint8_t)((cfg.i2c_addr7 & 0x7Fu) << 1);
        tx_buf[idx++] = (uint8_t)(0x80u | data_len);
        for (i = 0; i < data_len; i++) {
            tx_buf[idx++] = s_next_data_byte++;
        }
        tx_buf[idx++] = SB_TOKEN_I2C_STOP;

        fifo_push_bytes(tx_buf, idx);
        vTaskDelayUntil(&last_wake, SB_MS_TO_TICKS_CEIL(cfg.period_ms == 0 ? 1 : cfg.period_ms));
    }
}

static void stream_task(void *arg)
{
    compact_parser_t parser = {0};
    sb_frame_ctx_t frame;
    uint8_t read_buf[128];
    uint8_t pending_data[255];
    size_t pending_len = 0;
    uint32_t pending_dropped = 0;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
    TickType_t last_stats_log = xTaskGetTickCount();
#endif
    TickType_t last_rx = xTaskGetTickCount();
    const TickType_t flush_idle = SB_MS_TO_TICKS_CEIL(25);
    (void)arg;

    sb_frame_init(&frame, SB_BUS_I2C);
    while (1) {
        size_t n;
        sb_i2c_cfg_t cfg;
        TickType_t now;
        size_t i;

        if (!s_tasks_live) {
            s_stream_task_handle = NULL;
            vTaskDelete(NULL);
            return;
        }

        read_cfg_snapshot(&cfg);
        if (!cfg.enabled) {
            (void)sb_i2c_fpga_spi_read_fifo(read_buf, sizeof(read_buf));
            parser.state = PARSER_WAIT_TOKEN;
            parser.data_remaining = 0;
            pending_len = 0;
            sb_frame_reset(&frame);
            vTaskDelay(SB_MS_TO_TICKS_CEIL(20));
            continue;
        }

        pending_dropped += take_dropped_since_report();
        n = sb_i2c_fpga_spi_read_fifo(read_buf, sizeof(read_buf));
        now = xTaskGetTickCount();

        if (n == 0) {
            if (frame.user_tlv_count > 0 && (now - last_rx) >= flush_idle) {
                (void)flush_pending_data_tlv(&frame, pending_data, &pending_len, &pending_dropped);
                (void)append_overflow_tlv_if_needed(&frame, &pending_dropped);
                (void)sb_frame_send(&frame, &s_output, &s_stats.frames_sent, TAG);
            }
            vTaskDelay(SB_MS_TO_TICKS_CEIL(5));
        } else {
            last_rx = now;
            for (i = 0; i < n; i++) {
                parse_compact_byte(&parser, &frame, read_buf[i], pending_data, &pending_len, &pending_dropped);
            }
            if (frame.len >= (SB_STREAM_MAX_PAYLOAD - 8u)) {
                (void)flush_pending_data_tlv(&frame, pending_data, &pending_len, &pending_dropped);
                (void)append_overflow_tlv_if_needed(&frame, &pending_dropped);
                (void)sb_frame_send(&frame, &s_output, &s_stats.frames_sent, TAG);
            }
        }

#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
        if ((now - last_stats_log) >= SB_MS_TO_TICKS_CEIL(5000)) {
            ESP_LOGI(TAG, "stats in=%u out=%u frames=%u parse_err=%u dropped=%u fifo=%u",
                     (unsigned)s_stats.bytes_in,
                     (unsigned)s_stats.bytes_out,
                     (unsigned)s_stats.frames_sent,
                     (unsigned)s_stats.parse_errors,
                     (unsigned)s_stats.dropped_bytes,
                     (unsigned)s_fifo_count);
            last_stats_log = now;
        }
#endif
    }
}

void sb_i2c_stream_set_enable(bool enable)
{
    portENTER_CRITICAL(&s_lock);
    s_cfg.enabled = enable;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "I2C stream %s", enable ? "enabled" : "disabled");
}

void sb_i2c_stream_set_period_ms(uint32_t period_ms)
{
    if (period_ms == 0) {
        period_ms = 1;
    }

    portENTER_CRITICAL(&s_lock);
    s_cfg.period_ms = period_ms;
    portEXIT_CRITICAL(&s_lock);
}

void sb_i2c_stream_set_i2c_addr7(uint8_t addr7)
{
    portENTER_CRITICAL(&s_lock);
    s_cfg.i2c_addr7 = (uint8_t)(addr7 & 0x7Fu);
    portEXIT_CRITICAL(&s_lock);
}

void sb_i2c_stream_set_data_len(uint8_t len)
{
    if (len == 0) {
        len = 1;
    }
    if (len > 127u) {
        len = 127u;
    }

    portENTER_CRITICAL(&s_lock);
    s_cfg.data_len = len;
    portEXIT_CRITICAL(&s_lock);
}

void sb_i2c_stream_start(const sb_stream_output_t *output)
{
    if (output != NULL) {
        s_output = *output;
    } else {
        s_output.tx = NULL;
        s_output.is_ready = NULL;
    }

    // Runtime restart (BLE SET_MODE, raw build): after a stop, the two tasks exit
    // independently (each on its next loop), so one handle may already be NULL while the
    // other task is still asleep. Set live again and (re)create only the missing task(s);
    // returning early when *either* handle was set left the simulator half-started.
    // Single core: the caller (ble_ctl_task, prio 2) cannot preempt a prio 4/5 task between
    // its "!s_tasks_live" check and vTaskDelete, so a task seen here either keeps running
    // (it will read live == true) or has already cleared its handle.
    if (s_fpga_task_handle == NULL && s_stream_task_handle == NULL) {
        memset(&s_stats, 0, sizeof(s_stats));
        s_dropped_since_report = 0;
        s_next_data_byte = 0;
    }
    s_tasks_live = true;

    if (s_fpga_task_handle == NULL &&
        xTaskCreate(fpga_sim_task, "i2c_fpga_sim_task", SB_SIM_TASK_STACK, NULL, SB_SIM_TASK_PRIO, &s_fpga_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create i2c_fpga_sim_task");
        s_tasks_live = false;
        s_fpga_task_handle = NULL;
        return;
    }
    if (s_stream_task_handle == NULL &&
        xTaskCreate(stream_task, "i2c_stream_task", SB_STREAM_TASK_STACK, NULL, SB_STREAM_TASK_PRIO, &s_stream_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create i2c_stream_task");
        s_tasks_live = false;
        s_stream_task_handle = NULL;
        return;
    }

    ESP_LOGI(TAG, "I2C stream started");
}

void sb_i2c_stream_stop(void)
{
    s_tasks_live = false;
    ESP_LOGI(TAG, "I2C stream stop requested");
}

static void i2c_driver_start(const sb_stream_output_t *output)
{
    sb_i2c_stream_start(output);
}

static void i2c_driver_stop(void)
{
    sb_i2c_stream_stop();
}

static void i2c_driver_set_enable(bool enable)
{
    sb_i2c_stream_set_enable(enable);
}

const sb_stream_driver_t *sb_i2c_stream_driver(void)
{
    static const sb_stream_driver_t driver = {
        .start = i2c_driver_start,
        .stop = i2c_driver_stop,
        .set_enable = i2c_driver_set_enable,
    };
    return &driver;
}
