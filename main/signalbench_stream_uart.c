#include "signalbench_stream_uart.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "signalbench_stream_frame.h"
#include "fpga_spi_live/signalbench_link_records.h"

#ifndef CONFIG_LOG_MAXIMUM_LEVEL
#define CONFIG_LOG_MAXIMUM_LEVEL ESP_LOG_INFO
#endif

#ifndef CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS 0
#endif

#define TAG "SB_UART"
#define SB_UART_TASK_STACK 3072
#define SB_UART_TASK_PRIO 4
#define SB_UART_PERIOD_MS 80
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define SB_UART_STATS_LOG_MS 5000
#endif
#define SB_UART_BAUD_RATE 115200u

static bool s_enable = true;
static bool s_task_live;
static uint32_t s_frame_counter;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
static uint32_t s_frames_generated;
#endif
static uint32_t s_frames_sent;
static TaskHandle_t s_task_handle;
static sb_stream_output_t s_output;

static void uart_stream_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
    TickType_t last_stats_log = xTaskGetTickCount();
#endif
    (void)arg;

    while (1) {
        sb_frame_ctx_t frame;
        char payload[32];
        int payload_len;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
        TickType_t now;
#endif

        if (!s_task_live) {
            s_task_handle = NULL;
            vTaskDelete(NULL);
            return;
        }
        if (!s_enable) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        payload_len = snprintf(payload, sizeof(payload), "UART|%06lu|CHK%02lu",
                               (unsigned long)s_frame_counter,
                               (unsigned long)(s_frame_counter % 97u));
        if (payload_len < 0) {
            payload_len = 0;
        }
        if (payload_len >= (int)sizeof(payload)) {
            payload_len = (int)(sizeof(payload) - 1);
        }

        sb_frame_init(&frame, SB_BUS_UART);
        sb_uart_record_t records[sizeof(payload)] = {0};
        for (int i = 0; i < payload_len; i++) {
            records[i].data = (uint8_t)payload[i];
            records[i].timestamp = (uint32_t)i * 100u;   // back to back: one RX run
        }
        size_t packed;
        const size_t len = sb_uart_encode_frame(frame.buf, sizeof(frame.buf), SB_UART_BAUD_RATE,
                                                records, (size_t)payload_len, 0, false, &packed);
        if (len && sb_frame_output_ready(&s_output) && s_output.tx(frame.buf, len)) s_frames_sent++;

        s_frame_counter++;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
        s_frames_generated++;
        now = xTaskGetTickCount();
        if ((now - last_stats_log) >= pdMS_TO_TICKS(SB_UART_STATS_LOG_MS)) {
            ESP_LOGI(TAG, "stats generated=%u sent=%u ready=%u",
                     (unsigned)s_frames_generated,
                     (unsigned)s_frames_sent,
                     sb_frame_output_ready(&s_output) ? 1u : 0u);
            last_stats_log = now;
        }
#endif
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SB_UART_PERIOD_MS));
    }
}

static void uart_start(const sb_stream_output_t *output)
{
    if (output != NULL) {
        s_output = *output;
    } else {
        s_output.tx = NULL;
        s_output.is_ready = NULL;
    }

    if (s_task_handle != NULL) {
        s_task_live = true;
        return;
    }

    s_frame_counter = 0;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
    s_frames_generated = 0;
#endif
    s_frames_sent = 0;
    s_task_live = true;
    if (xTaskCreate(uart_stream_task, "uart_stream_task", SB_UART_TASK_STACK, NULL, SB_UART_TASK_PRIO, &s_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create uart_stream_task");
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }

    ESP_LOGI(TAG, "UART stream started");
}

static void uart_stop(void)
{
    s_task_live = false;
    ESP_LOGI(TAG, "UART stream stop requested");
}

static void uart_set_enable(bool enable)
{
    s_enable = enable;
    ESP_LOGI(TAG, "UART stream %s", s_enable ? "enabled" : "disabled");
}

const sb_stream_driver_t *sb_uart_stream_driver(void)
{
    static const sb_stream_driver_t driver = {
        .start = uart_start,
        .stop = uart_stop,
        .set_enable = uart_set_enable,
    };
    return &driver;
}
