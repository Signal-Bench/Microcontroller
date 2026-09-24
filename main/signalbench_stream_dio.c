#include "signalbench_stream_dio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "signalbench_stream_frame.h"

#ifndef CONFIG_LOG_MAXIMUM_LEVEL
#define CONFIG_LOG_MAXIMUM_LEVEL ESP_LOG_INFO
#endif

#ifndef CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS 0
#endif

#define TAG "SB_DIO"
#define SB_DIO_TASK_STACK 3072
#define SB_DIO_TASK_PRIO 4
#define SB_DIO_PERIOD_MS 60
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define SB_DIO_STATS_LOG_MS 5000
#endif

static bool s_enable = true;
static bool s_task_live;
static uint32_t s_frame_counter;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
static uint32_t s_frames_generated;
#endif
static uint32_t s_frames_sent;
static TaskHandle_t s_task_handle;
static sb_stream_output_t s_output;

static void dio_stream_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
    TickType_t last_stats_log = xTaskGetTickCount();
#endif
    (void)arg;

    while (1) {
        sb_frame_ctx_t frame;
        uint8_t channel_mask = (uint8_t)(1u << (s_frame_counter % 8u));
        uint8_t state = (uint8_t)((s_frame_counter & 0x01u) == 0u ? channel_mask : (uint8_t)(~channel_mask));
        uint8_t pattern[4];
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

        pattern[0] = state;
        pattern[1] = (uint8_t)(state ^ 0xFFu);
        pattern[2] = (uint8_t)(s_frame_counter & 0xFFu);
        pattern[3] = (uint8_t)((s_frame_counter >> 8) & 0xFFu);

        sb_frame_init(&frame, SB_BUS_DIO);
        (void)sb_frame_append_tlv(&frame, SB_TLV_DIO_CHANNEL_MASK, &channel_mask, sizeof(channel_mask), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_append_tlv(&frame, SB_TLV_DIO_STATE, &state, sizeof(state), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_append_tlv(&frame, SB_TLV_DIO_PATTERN, pattern, sizeof(pattern), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_send(&frame, &s_output, &s_frames_sent, TAG);

        s_frame_counter++;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
        s_frames_generated++;
        now = xTaskGetTickCount();
        if ((now - last_stats_log) >= pdMS_TO_TICKS(SB_DIO_STATS_LOG_MS)) {
            ESP_LOGI(TAG, "stats generated=%u sent=%u ready=%u",
                     (unsigned)s_frames_generated,
                     (unsigned)s_frames_sent,
                     sb_frame_output_ready(&s_output) ? 1u : 0u);
            last_stats_log = now;
        }
#endif
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SB_DIO_PERIOD_MS));
    }
}

static void dio_start(const sb_stream_output_t *output)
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
    if (xTaskCreate(dio_stream_task, "dio_stream_task", SB_DIO_TASK_STACK, NULL, SB_DIO_TASK_PRIO, &s_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create dio_stream_task");
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }

    ESP_LOGI(TAG, "DIO stream started");
}

static void dio_stop(void)
{
    s_task_live = false;
    ESP_LOGI(TAG, "DIO stream stop requested");
}

static void dio_set_enable(bool enable)
{
    s_enable = enable;
    ESP_LOGI(TAG, "DIO stream %s", s_enable ? "enabled" : "disabled");
}

const sb_stream_driver_t *sb_dio_stream_driver(void)
{
    static const sb_stream_driver_t driver = {
        .start = dio_start,
        .stop = dio_stop,
        .set_enable = dio_set_enable,
    };
    return &driver;
}
