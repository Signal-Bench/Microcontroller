#include "signalbench_stream_can.h"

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

#define TAG "SB_CAN"
#define SB_CAN_TASK_STACK 3072
#define SB_CAN_TASK_PRIO 4
#define SB_CAN_PERIOD_MS 100
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define SB_CAN_STATS_LOG_MS 5000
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

static void can_stream_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
    TickType_t last_stats_log = xTaskGetTickCount();
#endif
    (void)arg;

    while (1) {
        sb_frame_ctx_t frame;
        uint32_t can_id = 0x500u + (s_frame_counter & 0x7Fu);
        uint8_t dlc = 8;
        uint8_t data[8];
        size_t i;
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

        for (i = 0; i < sizeof(data); i++) {
            data[i] = (uint8_t)((s_frame_counter * 5u) + i);
        }

        sb_frame_init(&frame, SB_BUS_CAN);
        (void)sb_frame_append_tlv(&frame, SB_TLV_CAN_ID, (const uint8_t *)&can_id, sizeof(can_id), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_append_tlv(&frame, SB_TLV_CAN_DLC, &dlc, sizeof(dlc), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_append_tlv(&frame, SB_TLV_CAN_DATA, data, sizeof(data), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_send(&frame, &s_output, &s_frames_sent, TAG);

        s_frame_counter++;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
        s_frames_generated++;
        now = xTaskGetTickCount();
        if ((now - last_stats_log) >= pdMS_TO_TICKS(SB_CAN_STATS_LOG_MS)) {
            ESP_LOGI(TAG, "stats generated=%u sent=%u ready=%u",
                     (unsigned)s_frames_generated,
                     (unsigned)s_frames_sent,
                     sb_frame_output_ready(&s_output) ? 1u : 0u);
            last_stats_log = now;
        }
#endif
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SB_CAN_PERIOD_MS));
    }
}

static void can_start(const sb_stream_output_t *output)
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
    if (xTaskCreate(can_stream_task, "can_stream_task", SB_CAN_TASK_STACK, NULL, SB_CAN_TASK_PRIO, &s_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create can_stream_task");
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }

    ESP_LOGI(TAG, "CAN stream started");
}

static void can_stop(void)
{
    s_task_live = false;
    ESP_LOGI(TAG, "CAN stream stop requested");
}

static void can_set_enable(bool enable)
{
    s_enable = enable;
    ESP_LOGI(TAG, "CAN stream %s", s_enable ? "enabled" : "disabled");
}

const sb_stream_driver_t *sb_can_stream_driver(void)
{
    static const sb_stream_driver_t driver = {
        .start = can_start,
        .stop = can_stop,
        .set_enable = can_set_enable,
    };
    return &driver;
}
