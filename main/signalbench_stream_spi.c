#include "signalbench_stream_spi.h"

#include "sdkconfig.h"

#ifndef CONFIG_SIGNALBENCH_SPI_LIVE_FPGA
#define CONFIG_SIGNALBENCH_SPI_LIVE_FPGA 0
#endif

#ifndef CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS 0
#endif

#if CONFIG_SIGNALBENCH_SPI_LIVE_FPGA

#include "fpga_spi_live/signalbench_fpga_spi_live.h"

const sb_stream_driver_t *sb_spi_stream_driver(void)
{
    return sb_fpga_spi_live_stream_driver();
}

#else

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "signalbench_stream_frame.h"

#ifndef CONFIG_LOG_MAXIMUM_LEVEL
#define CONFIG_LOG_MAXIMUM_LEVEL ESP_LOG_INFO
#endif

#define TAG "SB_SPI"
#define SB_SPI_TASK_STACK 3072
#define SB_SPI_TASK_PRIO 4
#define SB_SPI_PERIOD_MS 75
#define SB_SPI_PAYLOAD_LEN 16
static const uint8_t SB_SPI_MESSAGE[] = "Hello World!";
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
#define SB_SPI_STATS_LOG_MS 5000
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

static void spi_stream_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
    TickType_t last_stats_log = xTaskGetTickCount();
#endif
    (void)arg;

    while (1) {
        sb_frame_ctx_t frame;
        uint8_t chip_select = (uint8_t)(s_frame_counter & 0x01u);
        uint8_t mode = (uint8_t)(s_frame_counter & 0x03u);
        uint8_t payload[SB_SPI_PAYLOAD_LEN];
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

        for (i = 0; i < sizeof(payload); i++) {
            payload[i] = SB_SPI_MESSAGE[i % (sizeof(SB_SPI_MESSAGE) - 1u)];
        }

        sb_frame_init(&frame, SB_BUS_SPI);
        (void)sb_frame_append_tlv(&frame, SB_TLV_SPI_CHIP_SELECT, &chip_select, sizeof(chip_select), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_append_tlv(&frame, SB_TLV_SPI_MODE, &mode, sizeof(mode), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_append_tlv(&frame, SB_TLV_SPI_DATA, payload, sizeof(payload), &s_output, &s_frames_sent, TAG);
        (void)sb_frame_send(&frame, &s_output, &s_frames_sent, TAG);

        s_frame_counter++;
#if CONFIG_SIGNALBENCH_STREAM_DIAGNOSTICS
        s_frames_generated++;
        now = xTaskGetTickCount();
        if ((now - last_stats_log) >= pdMS_TO_TICKS(SB_SPI_STATS_LOG_MS)) {
            ESP_LOGI(TAG, "stats generated=%u sent=%u ready=%u",
                     (unsigned)s_frames_generated,
                     (unsigned)s_frames_sent,
                     sb_frame_output_ready(&s_output) ? 1u : 0u);
            last_stats_log = now;
        }
#endif
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SB_SPI_PERIOD_MS));
    }
}

static void spi_start(const sb_stream_output_t *output)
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
    if (xTaskCreate(spi_stream_task, "spi_stream_task", SB_SPI_TASK_STACK, NULL, SB_SPI_TASK_PRIO, &s_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "failed to create spi_stream_task");
        s_task_live = false;
        s_task_handle = NULL;
        return;
    }

    ESP_LOGI(TAG, "SPI stream started");
}

static void spi_stop(void)
{
    s_task_live = false;
    ESP_LOGI(TAG, "SPI stream stop requested");
}

static void spi_set_enable(bool enable)
{
    s_enable = enable;
    ESP_LOGI(TAG, "SPI stream %s", s_enable ? "enabled" : "disabled");
}

const sb_stream_driver_t *sb_spi_stream_driver(void)
{
    static const sb_stream_driver_t driver = {
        .start = spi_start,
        .stop = spi_stop,
        .set_enable = spi_set_enable,
    };
    return &driver;
}
#endif
