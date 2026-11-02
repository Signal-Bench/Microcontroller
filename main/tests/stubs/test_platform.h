#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM 0x101
#define ESP_ERR_INVALID_ARG 0x102
#define ESP_ERR_INVALID_STATE 0x103
#define ESP_ERR_NOT_SUPPORTED 0x106
#define ESP_ERR_TIMEOUT 0x107

typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned UBaseType_t;
typedef void *QueueHandle_t;
typedef void *SemaphoreHandle_t;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(lock) ((void)(lock))
#define portEXIT_CRITICAL(lock) ((void)(lock))
#define portTICK_PERIOD_MS 10u
#define portMAX_DELAY UINT32_MAX
#define pdTRUE 1
#define pdPASS 1

QueueHandle_t xQueueCreate(UBaseType_t count, UBaseType_t size);
BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t ticks);
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t ticks);
BaseType_t xQueueReset(QueueHandle_t queue);
void vQueueDelete(QueueHandle_t queue);
BaseType_t xTaskCreate(void (*task)(void *), const char *name, uint32_t stack,
                       void *arg, UBaseType_t priority, void *handle);
TickType_t xTaskGetTickCount(void);
void vTaskDelay(TickType_t ticks);
BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t ticks);
BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex);

typedef void *spi_device_handle_t;
#define SPI_TRANS_USE_TXDATA 4u
#define SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL (1u << 12)
typedef struct {
    uint32_t flags;
    size_t length;
    size_t rxlength;
    union { const void *tx_buffer; uint8_t tx_data[4]; };
    union { void *rx_buffer; uint8_t rx_data[4]; };
} spi_transaction_t;
esp_err_t spi_device_transmit(spi_device_handle_t device, spi_transaction_t *transaction);

typedef uint8_t esp_gatt_if_t;
#define ESP_GATT_IF_NONE 0xFFu
typedef enum {
    ESP_GATT_OK = 0, ESP_GATT_REQ_NOT_SUPPORTED = 6, ESP_GATT_INVALID_OFFSET = 7,
    ESP_GATT_INVALID_ATTR_LEN = 13, ESP_GATT_NO_RESOURCES = 0x80,
    ESP_GATT_BUSY = 0x84, ESP_GATT_CCC_CFG_ERR = 0xFD, ESP_GATT_OUT_OF_RANGE = 0xFF,
} esp_gatt_status_t;
typedef enum {
    ESP_GATTS_CONNECT_EVT, ESP_GATTS_DISCONNECT_EVT, ESP_GATTS_CONGEST_EVT,
    ESP_GATTS_WRITE_EVT, ESP_GATTS_READ_EVT, ESP_GATTS_EXEC_WRITE_EVT,
} esp_gatts_cb_event_t;
typedef union {
    struct { uint16_t conn_id; } connect;
    struct { uint16_t conn_id; } disconnect;
    struct { uint16_t conn_id; bool congested; } congest;
    struct {
        uint16_t conn_id, handle, offset, len;
        uint32_t trans_id;
        bool is_prep, need_rsp;
        uint8_t *value;
    } write;
    struct {
        uint16_t conn_id, handle, offset;
        uint32_t trans_id;
        bool need_rsp;
    } read;
    struct { uint16_t conn_id; uint32_t trans_id; } exec_write;
} esp_ble_gatts_cb_param_t;
typedef struct {
    struct { uint16_t handle, offset, len; uint8_t value[600]; } attr_value;
} esp_gatt_rsp_t;
uint16_t esp_ble_get_cur_sendable_packets_num(uint16_t conn_id);
esp_err_t esp_ble_gatts_send_indicate(esp_gatt_if_t gatts_if, uint16_t conn_id,
                                     uint16_t handle, uint16_t len, uint8_t *value,
                                     bool need_confirm);
esp_err_t esp_ble_gatts_send_response(esp_gatt_if_t gatts_if, uint16_t conn_id,
                                     uint32_t trans_id, esp_gatt_status_t status,
                                     esp_gatt_rsp_t *response);

#define ESP_LOGI(tag, ...) ((void)(tag))
#define ESP_LOGW(tag, ...) ((void)(tag))
