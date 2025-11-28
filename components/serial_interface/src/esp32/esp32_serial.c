#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "driver/uart.h"
#include "esp_err.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp32_serial.h"

#define RX_BUFFER_COUNT 10
#define RX_BUFFER_SIZE 512
#define UART_EVENT_QUEUE_SIZE 30
#define UART_STACK_SIZE 4096
#define UART_PATTERN_BYTE 0x00

typedef struct {
        uint8_t data[RX_BUFFER_SIZE];
        size_t size;
} rx_event_t;

static struct {
        uart_port_t port_num;
        QueueHandle_t uart_event_queue;
        QueueHandle_t rx_queue;
        QueueHandle_t free_buffer_queue;
        TaskHandle_t event_task_handle;
        rx_event_t buffer_pool[RX_BUFFER_COUNT];
        uint32_t uart_buffer_size;
        bool initialized;
} serial_ctx = {0};

static void init_buffer_pool() {
        serial_ctx.free_buffer_queue = xQueueCreate(RX_BUFFER_COUNT, sizeof(rx_event_t *));
        serial_ctx.rx_queue = xQueueCreate(RX_BUFFER_COUNT, sizeof(rx_event_t *));

        for (int i = 0; i < RX_BUFFER_COUNT; i++) {
                rx_event_t *buf = &serial_ctx.buffer_pool[i];
                xQueueSend(serial_ctx.free_buffer_queue, &buf, 0);
        }
}

static void uart_event_task(void *pvParameters) {
        uart_event_t event;
        rx_event_t *rx_buf = NULL;

        while (1) {
                // Wait for UART event
                if (xQueueReceive(serial_ctx.uart_event_queue, &event, portMAX_DELAY)) {
                        switch (event.type) {

                        case UART_PATTERN_DET: {
                                // COBS frame delimiter (0x00) detected - this is the primary path
                                int pos = uart_pattern_pop_pos(serial_ctx.port_num);

                                if (pos >= 0) {
                                        // Get a free buffer from pool
                                        if (xQueueReceive(serial_ctx.free_buffer_queue, &rx_buf, 0) == pdTRUE) {
                                                // Read exactly up to and including the delimiter position
                                                // This gives us one complete COBS frame
                                                int frame_len = pos + 1; // +1 to include the delimiter

                                                if (frame_len <= RX_BUFFER_SIZE) {
                                                        int len =
                                                            uart_read_bytes(serial_ctx.port_num, rx_buf->data, frame_len, 1);

                                                        if (len > 0) {
                                                                rx_buf->size = len;
                                                                // Send complete frame to application queue
                                                                if (xQueueSend(serial_ctx.rx_queue, &rx_buf, 0) != pdTRUE) {
                                                                        // Queue full, return buffer to pool
                                                                        xQueueSend(serial_ctx.free_buffer_queue, &rx_buf, 0);
                                                                }
                                                        } else {
                                                                // Read failed, return buffer
                                                                xQueueSend(serial_ctx.free_buffer_queue, &rx_buf, 0);
                                                        }
                                                } else {
                                                        // Frame too large for buffer - discard it
                                                        uart_flush_input(serial_ctx.port_num);
                                                        xQueueSend(serial_ctx.free_buffer_queue, &rx_buf, 0);
                                                }
                                        } else {
                                                // No free buffers - flush this frame to prevent blocking
                                                uint8_t dummy[256];
                                                int remaining = pos + 1;
                                                while (remaining > 0) {
                                                        int to_read = (remaining < 128) ? remaining : 128;
                                                        int read_len = uart_read_bytes(serial_ctx.port_num, dummy, to_read, 0);
                                                        if (read_len <= 0)
                                                                break;
                                                        remaining -= read_len;
                                                }
                                        }
                                } else {
                                        // Pattern queue empty (shouldn't normally happen)
                                        uart_pattern_queue_reset(serial_ctx.port_num, 20);
                                }
                                break;
                        }

                        case UART_DATA:
                                break;

                        case UART_FIFO_OVF:
                                // FIFO overflow - clear and reset
                                uart_flush_input(serial_ctx.port_num);
                                xQueueReset(serial_ctx.uart_event_queue);
                                uart_pattern_queue_reset(serial_ctx.port_num, 20);
                                break;

                        case UART_BUFFER_FULL:
                                // Ring buffer full - flush input
                                uart_flush_input(serial_ctx.port_num);
                                xQueueReset(serial_ctx.uart_event_queue);
                                uart_pattern_queue_reset(serial_ctx.port_num, 20);
                                break;

                        case UART_BREAK:
                                // Break signal detected - could indicate comm error
                                break;

                        case UART_PARITY_ERR:
                        case UART_FRAME_ERR:
                                // Communication errors - log or handle as needed
                                // For COBS, these are critical errors
                                break;

                        default:
                                break;
                        }
                }
        }
}

bool is_serial_initialized() { return serial_ctx.initialized; }

int serial_init(const serial_port_t port, const uint32_t baud_rate, const uint32_t timeout_ms,
                const uint32_t uart_buffer_size) {

        if (serial_ctx.initialized) {
                return ESP_OK;
        }

        uart_config_t uart_config = {
            .baud_rate = baud_rate,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };

        ESP_ERROR_CHECK(uart_param_config(port.port_num, &uart_config));
        ESP_ERROR_CHECK(uart_set_pin(port.port_num, port.tx, port.rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

        const int rx_buffer = uart_buffer_size;
        const int tx_buffer = uart_buffer_size;

        esp_err_t ret =
            uart_driver_install(port.port_num, rx_buffer, tx_buffer, UART_EVENT_QUEUE_SIZE, &serial_ctx.uart_event_queue, 0);
        if (ret != ESP_OK) {
                return ret;
        }

        uart_set_rx_full_threshold(port.port_num, 32);

        // For COBS pattern detection
        uart_enable_pattern_det_baud_intr(port.port_num, UART_PATTERN_BYTE, 1, 20, 0, 0);
        uart_pattern_queue_reset(port.port_num, 20);

        // Initialize buffer pool
        init_buffer_pool();

        // Save context
        serial_ctx.port_num = port.port_num;
        serial_ctx.uart_buffer_size = uart_buffer_size;
        serial_ctx.initialized = true;

        // Create event processing task with high priority
        BaseType_t task_created = xTaskCreate(uart_event_task, "uart_event_task", UART_STACK_SIZE, NULL,
                                              configMAX_PRIORITIES - 2, &serial_ctx.event_task_handle);

        if (task_created != pdPASS) {
                serial_deinit();
                return ESP_ERR_NO_MEM;
        }

        return ESP_OK;
}

int serial_deinit() {
        if (!serial_ctx.initialized) {
                return ESP_OK;
        }

        // Delete event task
        if (serial_ctx.event_task_handle) {
                vTaskDelete(serial_ctx.event_task_handle);
                serial_ctx.event_task_handle = NULL;
        }

        // Delete UART driver
        uart_driver_delete(serial_ctx.port_num);

        // Clean up queues
        if (serial_ctx.rx_queue) {
                vQueueDelete(serial_ctx.rx_queue);
                serial_ctx.rx_queue = NULL;
        }

        if (serial_ctx.free_buffer_queue) {
                vQueueDelete(serial_ctx.free_buffer_queue);
                serial_ctx.free_buffer_queue = NULL;
        }

        if (serial_ctx.uart_event_queue) {
                vQueueDelete(serial_ctx.uart_event_queue);
                serial_ctx.uart_event_queue = NULL;
        }

        serial_ctx.initialized = false;

        return ESP_OK;
}

ssize_t serial_tx(const uint8_t *data, size_t len) {
        if (!serial_ctx.initialized) {
                return -1;
        }

        int bytes_written = uart_write_bytes(serial_ctx.port_num, (const char *)data, len);
        return bytes_written;
}

ssize_t serial_rx(uint8_t *buffer, size_t max_len) {
        if (!serial_ctx.initialized) {
                return -1;
        }

        rx_event_t *evt;

        if (xQueueReceive(serial_ctx.rx_queue, &evt, 0) == pdTRUE) {
                size_t copy_len = (evt->size < max_len) ? evt->size : max_len;
                memcpy(buffer, evt->data, copy_len);

                xQueueSend(serial_ctx.free_buffer_queue, &evt, 0);
                return copy_len;
        }

        return 0;
}

int serial_available() {
        if (!serial_ctx.initialized) {
                return 0;
        }

        return uxQueueMessagesWaiting(serial_ctx.rx_queue);
}

int serial_tx_wait_done(uint32_t timeout_ms) {
        if (!serial_ctx.initialized) {
                return ESP_ERR_INVALID_STATE;
        }

        return uart_wait_tx_done(serial_ctx.port_num, pdMS_TO_TICKS(timeout_ms));
}

int serial_flush_rx() {
        if (!serial_ctx.initialized) {
                return ESP_ERR_INVALID_STATE;
        }

        uart_flush_input(serial_ctx.port_num);

        rx_event_t *evt;
        while (xQueueReceive(serial_ctx.rx_queue, &evt, 0) == pdTRUE) {
                xQueueSend(serial_ctx.free_buffer_queue, &evt, 0);
        }

        return ESP_OK;
}
