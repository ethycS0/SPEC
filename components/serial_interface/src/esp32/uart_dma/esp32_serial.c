#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "driver/uart.h"
#include "driver/uhci.h"

#include "esp_err.h"

#include "esp32_serial.h"

typedef enum {
        UHCI_EVT_PARTIAL_DATA,
        UHCI_EVT_EOF,
} uhci_event_t;

#define RX_BUFFER_COUNT 10
#define RX_BUFFER_SIZE 512

typedef struct {
        uint8_t data[RX_BUFFER_SIZE];
        size_t size;
        uhci_event_t evt;
} rx_event_t;

static rx_event_t rx_buffer_pool[RX_BUFFER_COUNT];
static QueueHandle_t rx_queue;
static QueueHandle_t free_buffer_queue;
static uhci_controller_handle_t uhci_ctrl;
static uint8_t *rx_dma_buffer;

static void init_buffer_pool() {
        free_buffer_queue = xQueueCreate(RX_BUFFER_COUNT, sizeof(rx_event_t *));
        rx_queue = xQueueCreate(RX_BUFFER_COUNT, sizeof(rx_event_t *));

        for (int i = 0; i < RX_BUFFER_COUNT; i++) {
                rx_event_t *buf = &rx_buffer_pool[i];
                xQueueSend(free_buffer_queue, &buf, 0);
        }
}

IRAM_ATTR static bool uhci_rx_callback(uhci_controller_handle_t uhci_ctrl, const uhci_rx_event_data_t *edata, void *user_ctx) {
        BaseType_t xTaskWoken = pdFALSE;
        rx_event_t *evt;

        if (xQueueReceiveFromISR(free_buffer_queue, &evt, &xTaskWoken) != pdTRUE) {
                return xTaskWoken;
        }

        size_t copy_size = (edata->recv_size < RX_BUFFER_SIZE) ? edata->recv_size : RX_BUFFER_SIZE;
        memcpy(evt->data, edata->data, copy_size);
        evt->size = copy_size;
        evt->evt = edata->flags.totally_received ? UHCI_EVT_EOF : UHCI_EVT_PARTIAL_DATA;

        xQueueSendFromISR(rx_queue, &evt, &xTaskWoken);

        return xTaskWoken;
}

int serial_init(const serial_port_t port, const uint32_t baud_rate, const uint32_t timeout_ms,
                const uint32_t uart_buffer_size) {

        uart_config_t uart_config = {
            .baud_rate = baud_rate,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };

        ESP_ERROR_CHECK(uart_param_config(port.port_num, &uart_config));
        ESP_ERROR_CHECK(uart_set_pin(port.port_num, port.tx, port.rx, -1, -1));

        uhci_controller_config_t uhci_cfg = {
            .uart_port = port.port_num,
            .tx_trans_queue_depth = 30,
            .max_receive_internal_mem = uart_buffer_size,
            .max_transmit_size = uart_buffer_size,
            .dma_burst_size = 32,
            .rx_eof_flags.idle_eof = 1,
        };

        ESP_ERROR_CHECK(uhci_new_controller(&uhci_cfg, &uhci_ctrl));

        init_buffer_pool();

        uhci_event_callbacks_t cbs = {
            .on_rx_trans_event = uhci_rx_callback,
        };
        ESP_ERROR_CHECK(uhci_register_event_callbacks(uhci_ctrl, &cbs, NULL));

        rx_dma_buffer = malloc(uart_buffer_size);
        if (rx_dma_buffer == NULL) {
                return ESP_ERR_NO_MEM;
        }

        ESP_ERROR_CHECK(uhci_receive(uhci_ctrl, rx_dma_buffer, uart_buffer_size));

        return ESP_OK;
}

int serial_deinit() {
        if (uhci_ctrl) {
                uhci_del_controller(uhci_ctrl);
                uhci_ctrl = NULL;
        }

        if (rx_dma_buffer) {
                free(rx_dma_buffer);
                rx_dma_buffer = NULL;
        }

        if (rx_queue) {
                vQueueDelete(rx_queue);
                rx_queue = NULL;
        }

        if (free_buffer_queue) {
                vQueueDelete(free_buffer_queue);
                free_buffer_queue = NULL;
        }

        return ESP_OK;
}

ssize_t serial_tx(const uint8_t *data, size_t len) {
        esp_err_t errno = uhci_transmit(uhci_ctrl, data, len);
        return errno;
}

ssize_t serial_rx(uint8_t *buffer, size_t max_len) {
        rx_event_t *evt;

        if (xQueueReceive(rx_queue, &evt, pdMS_TO_TICKS(10)) == pdTRUE) {
                size_t copy_len = (evt->size < max_len) ? evt->size : max_len;
                memcpy(buffer, evt->data, copy_len);

                xQueueSend(free_buffer_queue, &evt, 0);

                return copy_len;
        }

        return -1;
}

int serial_available() { return uxQueueMessagesWaiting(rx_queue); }
