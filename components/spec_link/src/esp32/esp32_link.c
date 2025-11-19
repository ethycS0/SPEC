#include "esp32_link.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "spec.h"

#define TAG "spec_link"

#define UART_BUFFER_SIZE 1024
#define UART_TIMEOUT 100

#define RX_CBUF_SIZE 1024
#define SESSION_CREATION_DELAY 1000

uint8_t packet_buffer[MAX_PACKET_SIZE];

static QueueHandle_t s_queue_registry[MAX_MSG_TYPES] = {NULL};

spec_err_t g_spec_status;

connection_states_t current_state = {SESSION_DISCONNECTED};

typedef struct {
        uint8_t buffer[RX_CBUF_SIZE];
        volatile size_t head;
        volatile size_t tail;
} circular_buffer_t;
circular_buffer_t rx_cbuf;

struct _SPEC_INIT init_msg_tx;
struct _SPEC_INIT init_msg_rx;

static uint8_t tx_packet_buffer[MAX_PACKET_SIZE];

bool initiate_session_slave(serial_port_t port, uint32_t baud_rate) {
        if (current_state != SESSION_DISCONNECTED) {
                LOG_ERR("Session Already Active");
                return false;
        }

        int err = serial_init(port, baud_rate, UART_TIMEOUT, UART_BUFFER_SIZE);
        if (err != ESP_OK) {
                LOG_ERR("Serial Interface Error: %d", err);
                return false;
        }

        err = serial_flush_rx();
        if (err != ESP_OK) {
                LOG_ERR("RX/TX Flush Error, Deinitializing: %d", err);
                serial_deinit();
                return false;
        }

        uint8_t init_tx_buf[32];
        size_t len = 0;

        init_msg_tx.magic_no = SPEC_MAGIC_NO;
        init_msg_tx.session_id = esp_random();
        init_msg_tx.message = SESSION_INIT_ACK;

        LOG_OK("Serial Interface Initialized");

        while (current_state != SESSION_CONNECTED) {
                ssize_t packet_len = serial_rx(packet_buffer, MAX_PACKET_SIZE);

                if (packet_len > 0) {
                        {
                                LOG_ERR("Attempting to decode packet (%zd bytes):", packet_len);
                                char hex_str[packet_len * 3 + 1];
                                for (int j = 0; j < packet_len; j++) {
                                        sprintf(&hex_str[j * 3], "%02X ", packet_buffer[j]);
                                }
                                LOG_ERR("%s", hex_str);
                        }

                        spec_err_t status = spec_decode(&SPEC_INIT_msg, &init_msg_rx, packet_buffer, (size_t)packet_len);

                        if (status == SPEC_SUCCESS) {
                                if (init_msg_rx.magic_no == SPEC_MAGIC_NO && init_msg_rx.message == SESSION_INIT_REQ) {

                                        g_spec_status =
                                            spec_encode(&SPEC_INIT_msg, &init_msg_tx, init_tx_buf, sizeof(init_tx_buf), &len);

                                        if (g_spec_status != SPEC_SUCCESS) {
                                                LOG_ERR("SPEC Failed: %d", g_spec_status);
                                                vTaskDelay(pdMS_TO_TICKS(SESSION_CREATION_DELAY));
                                                continue;
                                        }

                                        serial_tx(init_tx_buf, len);
                                        current_state = SESSION_CONNECTED;
                                        LOG_OK("[%lu] Session Connection Attempt: %d", init_msg_rx.timestamp,
                                               init_msg_rx.session_id);

                                        break;

                                } else {
                                        LOG_ERR("Received valid packet, but not session REQ.");
                                }
                        } else {
                                LOG_ERR("SPEC Decode Failed: %d", status);
                        }
                }

                vTaskDelay(pdMS_TO_TICKS(SESSION_CREATION_DELAY));
        }

        return true;
}

QueueHandle_t register_subscription(SPEC_MESSAGE_Type type, size_t item_size, uint32_t queue_depth) {
        if (type <= 0 || type >= MAX_MSG_TYPES) {
                return NULL;
        }

        QueueHandle_t new_queue = xQueueCreate(queue_depth, item_size);
        if (new_queue) {
                s_queue_registry[type] = new_queue;
        }
        return new_queue;
}

void subscriptions_spin_some(uint8_t *packet_buffer, size_t length) {

        static SPEC_MESSAGE container;
        memset(&container, 0, sizeof(SPEC_MESSAGE));
        spec_err_t err = spec_decode(&SPEC_MESSAGE_msg, &container, packet_buffer, length);
        if (err != SPEC_SUCCESS) {
                LOG_ERR("Decode failed: %d", err);
                return;
        }

        QueueHandle_t target_queue = s_queue_registry[container.type];
        if (!target_queue) {
                LOG_ERR("No queue for type %d", container.type);
                return;
        }

        switch (container.which_payload) {
        case SPEC_MESSAGE_imu_tag:
                xQueueSend(target_queue, &container.payload.imu, 0);
                break;

        case SPEC_MESSAGE_cmd_vel_tag:
                xQueueSend(target_queue, &container.payload.cmd_vel, 0);
                break;

        default:
                LOG_ERR("Unknown which_payload: %d", container.which_payload);
                break;
        }
}

bool spec_publish(SPEC_MESSAGE *wrapper) {

        size_t len = 0;
        spec_err_t status = spec_encode(&SPEC_MESSAGE_msg, wrapper, tx_packet_buffer, sizeof(tx_packet_buffer), &len);
        if (status != SPEC_SUCCESS) {
                LOG_ERR("spec_encode failed: %d", status);
                return false;
        }

        int err = serial_tx(tx_packet_buffer, len);
        if (err == -1) {
                LOG_ERR("serial_tx failed: %d", err);
                return false;
        }

        return true;
}
