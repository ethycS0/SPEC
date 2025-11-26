#include "esp32_link.h"
#include "esp32_serial.h"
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

static subscriber_t *s_registry[MAX_MSG_TYPES] = {0};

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

bool register_subscription(SPEC_MESSAGE_Type type, message_callback_t callback, void *user_context) {
        if (type <= 0 || type >= MAX_MSG_TYPES) {
                return false;
        }

        if (s_registry[type] != NULL) {
                LOG_ERR("Subscription already exists for type %d", type);
                return false;
        }

        subscriber_t *new_sub = malloc(sizeof(subscriber_t));
        if (!new_sub) {
                return false;
        }

        new_sub->callback = callback;
        new_sub->user_context = user_context;

        s_registry[type] = new_sub;

        return true;
}

void unregister_subscription(SPEC_MESSAGE_Type type) {
        if (type <= 0 || type >= MAX_MSG_TYPES) {
                return;
        }

        if (s_registry[type] != NULL) {
                free(s_registry[type]);
                s_registry[type] = NULL;
        }
}

void subscriptions_spin_some(uint64_t timeout_ms) {
        TickType_t start_tick = xTaskGetTickCount();
        TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);

        uint32_t msg_count = 0;
        const uint32_t TIME_CHECK_INTERVAL = 10;

        while (serial_available() > 0) {
                uint8_t rx_packet_buffer[MAX_PACKET_SIZE];

                ssize_t len = serial_rx(rx_packet_buffer, MAX_PACKET_SIZE);
                if (len <= 0) {
                        break;
                }

                SPEC_MESSAGE container;
                memset(&container, 0, sizeof(SPEC_MESSAGE));

                spec_err_t err = spec_decode(&SPEC_MESSAGE_msg, &container, rx_packet_buffer, len);
                if (err != SPEC_SUCCESS) {
                        LOG_ERR("Decode failed: %d", err);
                        continue;
                }

                if (container.type <= 0 || container.type >= MAX_MSG_TYPES) {
                        LOG_ERR("Invalid type: %d", container.type);
                        continue;
                }

                subscriber_t *sub = s_registry[container.type];
                if (sub && sub->callback) {
                        sub->callback(&container, sub->user_context);
                } else {
                        LOG_ERR("No subscription for type %d", container.type);
                }

                if (++msg_count % TIME_CHECK_INTERVAL == 0) {
                        TickType_t elapsed_ticks = xTaskGetTickCount() - start_tick;
                        if (elapsed_ticks >= timeout_ticks) {
                                LOG_ERR("Processing budget exhausted");
                                break;
                        }
                }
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
