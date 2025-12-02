#include "esp32_link.h"
#include "esp32_serial.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "spec.h"

#define TAG "spec_link"

#define UART_BUFFER_SIZE 1024
#define UART_TIMEOUT 100

#define SESSION_CREATION_DELAY 1
#define SESSION_CREATION_TIMEOUT 200

static subscriber_t s_registry[MAX_MSG_TYPES] = {0};

spec_err_t g_spec_status;

volatile connection_states_t g_current_state = SESSION_DISCONNECTED;

static uint8_t tx_packet_buffer[MAX_PACKET_SIZE];
static uint8_t rx_packet_buffer[MAX_PACKET_SIZE];

static serial_port_t g_port;
static uint32_t g_baud_rate;
static uint32_t g_heartbeat_timeout;
static uint64_t last_heartbeat_sent;
static uint64_t last_heartbeat_recv;

static SemaphoreHandle_t tx_mutex = NULL;

static bool check_timeout(uint32_t timeout, uint64_t start_time, uint64_t current_time) {
        if (current_time <= start_time + timeout) {
                return false;
        }
        return true;
}

static uint64_t get_time_ms() {
        uint64_t time = esp_timer_get_time();
        return time / 1000;
}

static bool is_system_type(SPEC_MSG_Type type) { return (type == SPEC_MSG_Type__INIT || type == SPEC_MSG_Type__HEARTBEAT); }

static bool initiate_session_slave() {
        if (g_current_state != SESSION_DISCONNECTED) {
                LOG_ERR("Session Already Active");
                return false;
        }

        uint8_t tx_buffer[MAX_PACKET_SIZE];
        uint8_t rx_buffer[MAX_PACKET_SIZE];
        size_t len = 0;

        SPEC_MSG rx_container;
        SPEC_MSG tx_container;
        SPEC_INIT init_ack_payload;

        uint64_t start_time = get_time_ms();
        while (g_current_state != SESSION_CONNECTED) {
                if (check_timeout(SESSION_CREATION_TIMEOUT, start_time, get_time_ms())) {
                        return false;
                }

                memset(&rx_container, 0, sizeof(SPEC_MSG));
                memset(&tx_container, 0, sizeof(SPEC_MSG));
                memset(&init_ack_payload, 0, sizeof(SPEC_INIT));

                ssize_t packet_len = serial_rx(rx_buffer, MAX_PACKET_SIZE);

                if (packet_len > 0) {
                        spec_err_t status = spec_decode(&SPEC_MSG_msg, &rx_container, rx_buffer, (size_t)packet_len);

                        if (status != SPEC_SUCCESS) {
                                continue;
                        }

                        if (rx_container.type != SPEC_MSG_Type__INIT) {
                                continue;
                        }

                        if (rx_container.which_payload != SPEC_MSG_init_tag) {
                                continue;
                        }

                        SPEC_INIT *rx_init = &rx_container.payload.init;

                        if (rx_init->magic_no != SPEC_MAGIC_NO) {
                                continue;
                        }

                        if (rx_init->message == SESSION_INIT_REQ) {

                                init_ack_payload.magic_no = SPEC_MAGIC_NO;
                                init_ack_payload.session_id = esp_random();
                                init_ack_payload.timestamp = rx_init->timestamp;
                                init_ack_payload.message = SESSION_INIT_ACK;

                                tx_container.type = SPEC_MSG_Type__INIT;
                                tx_container.which_payload = SPEC_MSG_init_tag;
                                tx_container.payload.init = init_ack_payload;

                                if (xSemaphoreTake(tx_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
                                        LOG_ERR("TX mutex timeout");
                                        return false;
                                }

                                g_spec_status = spec_encode(&SPEC_MSG_msg, &tx_container, tx_buffer, sizeof(tx_buffer), &len);

                                if (g_spec_status != SPEC_SUCCESS) {
                                        LOG_ERR("SPEC Encode Failed: %d", g_spec_status);
                                        xSemaphoreGive(tx_mutex);
                                        vTaskDelay(pdMS_TO_TICKS(SESSION_CREATION_DELAY));
                                        continue;
                                }
                                LOG_OK("ACK encoded successfully, len=%zu", len);

                                int tx_result = serial_tx(tx_buffer, len);
                                LOG_OK("serial_tx returned: %d", tx_result);

                                if (tx_result < 0) {
                                        LOG_ERR("serial_tx FAILED: %d", tx_result);
                                } else {
                                        LOG_OK("ACK transmitted successfully, %d bytes", tx_result);
                                }

                                xSemaphoreGive(tx_mutex);

                                g_current_state = SESSION_CONNECTED;
                                last_heartbeat_sent = get_time_ms();
                                last_heartbeat_recv = get_time_ms();
                                LOG_OK("[%lu] Session Established. ID: %d", init_ack_payload.timestamp,
                                       init_ack_payload.session_id);
                                break;

                        } else if (rx_init->message == SESSION_RESET) {
                                g_current_state = SESSION_DISCONNECTED;
                                serial_flush_rx();
                                LOG_OK("Master requested Link Reset. Ready for Handshake.");
                                vTaskDelay(pdMS_TO_TICKS(100));
                        } else {
                                LOG_ERR("Received INIT, but unexpected message: %d", rx_init->message);
                        }
                }

                vTaskDelay(pdMS_TO_TICKS(SESSION_CREATION_DELAY));
        }

        return true;
}

void spec_slave_setup(serial_port_t port, const uint32_t baud_rate, const uint32_t heartbeat_timeout) {
        g_current_state = SESSION_DISCONNECTED;

        g_port = port;

        g_baud_rate = baud_rate;
        g_heartbeat_timeout = heartbeat_timeout;

        LOG_OK("Slave Setup.  Port: %d \tBaud Rate: %d", g_port.port_num, g_baud_rate);

        int err = serial_init(g_port, g_baud_rate, UART_TIMEOUT, UART_BUFFER_SIZE);
        if (err != ESP_OK) {
                LOG_ERR("Serial Interface Error: %d", err);
                return;
        }

        err = serial_flush_rx();
        if (err != ESP_OK) {
                LOG_ERR("RX/TX Flush Error, Deinitializing: %d", err);
                serial_deinit();
        }

        tx_mutex = xSemaphoreCreateMutex();

        LOG_OK("Serial Interface Initialized, Waiting for Master ...");
}

bool spec_publish(SPEC_MSG *wrapper) {
        if (g_current_state != SESSION_CONNECTED) {
                return false;
        }

        if (is_system_type(wrapper->type)) {
                return false;
        }

        size_t len = 0;

        if (xSemaphoreTake(tx_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
                LOG_ERR("TX mutex timeout");
                return false;
        }

        spec_err_t status = spec_encode(&SPEC_MSG_msg, wrapper, tx_packet_buffer, sizeof(tx_packet_buffer), &len);
        if (status != SPEC_SUCCESS) {
                LOG_ERR("spec_encode failed: %d", status);
                xSemaphoreGive(tx_mutex);
                return false;
        }

        int err = serial_tx(tx_packet_buffer, len);
        if (err == -1) {
                LOG_ERR("serial_tx failed: %d", err);
                xSemaphoreGive(tx_mutex);
                return false;
        }

        xSemaphoreGive(tx_mutex);

        return true;
}

bool register_subscription(SPEC_MSG_Type type, message_callback_t callback, void *user_context) {
        if (type <= 0 || type >= MAX_MSG_TYPES) {
                LOG_ERR("Invalid Type: %d", type);
                return false;
        }

        if (is_system_type(type)) {
                LOG_ERR("Cannot register user callback for System Type %d", type);
                return false;
        }

        if (s_registry[type].is_active == true) {
                LOG_ERR("Subscription already exists for type %d", type);
                return false;
        }

        if (callback == NULL) {
                LOG_ERR("Subscription Callback not provided");
                return false;
        }

        s_registry[type].callback = callback;
        s_registry[type].user_context = user_context;
        s_registry[type].is_active = true;

        return true;
}

void deregister_subscription(SPEC_MSG_Type type) {
        if (type <= 0 || type >= MAX_MSG_TYPES) {
                return;
        }

        if (is_system_type(type)) {
                LOG_ERR("Cannot unregister System Type %d", type);
                return;
        }

        if (s_registry[type].is_active == true) {
                s_registry[type].is_active = false;
                s_registry[type].callback = NULL;
                s_registry[type].user_context = NULL;
        }
}

static uint64_t send_heartbeat() {
        SPEC_MSG message;
        SPEC_HEARTBEAT heartbeat;
        size_t len;

        heartbeat.magic_no = SPEC_MAGIC_NO;
        heartbeat.timestamp = get_time_ms();

        message.type = SPEC_MSG_Type__HEARTBEAT;
        message.which_payload = SPEC_MSG_heartbeat_tag;
        message.payload.heartbeat = heartbeat;

        if (xSemaphoreTake(tx_mutex, pdMS_TO_TICKS(100)) != pdTRUE) {
                LOG_ERR("TX mutex timeout");
                return false;
        }

        spec_err_t err = spec_encode(&SPEC_MSG_msg, &message, tx_packet_buffer, sizeof(tx_packet_buffer), &len);

        if (err != SPEC_SUCCESS) {
                LOG_ERR("Failed to encode heartbeat: %d", err);
                xSemaphoreGive(tx_mutex);
                return 0;
        }

        if (!serial_tx(tx_packet_buffer, len)) {
                LOG_ERR("Failed to Send Heartbeat");
                xSemaphoreGive(tx_mutex);
                return 0;
        }

        xSemaphoreGive(tx_mutex);

        return heartbeat.timestamp;
}

static uint32_t g_consecutive_heartbeat_failures = 0;
#define MAX_HEARTBEAT_FAILURES 3
void spec_process(uint64_t processing_budget_ms) {
        if (g_current_state != SESSION_CONNECTED) {
                initiate_session_slave();
                return;
        }

        uint64_t current_time = get_time_ms();

        if (current_time >= last_heartbeat_sent + g_heartbeat_timeout) {
                uint64_t sent_time = send_heartbeat();

                if (sent_time != 0) {
                        last_heartbeat_sent = current_time;
                        g_consecutive_heartbeat_failures = 0;
                } else {
                        g_consecutive_heartbeat_failures++;
                        LOG_ERR("Heartbeat TX failed (attempt %u/%u)", g_consecutive_heartbeat_failures,
                                MAX_HEARTBEAT_FAILURES);

                        if (g_consecutive_heartbeat_failures >= MAX_HEARTBEAT_FAILURES) {
                                LOG_ERR("Max consecutive heartbeat failures reached. Link broken.");
                                g_current_state = SESSION_DISCONNECTED;
                                g_consecutive_heartbeat_failures = 0;
                                serial_flush_rx();
                                return;
                        }

                        last_heartbeat_sent = current_time;
                }
        }

        if (current_time > last_heartbeat_recv + (g_heartbeat_timeout * 5 / 2)) {
                LOG_ERR("Heartbeat RX timeout. Remote is dead.");
                g_current_state = SESSION_DISCONNECTED;
                g_consecutive_heartbeat_failures = 0;
                serial_flush_rx();
                return;
        }

        SPEC_MSG container;

        uint64_t loop_start_time = get_time_ms();

        while (serial_available() > 0) {
                ssize_t len = serial_rx(rx_packet_buffer, MAX_PACKET_SIZE);
                if (len <= 0) {
                        break;
                }

                memset(&container, 0, sizeof(SPEC_MSG));

                spec_err_t err = spec_decode(&SPEC_MSG_msg, &container, rx_packet_buffer, len);
                if (err != SPEC_SUCCESS) {
                        LOG_ERR("Decode failed: %d", err);
                        continue;
                }

                if (container.type == SPEC_MSG_Type__INIT && container.payload.init.message == SESSION_RESET) {
                        LOG_OK("RESET received. Terminating Session.");
                        g_current_state = SESSION_DISCONNECTED;
                        serial_flush_rx();
                        return;
                } else if (container.type == SPEC_MSG_Type__HEARTBEAT) {
                        last_heartbeat_recv = get_time_ms();
                        g_consecutive_heartbeat_failures = 0;
                } else if (container.type > 0 && container.type < MAX_MSG_TYPES) {
                        subscriber_t sub = s_registry[container.type];
                        if (sub.is_active) {
                                sub.callback(&container, sub.user_context);
                        } else {
                                LOG_ERR("No subscription for type %d", container.type);
                        }
                } else {
                        LOG_ERR("Invalid message type: %d", container.type);
                }

                if (get_time_ms() - loop_start_time >= processing_budget_ms) {
                        break;
                }
        }
}
