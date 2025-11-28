#include "linux_serial.h"
#define LINUX_TARGET

#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <common.h>
#include <config.h>
#include <serial_interface.h>
#include <spec.h>

#include "linux_link.h"

#define RX_CBUF_SIZE 8192
#define SESSION_CREATION_DELAY 1000
#define SESSION_CREATION_TIMEOUT 200

typedef struct {
        uint8_t *buffer;
        size_t capacity;
        volatile size_t head;
        volatile size_t tail;
} circular_buffer_t;

static connection_states_t g_current_state = SESSION_DISCONNECTED;
static spec_err_t g_spec_status;

static uint8_t rx_buffer_data[RX_CBUF_SIZE];
static circular_buffer_t rx_cbuf = {.buffer = rx_buffer_data, .capacity = RX_CBUF_SIZE, .head = 0, .tail = 0};
subscriber_t s_registry[MAX_MSG_TYPES] = {0};

static uint8_t rx_packet_buffer[MAX_PACKET_SIZE];
static uint8_t tx_packet_buffer[MAX_PACKET_SIZE];

static char *g_port_name;
static uint32_t g_baud_rate;
static uint32_t g_heartbeat_timeout;
static uint64_t last_heartbeat_sent;
static uint64_t last_heartbeat_recv;

static bool is_system_type(SPEC_MSG_Type type) { return (type == SPEC_MSG_Type__INIT || type == SPEC_MSG_Type__HEARTBEAT); }

static size_t cbuf_free_space(const circular_buffer_t *cbuf) {
        size_t head = cbuf->head;
        size_t tail = cbuf->tail;

        if (head >= tail) {
                size_t cap = cbuf->capacity;
                return (cap - head) + tail - 1;
        } else {
                return (tail - head) - 1;
        }
}

static bool check_timeout(uint32_t timeout, uint64_t start_time, uint64_t current_time) {
        if (current_time <= start_time + timeout) {
                return false;
        }
        return true;
}

static uint64_t get_time_ms() {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);

        return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

static void serial_fill_buffer() {
        int bytes_available = serial_available();
        if (bytes_available <= 0) {
                return;
        }

        size_t free_space = cbuf_free_space(&rx_cbuf);
        if (free_space == 0) {
                LOG_ERR("Circular buffer overflow! Dropping data.");
                return;
        }

        size_t bytes_to_read = (bytes_available > free_space) ? free_space : bytes_available;
        size_t contiguous_len_to_end = RX_CBUF_SIZE - rx_cbuf.head;

        if (bytes_to_read <= contiguous_len_to_end) {
                int bytes_read = serial_rx(&rx_cbuf.buffer[rx_cbuf.head], bytes_to_read);
                if (bytes_read > 0) {
                        rx_cbuf.head = (rx_cbuf.head + bytes_read) % RX_CBUF_SIZE;
                } else if (bytes_read < 0) {
                        LOG_ERR("Serial RX error: %d", errno);
                }
        } else {
                int bytes_read = serial_rx(&rx_cbuf.buffer[rx_cbuf.head], contiguous_len_to_end);

                if (bytes_read > 0) {
                        rx_cbuf.head = (rx_cbuf.head + bytes_read) % RX_CBUF_SIZE;
                } else if (bytes_read < 0) {
                        LOG_ERR("Serial RX error: %d", errno);
                }
        }
}

static bool decode_packet(const pb_msgdesc_t *fields, void *msg_out) {
        size_t scan_idx = rx_cbuf.tail;
        size_t payload_len;

        while (scan_idx != rx_cbuf.head) {
                if (rx_cbuf.buffer[scan_idx] == 0x00) {
                        payload_len = (scan_idx - rx_cbuf.tail + RX_CBUF_SIZE) % RX_CBUF_SIZE;

                        size_t total_packet_len = payload_len + 1;
                        if (payload_len == 0) {
                                rx_cbuf.tail = (rx_cbuf.tail + 1) % RX_CBUF_SIZE;
                                scan_idx = rx_cbuf.tail;
                                continue;
                        }

                        if (total_packet_len > MAX_PACKET_SIZE) {
                                LOG_ERR("Dropping oversized packet. Size: %zu", total_packet_len);
                                rx_cbuf.tail = (scan_idx + 1) % RX_CBUF_SIZE;
                                scan_idx = rx_cbuf.tail;
                                continue;
                        }

                        size_t i = 0;
                        size_t temp_tail = rx_cbuf.tail;
                        while (i < total_packet_len) {
                                rx_packet_buffer[i++] = rx_cbuf.buffer[temp_tail];
                                temp_tail = (temp_tail + 1) % RX_CBUF_SIZE;
                        }

                        spec_err_t status = spec_decode(fields, msg_out, rx_packet_buffer, total_packet_len);

                        rx_cbuf.tail = (scan_idx + 1) % RX_CBUF_SIZE;

                        if (status == SPEC_SUCCESS) {
                                return true;
                        } else {
                                LOG_ERR("SPEC Decode Failed: %d, Packet len: %zu", status, total_packet_len);

                                scan_idx = rx_cbuf.tail;
                                continue;
                        }
                }

                scan_idx = (scan_idx + 1) % RX_CBUF_SIZE;

                size_t scanned_len = (scan_idx - rx_cbuf.tail + RX_CBUF_SIZE) % RX_CBUF_SIZE;
                if (scanned_len >= MAX_PACKET_SIZE) {
                        LOG_ERR("Dumping %zu bytes of non-terminated noise.", scanned_len);
                        rx_cbuf.tail = scan_idx;
                }
        }

        return false;
}

static bool initiate_session_master() {
        g_current_state = SESSION_DISCONNECTED;

        if (g_baud_rate == 0 || g_port_name == NULL) {
                LOG_ERR("Please Setup Master Connection");
                return false;
        }

        if (is_serial_initialized()) {
                serial_deinit();
        }

        if (serial_init(g_port_name, g_baud_rate, SPEC_LINK_TIMEOUT) != 0) {
                LOG_ERR("Serial Interface Error: %d", errno);
                return false;
        }

        if (serial_flush_rx() == -1 || serial_flush_tx() == -1) {
                LOG_ERR("RX/TX Flush Error, Deinitializing: %d", errno);
                serial_deinit();
                return false;
        }

        SPEC_INIT init_msg_tx;
        SPEC_MSG container;

        size_t len = 0;

        memset(&container, 0, sizeof(SPEC_MSG));
        memset(&init_msg_tx, 0, sizeof(SPEC_INIT));

        init_msg_tx.magic_no = SPEC_MAGIC_NO;
        init_msg_tx.session_id = 0;
        init_msg_tx.message = SESSION_RESET;
        init_msg_tx.timestamp = time(NULL);

        container.payload.init = init_msg_tx;
        container.which_payload = SPEC_MSG_init_tag;
        container.type = SPEC_MSG_Type__INIT;

        g_spec_status = spec_encode(&SPEC_MSG_msg, &container, tx_packet_buffer, sizeof(tx_packet_buffer), &len);

        if (g_spec_status != SPEC_SUCCESS) {
                LOG_ERR("RESET Packet encoder failed");
                return false;
        }

        serial_tx(tx_packet_buffer, len);

        usleep(1000);
        serial_flush_rx();

        init_msg_tx.magic_no = SPEC_MAGIC_NO;
        init_msg_tx.session_id = rand();
        init_msg_tx.message = SESSION_INIT_REQ;

        uint64_t start_time = get_time_ms();

        while (g_current_state != SESSION_CONNECTED) {
                if (check_timeout(SESSION_CREATION_TIMEOUT, start_time, get_time_ms())) {
                        return false;
                }

                init_msg_tx.timestamp = time(NULL);
                container.payload.init = init_msg_tx;
                container.which_payload = SPEC_MSG_init_tag;
                container.type = SPEC_MSG_Type__INIT;

                g_spec_status = spec_encode(&SPEC_MSG_msg, &container, tx_packet_buffer, sizeof(tx_packet_buffer), &len);

                if (g_spec_status != SPEC_SUCCESS) {
                        LOG_ERR("SPEC Failed: %d", g_spec_status);
                        usleep(SESSION_CREATION_DELAY);
                        continue;
                }

                if (!serial_tx(tx_packet_buffer, len)) {
                        LOG_ERR("Serial TX: %d", errno);
                        usleep(SESSION_CREATION_DELAY);
                        continue;
                }
                usleep(10000);

                serial_fill_buffer();

                memset(&container, 0, sizeof(SPEC_MSG));

                while (decode_packet(&SPEC_MSG_msg, &container)) {
                        if (check_timeout(SESSION_CREATION_TIMEOUT, start_time, get_time_ms())) {
                                return false;
                        }

                        if (container.which_payload == SPEC_MSG_init_tag) {
                                if (container.payload.init.magic_no == SPEC_MAGIC_NO &&
                                    container.payload.init.message == SESSION_INIT_ACK) {
                                        g_current_state = SESSION_CONNECTED;
                                        LOG_OK("[%lu] Session Initialized: %d", container.payload.init.timestamp,
                                               container.payload.init.session_id);
                                        break;
                                } else {
                                        LOG_ERR("Received valid INIT packet, but not session ACK.");
                                }
                        } else {
                                LOG_ERR("Received valid packet, but wrong type (not INIT). Tag: %d", container.which_payload);
                        }

                        memset(&container, 0, sizeof(SPEC_MSG));
                }

                if (g_current_state == SESSION_CONNECTED) {
                        last_heartbeat_sent = get_time_ms();
                        last_heartbeat_recv = get_time_ms();
                        break;
                }

                serial_flush_rx();
                usleep(SESSION_CREATION_DELAY);
        }

        return true;
}

void spec_master_setup(const char *port_name, const uint32_t baud_rate, const uint32_t heartbeat_timeout) {
        g_current_state = SESSION_DISCONNECTED;

        if (g_port_name != NULL) {
                free(g_port_name);
        }

        g_port_name = strdup(port_name);
        if (g_port_name == NULL) {
                LOG_ERR("Port Name Allocation Failed");
                return;
        }

        g_baud_rate = baud_rate;
        g_heartbeat_timeout = heartbeat_timeout;
        srand(time(NULL));

        LOG_OK("Master Setup.  Port: %s \tBaud Rate: %d", g_port_name, g_baud_rate);
}

bool spec_publish(SPEC_MSG *wrapper) {
        if (g_current_state != SESSION_CONNECTED) {
                return false;
        }

        if (is_system_type(wrapper->type)) {
                return false;
        }

        size_t len = 0;
        spec_err_t status = spec_encode(&SPEC_MSG_msg, wrapper, tx_packet_buffer, sizeof(tx_packet_buffer), &len);
        if (status != SPEC_SUCCESS) {
                LOG_ERR("spec_encode failed: %d", status);
                return false;
        }

        if (!serial_tx(tx_packet_buffer, len)) {
                LOG_ERR("serial_tx failed: %d", errno);
                return false;
        }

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

        spec_err_t err = spec_encode(&SPEC_MSG_msg, &message, tx_packet_buffer, sizeof(tx_packet_buffer), &len);

        if (err != SPEC_SUCCESS) {
                LOG_ERR("Failed to encode heartbeat: %d", err);
                return 0;
        }

        if (!serial_tx(tx_packet_buffer, len)) {
                LOG_ERR("Failed to Send Heartbeat");
                return 0;
        }

        return heartbeat.timestamp;
}

static uint32_t g_consecutive_heartbeat_failures = 0;
#define MAX_HEARTBEAT_FAILURES 3
void spec_process(uint64_t processing_budget_ms) {
        if (g_current_state != SESSION_CONNECTED) {
                initiate_session_master();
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
                                serial_flush_tx();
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
                serial_flush_tx();
                serial_flush_rx();
                return;
        }

        SPEC_MSG container;
        serial_fill_buffer();

        uint64_t loop_start_time = get_time_ms();
        memset(&container, 0, sizeof(SPEC_MSG));

        while (decode_packet(&SPEC_MSG_msg, &container)) {

                if (container.type == SPEC_MSG_Type__INIT && container.payload.init.message == SESSION_RESET) {
                        LOG_OK("RESET received. Terminating Session.");
                        g_current_state = SESSION_DISCONNECTED;
                        serial_flush_tx();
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

                memset(&container, 0, sizeof(SPEC_MSG));
                if (get_time_ms() - loop_start_time >= processing_budget_ms) {
                        break;
                }
        }
}
