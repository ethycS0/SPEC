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
#define SESSION_CREATION_DELAY 1000000

static connection_states_t g_current_state = SESSION_DISCONNECTED;
static spec_err_t g_spec_status;

static uint8_t rx_buffer_data[RX_CBUF_SIZE];
static circular_buffer_t rx_cbuf = {.buffer = rx_buffer_data, .capacity = RX_CBUF_SIZE, .head = 0, .tail = 0};
static subscriber_t *s_registry[MAX_MSG_TYPES] = {0};

static uint8_t rx_packet_buffer[MAX_PACKET_SIZE];
static uint8_t tx_packet_buffer[MAX_PACKET_SIZE];

static SPEC_INIT init_msg_tx;
static SPEC_INIT init_msg_rx;
static SPEC_MESSAGE container;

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
                size_t len1 = contiguous_len_to_end;
                int bytes_read_1 = serial_rx(&rx_cbuf.buffer[rx_cbuf.head], len1);

                if (bytes_read_1 <= 0) {
                        LOG_ERR("Serial RX error: %d", errno);
                }

                rx_cbuf.head = (rx_cbuf.head + bytes_read_1) % RX_CBUF_SIZE;
                size_t bytes_remaining = bytes_to_read - bytes_read_1;

                if (bytes_read_1 == len1 && bytes_remaining > 0) {
                        int bytes_read_2 = serial_rx(&rx_cbuf.buffer[0], bytes_remaining);

                        if (bytes_read_2 > 0) {
                                rx_cbuf.head = (rx_cbuf.head + bytes_read_2) % RX_CBUF_SIZE;
                        } else if (bytes_read_2 < 0) {
                                LOG_ERR("Serial RX error: %d", errno);
                        }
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

bool initiate_session_master(const char *port_name, const uint32_t baud_rate) {
        if (g_current_state != SESSION_DISCONNECTED) {
                LOG_ERR("Session Already Active");
                return false;
        }

        if (serial_init(port_name, baud_rate, SPEC_LINK_TIMEOUT) != 0) {
                LOG_ERR("Serial Interface Error: %d", errno);
                return false;
        }

        if (serial_flush_rx() == -1 || serial_flush_tx() == -1) {
                LOG_ERR("RX/TX Flush Error, Deinitializing: %d", errno);
                serial_deinit();
                return false;
        }

        LOG_OK("Serial Interface Initialized");
        srand(time(NULL));

        size_t len = 0;

        init_msg_tx.magic_no = SPEC_MAGIC_NO;
        init_msg_tx.session_id = rand();
        init_msg_tx.message = SESSION_INIT_REQ;

        while (g_current_state != SESSION_CONNECTED) {
                init_msg_tx.timestamp = time(NULL);
                g_spec_status = spec_encode(&SPEC_INIT_msg, &init_msg_tx, tx_packet_buffer, sizeof(tx_packet_buffer), &len);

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

                serial_fill_buffer();

                while (decode_packet(&SPEC_INIT_msg, &init_msg_rx)) {
                        if (init_msg_rx.magic_no == SPEC_MAGIC_NO && init_msg_rx.message == SESSION_INIT_ACK) {
                                g_current_state = SESSION_CONNECTED;
                                LOG_OK("[%lu] Session Initialized: %d", init_msg_rx.timestamp, init_msg_rx.session_id);
                                break;
                        } else {
                                LOG_ERR("Received valid packet, but not session ACK.");
                        }
                }

                usleep(SESSION_CREATION_DELAY);
        }

        return true;
}

bool initiate_session_slave(const char *port_name, const uint32_t baud_rate) {
        if (g_current_state != SESSION_DISCONNECTED) {
                LOG_ERR("Session Already Active");
                return false;
        }

        if (!serial_init(port_name, baud_rate, SPEC_LINK_TIMEOUT)) {
                LOG_ERR("Serial Interface Error: %d", errno);
                return false;
        }

        if (serial_flush_rx() == -1 || serial_flush_tx() == -1) {
                LOG_ERR("RX/TX Flush Error, Deinitializing: %d", errno);
                serial_deinit();
                return false;
        }

        size_t len = 0;
        srand(time(NULL));

        init_msg_tx.magic_no = SPEC_MAGIC_NO;
        init_msg_tx.session_id = rand();
        init_msg_tx.message = SESSION_INIT_ACK;

        LOG_OK("Serial Interface Initialized");
        while (g_current_state != SESSION_CONNECTED) {
                serial_fill_buffer();

                while (decode_packet(&SPEC_INIT_msg, &init_msg_rx)) {
                        if (init_msg_rx.magic_no == SPEC_MAGIC_NO && init_msg_rx.message == SESSION_INIT_REQ) {
                                g_spec_status =
                                    spec_encode(&SPEC_INIT_msg, &init_msg_tx, tx_packet_buffer, sizeof(tx_packet_buffer), &len);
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

                                g_current_state = SESSION_CONNECTED;
                                LOG_OK("[%lu] Session Connection Attempt: %d", init_msg_rx.timestamp, init_msg_rx.session_id);

                                break;
                        } else {
                                LOG_ERR("Received valid packet, but not session REQ.");
                        }
                }

                usleep(SESSION_CREATION_DELAY);
        }

        return true;
}

bool spec_publish(SPEC_MESSAGE *wrapper) {

        size_t len = 0;
        spec_err_t status = spec_encode(&SPEC_MESSAGE_msg, wrapper, tx_packet_buffer, sizeof(tx_packet_buffer), &len);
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

        new_sub->type = type;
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
        struct timespec start_time, current_time;
        clock_gettime(CLOCK_MONOTONIC, &start_time);

        serial_fill_buffer();

        while (decode_packet(&SPEC_MESSAGE_msg, &container)) {
                if (container.type <= 0 || container.type >= MAX_MSG_TYPES) {
                        LOG_ERR("Invalid message type: %d", container.type);
                        memset(&container, 0, sizeof(SPEC_MESSAGE));
                        continue;
                }

                subscriber_t *sub = s_registry[container.type];
                if (sub && sub->callback) {
                        sub->callback(&container, sub->user_context);
                } else if (!sub) {
                        LOG_ERR("No subscription for type %d", container.type);
                }

                memset(&container, 0, sizeof(SPEC_MESSAGE));

                clock_gettime(CLOCK_MONOTONIC, &current_time);
                uint64_t elapsed_ms = (uint64_t)(current_time.tv_sec - start_time.tv_sec) * 1000 +
                                      (current_time.tv_nsec - start_time.tv_nsec) / 1000000;

                if (elapsed_ms >= timeout_ms) {
                        LOG_ERR("Processing budget exhausted (%lu ms), %zu messages remain", elapsed_ms,
                                (rx_cbuf.head - rx_cbuf.tail + RX_CBUF_SIZE) % RX_CBUF_SIZE);
                        break;
                }
        }
}
