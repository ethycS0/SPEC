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

#define RX_CBUF_SIZE 4096
#define SESSION_CREATION_DELAY 1000000

static connection_states_t g_current_state = SESSION_DISCONNECTED;
static spec_err_t g_spec_status;

static uint8_t rx_buffer_data[RX_CBUF_SIZE];
static circular_buffer_t rx_cbuf = {.buffer = rx_buffer_data, .capacity = RX_CBUF_SIZE, .head = 0, .tail = 0};
static circular_buffer_t *s_registry[MAX_MSG_TYPES] = {0};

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
                                fprintf(stderr, "Failed packet data: ");
                                for (size_t j = 0; j < total_packet_len; j++) {
                                        fprintf(stderr, "%02X ", rx_packet_buffer[j]);
                                        if ((j + 1) % 16 == 0 && j != total_packet_len - 1) {
                                                fprintf(stderr, "\n                      ");
                                        }
                                }
                                fprintf(stderr, "\n");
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

static int subscription_put(circular_buffer_t *cbuf, const void *data, size_t size) {
        if (size > cbuf_free_space(cbuf)) {
                return -1;
        }

        size_t first_chunk = cbuf->capacity - cbuf->head;

        if (size > first_chunk) {
                memcpy(cbuf->buffer + cbuf->head, data, first_chunk);
                memcpy(cbuf->buffer, (uint8_t *)data + first_chunk, size - first_chunk);
        } else {
                memcpy(cbuf->buffer + cbuf->head, data, size);
        }

        cbuf->head = (cbuf->head + size) % cbuf->capacity;

        return 0;
}

int subscription_get(circular_buffer_t *cbuf, void *data, size_t size) {
        size_t available = (cbuf->head - cbuf->tail + cbuf->capacity) % cbuf->capacity;

        if (available < size) {
                return -1;
        }

        size_t first_chunk = cbuf->capacity - cbuf->tail;

        if (size > first_chunk) {
                memcpy(data, cbuf->buffer + cbuf->tail, first_chunk);
                memcpy((uint8_t *)data + first_chunk, cbuf->buffer, size - first_chunk);
        } else {
                memcpy(data, cbuf->buffer + cbuf->tail, size);
        }

        cbuf->tail = (cbuf->tail + size) % cbuf->capacity;

        return 0;
}

size_t subscription_available(const circular_buffer_t *cbuf) {
        return (cbuf->head - cbuf->tail + cbuf->capacity) % cbuf->capacity;
}

circular_buffer_t *register_subscription(SPEC_MESSAGE_Type type, size_t item_size, uint32_t queue_depth) {
        if (type <= 0 || type >= MAX_MSG_TYPES) {
                return NULL;
        }

        circular_buffer_t *new_cbuf = malloc(sizeof(circular_buffer_t));
        if (!new_cbuf)
                return NULL;

        size_t total_bytes = item_size * queue_depth;

        new_cbuf->buffer = malloc(total_bytes);
        if (!new_cbuf->buffer) {
                free(new_cbuf);
                return NULL;
        }

        new_cbuf->capacity = total_bytes;
        new_cbuf->head = 0;
        new_cbuf->tail = 0;

        s_registry[type] = new_cbuf;

        return new_cbuf;
}

void subscriptions_spin_some(void) {
        serial_fill_buffer();
        while (decode_packet(&SPEC_MESSAGE_msg, &container)) {
                circular_buffer_t *target_cbuf = s_registry[container.type];
                if (target_cbuf) {
                        switch (container.which_payload) {
                        case SPEC_MESSAGE_heartbeat_tag:
                                break;

                        case SPEC_MESSAGE_imu_tag:
                                subscription_put(target_cbuf, &container.payload.imu, sizeof(IMU));
                                break;

                        case SPEC_MESSAGE_cmd_vel_tag:
                                subscription_put(target_cbuf, &container.payload.cmd_vel, sizeof(CMD_VEL));
                                break;

                        default:
                                LOG_ERR("Unknown payload tag: %d", container.which_payload);
                                break;
                        }
                } else {
                        fprintf(stderr, "No subscription for type %d\n", container.type);
                }
                memset(&container, 0, sizeof(SPEC_MESSAGE));
        }
}
