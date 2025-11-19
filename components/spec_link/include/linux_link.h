#ifndef LINUX_LINK_H
#define LINUX_LINK_H

#include "common.h"
#include "config.h"

#ifdef DEBUG
#define LOG_ERR(fmt, ...) fprintf(stderr, "[ERR] %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__)
#define LOG_OK(fmt, ...) fprintf(stdout, "[OK] %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__)
#else
#define LOG_ERR(fmt, ...) ((void)0)
#define LOG_OK(fmt, ...) ((void)0)
#endif

#include "session_messages.pb.h"
#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>

#include "session_messages.pb.h"

typedef struct {
        uint8_t *buffer;
        size_t capacity;
        volatile size_t head;
        volatile size_t tail;
} circular_buffer_t;

bool initiate_session_master(const char *port_name, const uint32_t baud_rate);
bool initiate_session_slave(const char *port_name, const uint32_t baud_rate);

bool spec_publish(SPEC_MESSAGE *wrapper);
void subscriptions_spin_some(void);
circular_buffer_t *register_subscription(SPEC_MESSAGE_Type type, size_t item_size, uint32_t queue_depth);
size_t subscription_available(const circular_buffer_t *cbuf);
int subscription_get(circular_buffer_t *cbuf, void *data, size_t size);

#endif
