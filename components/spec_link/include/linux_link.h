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

typedef void (*message_callback_t)(const SPEC_MESSAGE *msg, void *user_ctx);

// Subscriber structure
typedef struct {
        SPEC_MESSAGE_Type type;
        message_callback_t callback;
        void *user_context;
} subscriber_t;

bool initiate_session_master(const char *port_name, const uint32_t baud_rate);
bool initiate_session_slave(const char *port_name, const uint32_t baud_rate);

bool spec_publish(SPEC_MESSAGE *wrapper);
bool register_subscription(SPEC_MESSAGE_Type type, message_callback_t callback, void *user_context);
void unregister_subscription(SPEC_MESSAGE_Type type);
void subscriptions_spin_some(uint64_t timeout_ms);

#endif
