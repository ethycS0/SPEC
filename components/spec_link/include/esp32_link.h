#ifndef ESP32_LINK_H
#define ESP32_LINK_H

#include "common.h"
#include "config.h"

#define DEBUG

#ifdef DEBUG
#define LOG_ERR(fmt, ...) ESP_LOGE(TAG, fmt, ##__VA_ARGS__)
#define LOG_OK(fmt, ...) ESP_LOGI(TAG, fmt, ##__VA_ARGS__)
#define LOG_DBG(fmt, ...) ESP_LOGW(TAG, fmt, ##__VA_ARGS__)
#else
#define LOG_ERR(fmt, ...) ((void)0)
#define LOG_OK(fmt, ...) ((void)0)
#endif

#define IDF_TARGET
#include "serial_interface.h"

#include "esp_log.h"
#include "freertos/queue.h"
#include "session_messages.pb.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*message_callback_t)(const SPEC_MESSAGE *msg, void *user_ctx);

typedef struct {
        message_callback_t callback;
        void *user_context;
} subscriber_t;

bool initiate_session_slave(serial_port_t port, uint32_t baud_rate);
bool spec_publish(SPEC_MESSAGE *wrapper);
bool register_subscription(SPEC_MESSAGE_Type type, message_callback_t callback, void *user_context);
void unregister_subscription(SPEC_MESSAGE_Type type);
void subscriptions_spin_some(uint64_t timeout_ms);

#endif
