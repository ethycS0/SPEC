#ifndef ESP32_LINK_H
#define ESP32_LINK_H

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

#include "common.h"
#include "config.h"

#include "session_messages.pb.h"
#include "user_messages.pb.h"

#include "serial_interface.h"

#include "esp_log.h"
#include "freertos/queue.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void spec_slave_setup(serial_port_t port, const uint32_t baud_rate, const uint32_t heartbeat_timeout);

bool spec_publish(SPEC_MSG *wrapper);

bool register_subscription(SPEC_MSG_Type type, message_callback_t callback, void *user_context);
void deregister_subscription(SPEC_MSG_Type type);

void spec_process(uint64_t processing_budget_ms);

#endif
