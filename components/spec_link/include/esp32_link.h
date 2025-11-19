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

bool initiate_session_slave(serial_port_t port, uint32_t baud_rate);
QueueHandle_t register_subscription(SPEC_MESSAGE_Type type, size_t item_size, uint32_t queue_depth);
bool spec_publish(SPEC_MESSAGE *wrapper);
void subscriptions_spin_some(uint8_t *packet_buffer, size_t length);

#endif
