#ifndef LINUX_LINK_H
#define LINUX_LINK_H

#define DEBUG

#ifdef DEBUG
#define LOG_ERR(fmt, ...) fprintf(stderr, "[ERR] %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__)
#define LOG_OK(fmt, ...) fprintf(stdout, "[OK] %s:%d: " fmt "\n", __FILE__, __LINE__, ##__VA_ARGS__)
#else
#define LOG_ERR(fmt, ...) ((void)0)
#define LOG_OK(fmt, ...) ((void)0)
#endif

#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>

#include "common.h"
#include "config.h"

#include "session_messages.pb.h"
#include "user_messages.pb.h"

void spec_master_setup(const char *port_name, const uint32_t baud_rate, const uint32_t heartbeat_timeout);

bool spec_publish(SPEC_MSG *wrapper);

bool register_subscription(SPEC_MSG_Type type, message_callback_t callback, void *user_context);
void deregister_subscription(SPEC_MSG_Type type);

void spec_process(uint64_t processing_budget_ms);

#endif
