#ifndef COMMON_LINK_H
#define COMMON_LINK_H

#include "session_messages.pb.h"

#define SPEC_MAGIC_NO 0x53504543

enum { SESSION_INIT_REQ, SESSION_INIT_ACK, SESSION_RESET };
typedef enum { SESSION_CONNECTED, SESSION_RECONNECTING, SESSION_DISCONNECTED } connection_states_t;

typedef void (*message_callback_t)(const SPEC_MSG *msg, void *user_ctx);

typedef struct {
        bool is_active;
        message_callback_t callback;
        void *user_context;
} subscriber_t;

#endif
