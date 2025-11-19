#ifndef COMMON_LINK_H
#define COMMON_LINK_H

#define SPEC_MAGIC_NO 0x53504543

enum {
        SESSION_INIT_REQ,
        SESSION_INIT_ACK,
};

typedef enum { SESSION_CONNECTED, SESSION_RECONNECTING, SESSION_DISCONNECTED } connection_states_t;

#endif
