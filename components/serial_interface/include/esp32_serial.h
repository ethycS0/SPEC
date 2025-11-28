#ifndef ESP32_SERIAL_WRAPPER_H
#define ESP32_SERIAL_WRAPPER_H

#include "driver/uart.h"
#include <stdint.h>
#include <stdlib.h>
#include <unistd.h>

typedef struct {
        uart_port_t port_num;
        int rx;
        int tx;
} serial_port_t;

bool is_serial_initialized();
int serial_init(const serial_port_t port, const uint32_t baud_rate, const uint32_t timeout_ms, const uint32_t uart_buffer_size);
int serial_deinit();
ssize_t serial_tx(const uint8_t *data, size_t len);
ssize_t serial_rx(uint8_t *buffer, size_t max_len);
int serial_available();
int serial_tx_wait_done(uint32_t timeout_ms);
int serial_flush_rx();

#endif
