#ifndef SERIAL_WRAPPER_H
#define SERIAL_WRAPPER_H

#ifdef IDF_TARGET
#include "esp32_serial.h"
#endif

#ifdef LINUX_TARGET
#include "linux_serial.h"
#endif

#endif // SERIAL_WRAPPER_H
