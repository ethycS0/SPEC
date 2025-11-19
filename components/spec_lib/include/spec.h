#ifndef SPEC_LIB
#define SPEC_LIB

#ifdef __cplusplus
extern "C" {
#endif

#include "pb.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef enum {
        SPEC_SUCCESS = 0,
        SPEC_ERROR_ENCODE = -1,
        SPEC_ERROR_DECODE = -2,
        SPEC_ERROR_CRC = -3,
        SPEC_ERROR_COBS = -4,
        SPEC_ERROR_BUFFER_TOO_SMALL = -5,
        SPEC_ERROR_INVALID_ARG = -6,
} spec_err_t;

int spec_encode(const pb_msgdesc_t *msg_desc, const void *msg_struct, uint8_t *output, size_t output_max, size_t *output_len);
int spec_decode(const pb_msgdesc_t *msg_desc, void *msg_struct, const uint8_t *input, size_t input_len);

#ifdef __cplusplus
}
#endif

#endif
