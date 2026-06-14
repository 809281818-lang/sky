#ifndef COMMON_ERROR_H
#define COMMON_ERROR_H

typedef enum {
    ERR_SLOT_INVALID = 0,
    ERR_DATA = 2,
    ERR_COMMAND = 3,
    ERR_PASSWORD = 4,
    ERR_PERMISSION = 5,
    ERR_CHECKSUM = 6,
    ERR_END_FLAG = 7,
    ERR_BUSY = 9,
    ERR_TIMEOUT = 10,
    ERR_OTHER = 11
} system_error_t;

#endif
