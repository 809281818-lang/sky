#ifndef COMMON_UTILS_H
#define COMMON_UTILS_H

#include <stdint.h>

int32_t common_clamp_i32(int32_t value, int32_t min_value, int32_t max_value);
uint8_t common_wrap_slot(uint8_t slot);

#endif
