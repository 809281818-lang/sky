#include "common_utils.h"
#include "common_config.h"

int32_t common_clamp_i32(int32_t value, int32_t min_value, int32_t max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

uint8_t common_wrap_slot(uint8_t slot)
{
    if (slot == 0U) {
        return TURNTABLE_DEFAULT_SLOT;
    }

    while (slot > TURNTABLE_SLOT_COUNT) {
        slot = (uint8_t)(slot - TURNTABLE_SLOT_COUNT);
    }

    return slot;
}
