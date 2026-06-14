#include "encoder_main.h"
#include "bsp_main.h"
#include "common_config.h"

static int32_t g_zero_offset = 0;

static int32_t encoder_abs_i32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static int32_t encoder_normalize_mod(int32_t value, int32_t period)
{
    int32_t mod_value = value % period;

    if (mod_value < 0) {
        mod_value += period;
    }

    return mod_value;
}

static int32_t encoder_get_slot_center_count(uint8_t slot)
{
    int32_t numerator = ((int32_t)(slot - 1U) * TURNTABLE_ENCODER_COUNTS_PER_REV) + (TURNTABLE_SLOT_COUNT / 2U);

    return numerator / TURNTABLE_SLOT_COUNT;
}

void encoder_init(void)
{
    bsp_encoder_set_count(0);
    g_zero_offset = 0;
}

int32_t encoder_get_count(void)
{
    return bsp_encoder_get_count();
}

void encoder_clear_count(void)
{
    bsp_encoder_set_count(0);
}

void encoder_set_zero_offset(int32_t offset)
{
    g_zero_offset = offset;
}

void encoder_task_1ms(void)
{
}

int32_t encoder_get_relative_position(void)
{
    return bsp_encoder_get_count() - g_zero_offset;
}

int32_t encoder_get_speed(void)
{
    return 0;
}

uint8_t encoder_estimate_slot(bool *valid)
{
    int32_t position = encoder_get_relative_position();
    int32_t position_mod = encoder_normalize_mod(position, TURNTABLE_ENCODER_COUNTS_PER_REV);
    int32_t best_error = TURNTABLE_ENCODER_COUNTS_PER_REV;
    int32_t error;
    uint8_t best_slot = TURNTABLE_DEFAULT_SLOT;
    uint8_t slot;

    for (slot = 1U; slot <= TURNTABLE_SLOT_COUNT; ++slot) {
        error = position_mod - encoder_get_slot_center_count(slot);
        if (error > (TURNTABLE_ENCODER_COUNTS_PER_REV / 2L)) {
            error -= TURNTABLE_ENCODER_COUNTS_PER_REV;
        } else if (error < -(TURNTABLE_ENCODER_COUNTS_PER_REV / 2L)) {
            error += TURNTABLE_ENCODER_COUNTS_PER_REV;
        }

        error = encoder_abs_i32(error);
        if (error < best_error) {
            best_error = error;
            best_slot = slot;
        }
    }

    if (valid != 0) {
        *valid = (best_error <= TURNTABLE_POSITION_WINDOW_COUNTS);
    }

    return best_slot;
}
