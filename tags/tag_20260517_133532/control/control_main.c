#include "control_main.h"
#include "common_config.h"
#include "common_utils.h"
#include "encoder_main.h"
#include "motor_main.h"

static uint8_t g_target_slot = TURNTABLE_DEFAULT_SLOT;
static int32_t g_target_position = 0;
static bool g_move_active = false;
static bool g_hold_active = false;
static bool g_target_reached_event = false;
static uint8_t g_reach_stable_count = 0U;

static int32_t control_abs_i32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static int32_t control_normalize_mod(int32_t value, int32_t period)
{
    int32_t mod_value = value % period;

    if (mod_value < 0) {
        mod_value += period;
    }

    return mod_value;
}

static int32_t control_get_slot_center_count(uint8_t slot)
{
    int32_t numerator = ((int32_t)(slot - 1U) * TURNTABLE_ENCODER_COUNTS_PER_REV) + (TURNTABLE_SLOT_COUNT / 2U);

    return numerator / TURNTABLE_SLOT_COUNT;
}

static int32_t control_calc_forward_target_position(uint8_t slot, int32_t current_position)
{
    int32_t current_mod = control_normalize_mod(current_position, TURNTABLE_ENCODER_COUNTS_PER_REV);
    int32_t target_mod = control_get_slot_center_count(slot);
    int32_t delta = target_mod - current_mod;

    if (delta < 0) {
        delta += TURNTABLE_ENCODER_COUNTS_PER_REV;
    }

    return current_position + delta;
}

void control_init(void)
{
    g_target_slot = TURNTABLE_DEFAULT_SLOT;
    g_target_position = 0;
    g_move_active = false;
    g_hold_active = false;
    g_target_reached_event = false;
    g_reach_stable_count = 0U;
}

void control_set_target_slot(uint8_t slot)
{
    g_target_slot = common_wrap_slot(slot);
}

void control_set_zero_offset(int32_t zero_offset)
{
    encoder_set_zero_offset(zero_offset);
}

void control_start_move(void)
{
    int32_t current_position = encoder_get_relative_position();

    g_move_active = true;
    g_hold_active = false;
    g_target_reached_event = false;
    g_reach_stable_count = 0U;
    g_target_position = control_calc_forward_target_position(g_target_slot, current_position);
    motor_start();
    motor_set_phase_pwm(TURNTABLE_HOLD_CURRENT_LEVEL, TURNTABLE_HOLD_CURRENT_LEVEL, TURNTABLE_HOLD_CURRENT_LEVEL);
}

void control_stop_move(void)
{
    g_move_active = false;
    g_reach_stable_count = 0U;
    motor_stop();
}

void control_enable_hold_current(bool enable)
{
    g_hold_active = enable;
    motor_set_hold_current_level(TURNTABLE_HOLD_CURRENT_LEVEL);
    motor_enable_hold_current(enable);
}

void control_task_1ms(void)
{
    int32_t current_position;
    int32_t position_error;

    if (g_move_active) {
        current_position = encoder_get_relative_position();
        position_error = g_target_position - current_position;

        if (control_abs_i32(position_error) <= TURNTABLE_POSITION_WINDOW_COUNTS) {
            if (g_reach_stable_count < TURNTABLE_REACH_STABLE_COUNT) {
                ++g_reach_stable_count;
            }
        } else {
            g_reach_stable_count = 0U;
        }

        if (g_reach_stable_count >= TURNTABLE_REACH_STABLE_COUNT) {
            g_move_active = false;
            g_target_reached_event = true;
            g_reach_stable_count = 0U;
            motor_stop();
        }
    }
}

bool control_is_target_reached(void)
{
    return g_move_active == false;
}

bool control_take_target_reached_event(void)
{
    bool event = g_target_reached_event;

    g_target_reached_event = false;
    return event;
}

bool control_is_in_positioning_zone(void)
{
    return g_hold_active;
}

bool control_is_move_active(void)
{
    return g_move_active;
}
