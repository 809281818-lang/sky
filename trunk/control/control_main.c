#include "control_main.h"
#include "common_config.h"
#include "common_utils.h"
#include "encoder_main.h"
#include "motor_main.h"

static uint8_t g_target_slot = TURNTABLE_DEFAULT_SLOT;
static int32_t g_target_position = 0L;
static bool g_move_active = false;
static bool g_positioning_active = false;
static bool g_target_reached_event = false;
static uint8_t g_reach_stable_count = 0U;
static bool g_homing_search_active = false;
static int32_t g_speed_integral = 0L;
static control_debug_status_t g_debug_status;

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

static void control_reset_debug_status(void)
{
    g_debug_status.move_active = false;
    g_debug_status.homing_search_active = false;
    g_debug_status.positioning_active = false;
    g_debug_status.target_slot = g_target_slot;
    g_debug_status.reach_stable_count = 0U;
    g_debug_status.current_position = 0L;
    g_debug_status.target_position = 0L;
    g_debug_status.position_error = 0L;
    g_debug_status.abs_position_error = 0L;
    g_debug_status.target_speed_counts_per_s = 0L;
    g_debug_status.speed_counts_per_s = 0L;
    g_debug_status.speed_error = 0L;
    g_debug_status.speed_integral = 0L;
    g_debug_status.pwm_base = 0U;
    g_debug_status.pwm_integral = 0U;
    g_debug_status.pwm_command = 0U;
}

static void control_update_debug_status(int32_t current_position,
    int32_t position_error,
    int32_t abs_position_error,
    int32_t target_speed_counts_per_s,
    int32_t speed_counts_per_s,
    int32_t speed_error,
    uint16_t pwm_base,
    uint16_t pwm_integral,
    uint16_t pwm_command)
{
    g_debug_status.move_active = g_move_active;
    g_debug_status.homing_search_active = g_homing_search_active;
    g_debug_status.positioning_active = g_positioning_active;
    g_debug_status.target_slot = g_target_slot;
    g_debug_status.reach_stable_count = g_reach_stable_count;
    g_debug_status.current_position = current_position;
    g_debug_status.target_position = g_target_position;
    g_debug_status.position_error = position_error;
    g_debug_status.abs_position_error = abs_position_error;
    g_debug_status.target_speed_counts_per_s = target_speed_counts_per_s;
    g_debug_status.speed_counts_per_s = speed_counts_per_s;
    g_debug_status.speed_error = speed_error;
    g_debug_status.speed_integral = g_speed_integral;
    g_debug_status.pwm_base = pwm_base;
    g_debug_status.pwm_integral = pwm_integral;
    g_debug_status.pwm_command = pwm_command;
}

static void control_reset_speed_integral(void)
{
    g_speed_integral = 0L;
}

static uint16_t control_calc_move_pwm(int32_t abs_error)
{
    int32_t pwm_level;

    pwm_level = TURNTABLE_MOVE_PWM_MIN + (abs_error / 30L);
    pwm_level = common_clamp_i32(pwm_level,
        TURNTABLE_MOVE_PWM_MIN,
        TURNTABLE_MOVE_PWM_MAX);
    return (uint16_t)pwm_level;
}

static uint16_t control_calc_positioning_pwm(int32_t abs_error)
{
    int32_t pwm_level;

    if (abs_error <= TURNTABLE_POSITION_WINDOW_COUNTS) {
        return TURNTABLE_MOVE_PWM_POSITIONING_MIN;
    }

    pwm_level = TURNTABLE_MOVE_PWM_POSITIONING_MIN + (abs_error / 24L);
    pwm_level = common_clamp_i32(pwm_level,
        TURNTABLE_MOVE_PWM_POSITIONING_MIN,
        TURNTABLE_MOVE_PWM_POSITIONING_MAX);
    return (uint16_t)pwm_level;
}

static int32_t control_calc_move_speed_ref(int32_t abs_error)
{
    int32_t speed_ref = abs_error * 30L;

    return common_clamp_i32(speed_ref,
        TURNTABLE_MOVE_SPEED_REF_MIN,
        TURNTABLE_MOVE_SPEED_REF_MAX);
}

static int32_t control_calc_positioning_speed_ref(int32_t abs_error)
{
    int32_t speed_ref;

    if (abs_error <= TURNTABLE_POSITION_WINDOW_COUNTS) {
        return TURNTABLE_POSITIONING_SPEED_REF_MIN;
    }

    speed_ref = abs_error * 12L;
    return common_clamp_i32(speed_ref,
        TURNTABLE_POSITIONING_SPEED_REF_MIN,
        TURNTABLE_POSITIONING_SPEED_REF_MAX);
}

static void control_update_speed_integral(int32_t speed_error)
{
    g_speed_integral += (speed_error / TURNTABLE_SPEED_PI_I_STEP_DIV);
    g_speed_integral = common_clamp_i32(g_speed_integral,
        0L,
        TURNTABLE_SPEED_PI_I_ACCUM_MAX);
}

static uint16_t control_calc_speed_integral_pwm(bool positioning)
{
    int32_t pwm_add;

    pwm_add = positioning
        ? (g_speed_integral / TURNTABLE_SPEED_PI_I_PWM_DIV_POSITIONING)
        : (g_speed_integral / TURNTABLE_SPEED_PI_I_PWM_DIV_MOVE);

    return (uint16_t)common_clamp_i32(pwm_add, 0L, TURNTABLE_MOVE_PWM_MAX);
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
    g_target_position = 0L;
    g_move_active = false;
    g_positioning_active = false;
    g_target_reached_event = false;
    g_reach_stable_count = 0U;
    g_homing_search_active = false;
    control_reset_speed_integral();
    control_reset_debug_status();
    control_update_debug_status(encoder_get_relative_position(),
        0L,
        0L,
        0L,
        encoder_get_speed(),
        0L,
        0U,
        0U,
        0U);
}

void control_set_target_slot(uint8_t slot)
{
    g_target_slot = common_wrap_slot(slot);
    g_debug_status.target_slot = g_target_slot;
}

void control_set_zero_offset(int32_t zero_offset)
{
    encoder_set_zero_offset(zero_offset);
}

void control_start_homing_search(bool reverse_search, uint8_t initial_step_offset)
{
    int32_t current_position = encoder_get_relative_position();

    g_move_active = false;
    g_positioning_active = false;
    g_homing_search_active = true;
    g_target_reached_event = false;
    g_reach_stable_count = 0U;
    control_reset_speed_integral();
    motor_set_open_loop_direction_reverse(reverse_search);
    motor_set_initial_step_offset(initial_step_offset);
    motor_enable_open_loop_commutation(true);
    motor_start();
    motor_set_phase_pwm(TURNTABLE_HOMING_SEARCH_PWM_LEVEL,
        TURNTABLE_HOMING_SEARCH_PWM_LEVEL,
        TURNTABLE_HOMING_SEARCH_PWM_LEVEL);
    g_target_position = current_position;
    control_update_debug_status(current_position,
        0L,
        0L,
        0L,
        encoder_get_speed(),
        0L,
        TURNTABLE_HOMING_SEARCH_PWM_LEVEL,
        0U,
        TURNTABLE_HOMING_SEARCH_PWM_LEVEL);
}

void control_set_homing_search_fine(bool enable)
{
    uint16_t pwm_level;

    if (!g_homing_search_active) {
        return;
    }

    pwm_level = enable ? TURNTABLE_HOMING_PWM_FINE_LEVEL : TURNTABLE_HOMING_PWM_LEVEL;
    motor_set_phase_pwm(pwm_level, pwm_level, pwm_level);
    control_update_debug_status(encoder_get_relative_position(),
        0L,
        0L,
        0L,
        encoder_get_speed(),
        0L,
        pwm_level,
        0U,
        pwm_level);
}

void control_start_move(void)
{
    int32_t current_position = encoder_get_relative_position();
    int32_t position_error;
    int32_t abs_error;
    int32_t speed_ref;
    uint16_t pwm_level;

    g_move_active = true;
    g_positioning_active = false;
    g_homing_search_active = false;
    g_target_reached_event = false;
    g_reach_stable_count = 0U;
    control_reset_speed_integral();
    motor_enable_open_loop_commutation(false);
    g_target_position = control_calc_forward_target_position(g_target_slot, current_position);
    position_error = g_target_position - current_position;
    abs_error = control_abs_i32(position_error);
    speed_ref = control_calc_move_speed_ref(abs_error);
    pwm_level = control_calc_move_pwm(speed_ref);
    motor_start();
    motor_set_phase_pwm(pwm_level, pwm_level, pwm_level);
    control_update_debug_status(current_position,
        position_error,
        abs_error,
        speed_ref,
        encoder_get_speed(),
        speed_ref,
        pwm_level,
        0U,
        pwm_level);
}

void control_stop_move(void)
{
    int32_t current_position = encoder_get_relative_position();
    int32_t position_error = g_target_position - current_position;

    g_move_active = false;
    g_homing_search_active = false;
    g_positioning_active = false;
    g_target_reached_event = false;
    g_reach_stable_count = 0U;
    control_reset_speed_integral();
    motor_stop();
    control_update_debug_status(current_position,
        position_error,
        control_abs_i32(position_error),
        0L,
        encoder_get_speed(),
        0L,
        0U,
        0U,
        0U);
}

void control_enable_hold_current(bool enable)
{
    int32_t current_position = encoder_get_relative_position();
    int32_t position_error = g_target_position - current_position;

    if (enable) {
        g_positioning_active = false;
        control_reset_speed_integral();
    }
    motor_set_hold_current_level(TURNTABLE_HOLD_CURRENT_LEVEL);
    motor_enable_hold_current(enable);
    control_update_debug_status(current_position,
        position_error,
        control_abs_i32(position_error),
        0L,
        encoder_get_speed(),
        0L,
        0U,
        0U,
        0U);
}

void control_task_1ms(void)
{
    int32_t current_position;
    int32_t position_error;
    int32_t abs_error;
    int32_t speed_counts_per_s;
    int32_t speed_magnitude_counts_per_s;
    int32_t target_speed_counts_per_s;
    int32_t speed_error;
    uint16_t pwm_level;
    uint16_t pwm_integral;
    uint16_t pwm_base;
    uint8_t required_stable_count;
    int32_t required_speed_counts_per_s;

    if (g_move_active) {
        current_position = encoder_get_relative_position();
        position_error = g_target_position - current_position;
        abs_error = control_abs_i32(position_error);
        speed_counts_per_s = encoder_get_speed();
        speed_magnitude_counts_per_s = control_abs_i32(speed_counts_per_s);
        pwm_base = g_debug_status.pwm_base;
        pwm_integral = g_debug_status.pwm_integral;
        pwm_level = g_debug_status.pwm_command;
        g_positioning_active = (abs_error <= TURNTABLE_POSITIONING_ZONE_COUNTS);
        required_stable_count = g_positioning_active
            ? TURNTABLE_POSITIONING_REACH_STABLE_COUNT
            : TURNTABLE_REACH_STABLE_COUNT;
        required_speed_counts_per_s = g_positioning_active
            ? TURNTABLE_POSITIONING_REACH_SPEED_COUNTS_PER_S
            : TURNTABLE_REACH_SPEED_COUNTS_PER_S;
        target_speed_counts_per_s = g_positioning_active
            ? control_calc_positioning_speed_ref(abs_error)
            : control_calc_move_speed_ref(abs_error);
        speed_error = target_speed_counts_per_s - speed_magnitude_counts_per_s;
        if (speed_error < 0L) {
            speed_error = 0L;
        }

        if ((abs_error <= TURNTABLE_POSITION_WINDOW_COUNTS)
            && (speed_magnitude_counts_per_s <= required_speed_counts_per_s)) {
            if (g_reach_stable_count < required_stable_count) {
                ++g_reach_stable_count;
            }
        } else {
            g_reach_stable_count = 0U;
            control_update_speed_integral(speed_error);
            pwm_base = g_positioning_active
                ? control_calc_positioning_pwm(speed_error)
                : control_calc_move_pwm(speed_error);
            pwm_integral = control_calc_speed_integral_pwm(g_positioning_active);
            pwm_level = (uint16_t)common_clamp_i32((int32_t)pwm_base + (int32_t)pwm_integral,
                0L,
                TURNTABLE_MOVE_PWM_MAX);
            motor_set_phase_pwm(pwm_level, pwm_level, pwm_level);
        }

        control_update_debug_status(current_position,
            position_error,
            abs_error,
            target_speed_counts_per_s,
            speed_counts_per_s,
            speed_error,
            pwm_base,
            pwm_integral,
            pwm_level);

        if (g_reach_stable_count >= required_stable_count) {
            g_move_active = false;
            g_positioning_active = false;
            g_target_reached_event = true;
            g_reach_stable_count = 0U;
            motor_stop();
            control_update_debug_status(current_position,
                position_error,
                abs_error,
                0L,
                speed_counts_per_s,
                0L,
                0U,
                0U,
                0U);
        }
    } else {
        current_position = encoder_get_relative_position();
        position_error = g_target_position - current_position;
        control_update_debug_status(current_position,
            position_error,
            control_abs_i32(position_error),
            0L,
            encoder_get_speed(),
            0L,
            0U,
            0U,
            0U);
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
    return g_positioning_active;
}

bool control_is_move_active(void)
{
    return g_move_active;
}

void control_get_debug_status(control_debug_status_t *status)
{
    if (status == (control_debug_status_t *)0) {
        return;
    }

    *status = g_debug_status;
}
