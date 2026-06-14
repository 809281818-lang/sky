#include "motor_main.h"
#include "bsp_main.h"
#include "common_config.h"

typedef struct {
    uint8_t high_mask;
    uint8_t low_mask;
} motor_open_loop_step_t;

typedef enum {
    MOTOR_SENSORLESS_STATE_IDLE = 0,
    MOTOR_SENSORLESS_STATE_ALIGN = 1,
    MOTOR_SENSORLESS_STATE_OPEN_LOOP = 2,
    MOTOR_SENSORLESS_STATE_WAIT_ZERO_CROSS = 3,
    MOTOR_SENSORLESS_STATE_WAIT_COMMUTATION = 4
} motor_sensorless_state_t;

static uint16_t g_target_pwm_u = 0U;
static uint16_t g_target_pwm_v = 0U;
static uint16_t g_target_pwm_w = 0U;
static uint16_t g_applied_pwm_u = 0U;
static uint16_t g_applied_pwm_v = 0U;
static uint16_t g_applied_pwm_w = 0U;
static uint16_t g_hold_level = 0U;
static bool g_hold_enable = false;
static bool g_motor_enabled = false;
static bool g_motor_shutdown = false;
static bool g_open_loop_commutation_enable = false;
static uint8_t g_open_loop_commutation_step = 0U;
static bool g_open_loop_direction_reverse = (TURNTABLE_MOTOR_SENSORLESS_DIRECTION_REVERSE_DEFAULT != 0U);
static motor_sensorless_state_t g_sensorless_state = MOTOR_SENSORLESS_STATE_IDLE;
static uint16_t g_sensorless_align_ticks = 0U;
static uint16_t g_sensorless_delay_ticks = 0U;
static uint16_t g_sensorless_step_period_ticks = 0U;
static uint16_t g_sensorless_pwm_level = 0U;
static uint8_t g_zero_state_debug = 0U;
static uint8_t g_zero_filtered_state_debug = 0U;
static uint8_t g_initial_step_latched = 0U;
static uint8_t g_initial_step_offset = (uint8_t)(TURNTABLE_MOTOR_SENSORLESS_INITIAL_STEP_OFFSET % 6U);
static bool g_open_loop_activity_latched = false;
static bool g_outputs_enable_latched = false;
static uint8_t g_zero_filter_queue_u = 0U;
static uint8_t g_zero_filter_queue_v = 0U;
static uint8_t g_zero_filter_queue_w = 0U;
static uint8_t g_zero_cross_event_count = 0U;
static uint16_t g_zero_ticks_since_commutation = 0U;
static uint16_t g_zero_delay_target_ticks = 0U;
static uint16_t g_zero_delay_elapsed_ticks = 0U;

static const motor_open_loop_step_t g_open_loop_step_table[6] = {
    { BSP_TIM1_OUTPUT_UH, BSP_TIM1_OUTPUT_VL },
    { BSP_TIM1_OUTPUT_UH, BSP_TIM1_OUTPUT_WL },
    { BSP_TIM1_OUTPUT_VH, BSP_TIM1_OUTPUT_WL },
    { BSP_TIM1_OUTPUT_VH, BSP_TIM1_OUTPUT_UL },
    { BSP_TIM1_OUTPUT_WH, BSP_TIM1_OUTPUT_UL },
    { BSP_TIM1_OUTPUT_WH, BSP_TIM1_OUTPUT_VL }
};

/* Match the ALIENTEK sensorless CCW commutation table:
 * zero_state 1..6 => step 1,3,2,5,0,4
 */
static const uint8_t g_zero_state_to_open_loop_step[8] = {
    0U, 1U, 3U, 2U, 5U, 0U, 4U, 0U
};

static uint8_t motor_read_zero_state(void);
static void motor_sensorless_reset_zero_cross_state(void);
static bool motor_sensorless_update_zero_cross_filter(void);

static uint8_t motor_normalize_open_loop_step(int32_t step)
{
    while (step < 0L) {
        step += 6L;
    }

    while (step >= 6L) {
        step -= 6L;
    }

    return (uint8_t)step;
}

static uint16_t motor_limit_pwm(uint16_t value)
{
    uint16_t period = bsp_tim1_get_period();

    if (value > period) {
        return period;
    }

    return value;
}

static uint16_t motor_slew_to_target(uint16_t current, uint16_t target, uint16_t step)
{
    if (current < target) {
        if ((uint16_t)(target - current) <= step) {
            return target;
        }
        return (uint16_t)(current + step);
    }

    if (current > target) {
        if ((uint16_t)(current - target) <= step) {
            return target;
        }
        return (uint16_t)(current - step);
    }

    return current;
}

static uint16_t motor_get_max_phase_pwm(void)
{
    uint16_t max_pwm = g_applied_pwm_u;

    if (g_applied_pwm_v > max_pwm) {
        max_pwm = g_applied_pwm_v;
    }
    if (g_applied_pwm_w > max_pwm) {
        max_pwm = g_applied_pwm_w;
    }

    return max_pwm;
}

static uint16_t motor_clamp_u16(uint16_t value, uint16_t min_value, uint16_t max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }

    return value;
}

static void motor_sensorless_reset_zero_cross_state(void)
{
    uint8_t raw_state = motor_read_zero_state();

    g_zero_filter_queue_u = bsp_zero_u_get_level() ? 0xFFU : 0x00U;
    g_zero_filter_queue_v = bsp_zero_v_get_level() ? 0xFFU : 0x00U;
    g_zero_filter_queue_w = bsp_zero_w_get_level() ? 0xFFU : 0x00U;
    g_zero_filtered_state_debug = raw_state;
    g_zero_cross_event_count = 0U;
    g_zero_ticks_since_commutation = 0U;
    g_zero_delay_target_ticks = 0U;
    g_zero_delay_elapsed_ticks = 0U;
}

static bool motor_sensorless_update_zero_cross_filter(void)
{
    uint8_t filtered_state = 0U;

    g_zero_filter_queue_u = (uint8_t)((uint8_t)(g_zero_filter_queue_u << 1U) | (bsp_zero_u_get_level() ? 1U : 0U));
    g_zero_filter_queue_v = (uint8_t)((uint8_t)(g_zero_filter_queue_v << 1U) | (bsp_zero_v_get_level() ? 1U : 0U));
    g_zero_filter_queue_w = (uint8_t)((uint8_t)(g_zero_filter_queue_w << 1U) | (bsp_zero_w_get_level() ? 1U : 0U));

    if ((g_zero_filter_queue_u != 0x00U) && (g_zero_filter_queue_u != 0xFFU)) {
        return false;
    }
    if ((g_zero_filter_queue_v != 0x00U) && (g_zero_filter_queue_v != 0xFFU)) {
        return false;
    }
    if ((g_zero_filter_queue_w != 0x00U) && (g_zero_filter_queue_w != 0xFFU)) {
        return false;
    }

    if (g_zero_filter_queue_u == 0xFFU) {
        filtered_state |= 0x01U;
    }
    if (g_zero_filter_queue_v == 0xFFU) {
        filtered_state |= 0x02U;
    }
    if (g_zero_filter_queue_w == 0xFFU) {
        filtered_state |= 0x04U;
    }

    if (filtered_state == g_zero_filtered_state_debug) {
        return false;
    }

    g_zero_filtered_state_debug = filtered_state;
    if (g_zero_cross_event_count < 255U) {
        ++g_zero_cross_event_count;
    }

    return true;
}

static void motor_reset_open_loop_commutation(void)
{
    g_open_loop_commutation_step = 0U;
    g_sensorless_state = MOTOR_SENSORLESS_STATE_IDLE;
    g_sensorless_align_ticks = 0U;
    g_sensorless_delay_ticks = 0U;
    g_sensorless_step_period_ticks = TURNTABLE_MOTOR_SENSORLESS_START_PERIOD_TICKS;
    g_sensorless_pwm_level = 0U;
    motor_sensorless_reset_zero_cross_state();
}

static void motor_reset_debug_latches(void)
{
    g_initial_step_latched = 0U;
    g_open_loop_activity_latched = false;
    g_outputs_enable_latched = false;
}

static bool motor_should_run_open_loop(void)
{
    return g_open_loop_commutation_enable && g_motor_enabled && !g_motor_shutdown && !g_hold_enable;
}

static uint8_t motor_read_zero_state(void)
{
    uint8_t zero_state = 0U;

    if (bsp_zero_u_get_level()) {
        zero_state |= 0x01U;
    }
    if (bsp_zero_v_get_level()) {
        zero_state |= 0x02U;
    }
    if (bsp_zero_w_get_level()) {
        zero_state |= 0x04U;
    }

    return zero_state;
}

static uint16_t motor_get_open_loop_target_pwm(void)
{
    uint16_t pwm_target = motor_limit_pwm(g_target_pwm_u);

    if (pwm_target < TURNTABLE_MOTOR_SENSORLESS_PWM_START) {
        pwm_target = TURNTABLE_MOTOR_SENSORLESS_PWM_START;
    }

    return pwm_target;
}

static uint8_t motor_select_initial_step_from_zero_state(uint8_t zero_state)
{
    uint8_t step = 0U;

    if ((zero_state >= 1U) && (zero_state <= 6U)) {
        step = g_zero_state_to_open_loop_step[zero_state];
    }

    return motor_normalize_open_loop_step((int32_t)step + (int32_t)g_initial_step_offset);
}

static uint8_t motor_get_next_open_loop_step(uint8_t step)
{
    if (g_open_loop_direction_reverse) {
        return motor_normalize_open_loop_step((int32_t)step - 1L);
    }

    return motor_normalize_open_loop_step((int32_t)step + 1L);
}

static void motor_apply_open_loop_step(uint8_t step, uint16_t pwm_level)
{
    uint16_t u = 0U;
    uint16_t v = 0U;
    uint16_t w = 0U;
    uint8_t output_mask;
    const motor_open_loop_step_t *phase_step;

    if (step >= 6U) {
        step = 0U;
    }

    phase_step = &g_open_loop_step_table[step];
    output_mask = (uint8_t)(phase_step->high_mask | phase_step->low_mask);

    if ((phase_step->high_mask & BSP_TIM1_OUTPUT_UH) != 0U) {
        u = pwm_level;
    }
    if ((phase_step->high_mask & BSP_TIM1_OUTPUT_VH) != 0U) {
        v = pwm_level;
    }
    if ((phase_step->high_mask & BSP_TIM1_OUTPUT_WH) != 0U) {
        w = pwm_level;
    }

    g_applied_pwm_u = u;
    g_applied_pwm_v = v;
    g_applied_pwm_w = w;
    bsp_tim1_set_phase_drive(u, v, w, output_mask);
    bsp_motor_outputs_enable(pwm_level != 0U);
    g_zero_ticks_since_commutation = 0U;
    g_zero_delay_elapsed_ticks = 0U;
    g_open_loop_activity_latched = true;
    if (pwm_level != 0U) {
        g_outputs_enable_latched = true;
    }
}

static void motor_sensorless_start_alignment(void)
{
    g_open_loop_commutation_step = motor_select_initial_step_from_zero_state(g_zero_state_debug);
    g_initial_step_latched = g_open_loop_commutation_step;
    g_sensorless_state = MOTOR_SENSORLESS_STATE_ALIGN;
    g_sensorless_align_ticks = 0U;
    g_sensorless_delay_ticks = 0U;
    g_sensorless_step_period_ticks = TURNTABLE_MOTOR_SENSORLESS_START_PERIOD_TICKS;
    g_sensorless_pwm_level = motor_limit_pwm(TURNTABLE_MOTOR_SENSORLESS_ALIGN_PWM);
    motor_apply_open_loop_step(g_open_loop_commutation_step, g_sensorless_pwm_level);
}

static void motor_sensorless_run_fast(void)
{
    uint16_t pwm_target;
    bool zero_state_changed;

    g_zero_state_debug = motor_read_zero_state();

    if (!motor_should_run_open_loop()) {
        return;
    }

    if (g_zero_ticks_since_commutation < 0xFFFFU) {
        ++g_zero_ticks_since_commutation;
    }
    zero_state_changed = motor_sensorless_update_zero_cross_filter();

    if (g_sensorless_state == MOTOR_SENSORLESS_STATE_IDLE) {
        motor_sensorless_start_alignment();
        return;
    }

    if (g_sensorless_state == MOTOR_SENSORLESS_STATE_ALIGN) {
        g_sensorless_align_ticks++;
        if (g_sensorless_align_ticks >= TURNTABLE_MOTOR_SENSORLESS_ALIGN_TICKS) {
            g_sensorless_state = MOTOR_SENSORLESS_STATE_OPEN_LOOP;
            g_sensorless_delay_ticks = 0U;
            g_sensorless_pwm_level = motor_get_open_loop_target_pwm();
            motor_apply_open_loop_step(g_open_loop_commutation_step, g_sensorless_pwm_level);
        }
        return;
    }

    if (g_sensorless_state == MOTOR_SENSORLESS_STATE_OPEN_LOOP) {
        if (zero_state_changed && (g_zero_cross_event_count >= TURNTABLE_MOTOR_SENSORLESS_ZC_MIN_EVENTS)
            && (g_zero_ticks_since_commutation >= TURNTABLE_MOTOR_SENSORLESS_ZC_DELAY_MIN_TICKS)) {
            g_zero_delay_target_ticks = motor_clamp_u16(g_zero_ticks_since_commutation,
                TURNTABLE_MOTOR_SENSORLESS_ZC_DELAY_MIN_TICKS,
                TURNTABLE_MOTOR_SENSORLESS_ZC_DELAY_MAX_TICKS);
            g_zero_delay_elapsed_ticks = 0U;
            g_sensorless_state = MOTOR_SENSORLESS_STATE_WAIT_COMMUTATION;
            return;
        }

        g_sensorless_delay_ticks++;
        if (g_sensorless_delay_ticks < g_sensorless_step_period_ticks) {
            return;
        }

        g_sensorless_delay_ticks = 0U;
        g_open_loop_commutation_step = motor_get_next_open_loop_step(g_open_loop_commutation_step);

        if (g_sensorless_step_period_ticks > TURNTABLE_MOTOR_SENSORLESS_MIN_PERIOD_TICKS) {
            g_sensorless_step_period_ticks -= (uint16_t)(g_sensorless_step_period_ticks / 15U + 1U);
            if (g_sensorless_step_period_ticks < TURNTABLE_MOTOR_SENSORLESS_MIN_PERIOD_TICKS) {
                g_sensorless_step_period_ticks = TURNTABLE_MOTOR_SENSORLESS_MIN_PERIOD_TICKS;
            }
        }

        pwm_target = motor_get_open_loop_target_pwm();
        if (g_sensorless_pwm_level < pwm_target) {
            uint16_t next_pwm = (uint16_t)(g_sensorless_pwm_level + TURNTABLE_MOTOR_SENSORLESS_PWM_RAMP_STEP);
            g_sensorless_pwm_level = (next_pwm > pwm_target) ? pwm_target : next_pwm;
        } else {
            g_sensorless_pwm_level = pwm_target;
        }

        motor_apply_open_loop_step(g_open_loop_commutation_step, g_sensorless_pwm_level);
        if (g_zero_cross_event_count >= TURNTABLE_MOTOR_SENSORLESS_ZC_MIN_EVENTS) {
            g_sensorless_state = MOTOR_SENSORLESS_STATE_WAIT_ZERO_CROSS;
        }
        return;
    }

    if (g_sensorless_state == MOTOR_SENSORLESS_STATE_WAIT_ZERO_CROSS) {
        if (zero_state_changed && (g_zero_ticks_since_commutation >= TURNTABLE_MOTOR_SENSORLESS_ZC_DELAY_MIN_TICKS)) {
            g_zero_delay_target_ticks = motor_clamp_u16(g_zero_ticks_since_commutation,
                TURNTABLE_MOTOR_SENSORLESS_ZC_DELAY_MIN_TICKS,
                TURNTABLE_MOTOR_SENSORLESS_ZC_DELAY_MAX_TICKS);
            g_zero_delay_elapsed_ticks = 0U;
            g_sensorless_state = MOTOR_SENSORLESS_STATE_WAIT_COMMUTATION;
            return;
        }

        if (g_zero_ticks_since_commutation >= TURNTABLE_MOTOR_SENSORLESS_ZC_TIMEOUT_TICKS) {
            g_sensorless_state = MOTOR_SENSORLESS_STATE_OPEN_LOOP;
            g_sensorless_delay_ticks = 0U;
        }
        return;
    }

    if (g_sensorless_state == MOTOR_SENSORLESS_STATE_WAIT_COMMUTATION) {
        if (g_zero_delay_elapsed_ticks < 0xFFFFU) {
            ++g_zero_delay_elapsed_ticks;
        }

        if (g_zero_delay_elapsed_ticks < g_zero_delay_target_ticks) {
            return;
        }

        pwm_target = motor_get_open_loop_target_pwm();
        if (g_sensorless_pwm_level < pwm_target) {
            uint16_t next_pwm = (uint16_t)(g_sensorless_pwm_level + TURNTABLE_MOTOR_SENSORLESS_PWM_RAMP_STEP);
            g_sensorless_pwm_level = (next_pwm > pwm_target) ? pwm_target : next_pwm;
        } else {
            g_sensorless_pwm_level = pwm_target;
        }

        g_open_loop_commutation_step = motor_get_next_open_loop_step(g_open_loop_commutation_step);
        motor_apply_open_loop_step(g_open_loop_commutation_step, g_sensorless_pwm_level);
        g_sensorless_state = MOTOR_SENSORLESS_STATE_WAIT_ZERO_CROSS;
    }
}

static void motor_get_desired_pwm(uint16_t *u, uint16_t *v, uint16_t *w, uint16_t *step)
{
    if ((u == 0) || (v == 0) || (w == 0) || (step == 0)) {
        return;
    }

    if (g_hold_enable) {
        *u = g_hold_level;
        *v = g_hold_level;
        *w = g_hold_level;
        *step = TURNTABLE_MOTOR_SLEW_STEP_HOLD;
        return;
    }

    if (g_motor_enabled && !g_motor_shutdown) {
        *u = g_target_pwm_u;
        *v = g_target_pwm_v;
        *w = g_target_pwm_w;
        *step = TURNTABLE_MOTOR_SLEW_STEP_MOVE;
        return;
    }

    *u = 0U;
    *v = 0U;
    *w = 0U;
    *step = TURNTABLE_MOTOR_SLEW_STEP_MOVE;
}

void motor_init(void)
{
    g_target_pwm_u = 0U;
    g_target_pwm_v = 0U;
    g_target_pwm_w = 0U;
    g_applied_pwm_u = 0U;
    g_applied_pwm_v = 0U;
    g_applied_pwm_w = 0U;
    g_hold_level = 0U;
    g_hold_enable = false;
    g_motor_enabled = false;
    g_motor_shutdown = false;
    g_open_loop_commutation_enable = false;
    g_open_loop_direction_reverse = (TURNTABLE_MOTOR_SENSORLESS_DIRECTION_REVERSE_DEFAULT != 0U);
    g_initial_step_offset = (uint8_t)(TURNTABLE_MOTOR_SENSORLESS_INITIAL_STEP_OFFSET % 6U);
    motor_reset_open_loop_commutation();
    motor_reset_debug_latches();
    g_zero_state_debug = motor_read_zero_state();
    bsp_tim1_set_pwm(0U, 0U, 0U);
    bsp_motor_outputs_enable(false);
    bsp_motor_brake_set(false);
    bsp_motor_shutdown_set(false);
}

void motor_start(void)
{
    g_motor_enabled = true;
    motor_reset_open_loop_commutation();
    motor_reset_debug_latches();
    bsp_motor_brake_set(false);
    bsp_motor_shutdown_set(false);
}

void motor_stop(void)
{
    g_motor_enabled = false;
    g_hold_enable = false;
    g_open_loop_commutation_enable = false;
    motor_reset_open_loop_commutation();
    g_target_pwm_u = 0U;
    g_target_pwm_v = 0U;
    g_target_pwm_w = 0U;
}

void motor_enable_open_loop_commutation(bool enable)
{
    g_open_loop_commutation_enable = enable;
    motor_reset_open_loop_commutation();
}

void motor_set_open_loop_direction_reverse(bool reverse)
{
    g_open_loop_direction_reverse = reverse;
    motor_reset_open_loop_commutation();
}

void motor_set_initial_step_offset(uint8_t offset)
{
    g_initial_step_offset = (uint8_t)(offset % 6U);
    motor_reset_open_loop_commutation();
}

void motor_set_phase_pwm(uint16_t u, uint16_t v, uint16_t w)
{
    g_target_pwm_u = motor_limit_pwm(u);
    g_target_pwm_v = motor_limit_pwm(v);
    g_target_pwm_w = motor_limit_pwm(w);
}

void motor_set_hold_current_level(uint16_t level)
{
    g_hold_level = motor_limit_pwm(level);
}

void motor_enable_hold_current(bool enable)
{
    g_hold_enable = enable;
}

void motor_task_fast(void)
{
    motor_sensorless_run_fast();
}

void motor_task_1ms(void)
{
    uint16_t desired_u = 0U;
    uint16_t desired_v = 0U;
    uint16_t desired_w = 0U;
    uint16_t step = 0U;
    bool outputs_active;
    g_zero_state_debug = motor_read_zero_state();

    if (motor_should_run_open_loop()) {
        return;
    }

    motor_get_desired_pwm(&desired_u, &desired_v, &desired_w, &step);

    g_applied_pwm_u = motor_slew_to_target(g_applied_pwm_u, desired_u, step);
    g_applied_pwm_v = motor_slew_to_target(g_applied_pwm_v, desired_v, step);
    g_applied_pwm_w = motor_slew_to_target(g_applied_pwm_w, desired_w, step);

    bsp_tim1_set_pwm(g_applied_pwm_u, g_applied_pwm_v, g_applied_pwm_w);
    outputs_active = (g_applied_pwm_u != 0U) || (g_applied_pwm_v != 0U) || (g_applied_pwm_w != 0U);
    bsp_motor_outputs_enable(outputs_active);
    if (outputs_active) {
        g_outputs_enable_latched = true;
    }
}

bool motor_is_enabled(void)
{
    return g_motor_enabled;
}

bool motor_is_hold_current_enabled(void)
{
    return g_hold_enable;
}

bool motor_is_open_loop_commutation_enabled(void)
{
    return g_open_loop_commutation_enable;
}

uint16_t motor_get_output_level(void)
{
    return motor_get_max_phase_pwm();
}

uint8_t motor_get_open_loop_step(void)
{
    return g_open_loop_commutation_step;
}

bool motor_get_open_loop_activity_latched(void)
{
    return g_open_loop_activity_latched;
}

bool motor_get_outputs_enable_latched(void)
{
    return g_outputs_enable_latched;
}

uint8_t motor_get_zero_state_debug(void)
{
    return g_zero_state_debug;
}

uint8_t motor_get_sensorless_state_debug(void)
{
    return (uint8_t)g_sensorless_state;
}

uint8_t motor_get_initial_step_latched(void)
{
    return g_initial_step_latched;
}

bool motor_get_open_loop_direction_reverse(void)
{
    return g_open_loop_direction_reverse;
}

uint8_t motor_get_initial_step_offset(void)
{
    return g_initial_step_offset;
}

uint8_t motor_get_zero_filtered_state_debug(void)
{
    return g_zero_filtered_state_debug;
}

uint8_t motor_get_zero_cross_event_count_debug(void)
{
    return g_zero_cross_event_count;
}

uint16_t motor_get_zero_delay_target_ticks_debug(void)
{
    return g_zero_delay_target_ticks;
}

uint16_t motor_get_zero_ticks_since_commutation_debug(void)
{
    return g_zero_ticks_since_commutation;
}

void motor_brake(bool enable)
{
    bsp_motor_brake_set(enable);
}

void motor_shutdown(bool enable)
{
    g_motor_shutdown = enable;
    bsp_motor_shutdown_set(enable);
}
