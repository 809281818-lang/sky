#include "motor_main.h"
#include "bsp_main.h"

static uint16_t g_pwm_u = 0U;
static uint16_t g_pwm_v = 0U;
static uint16_t g_pwm_w = 0U;
static uint16_t g_hold_level = 0U;
static bool g_hold_enable = false;
static bool g_motor_enabled = false;
static bool g_motor_brake = false;
static bool g_motor_shutdown = false;

static uint16_t motor_limit_pwm(uint16_t value)
{
    uint16_t period = bsp_tim1_get_period();

    if (value > period) {
        return period;
    }

    return value;
}

void motor_init(void)
{
    g_pwm_u = 0U;
    g_pwm_v = 0U;
    g_pwm_w = 0U;
    g_hold_level = 0U;
    g_hold_enable = false;
    g_motor_enabled = false;
    g_motor_brake = false;
    g_motor_shutdown = false;
    bsp_tim1_set_pwm(0U, 0U, 0U);
    bsp_motor_outputs_enable(false);
    bsp_motor_brake_set(false);
    bsp_motor_shutdown_set(false);
}

void motor_start(void)
{
    g_motor_enabled = true;
    bsp_motor_brake_set(false);
    bsp_motor_shutdown_set(false);
    bsp_motor_outputs_enable(true);
}

void motor_stop(void)
{
    g_motor_enabled = false;
    g_pwm_u = 0U;
    g_pwm_v = 0U;
    g_pwm_w = 0U;
    bsp_tim1_set_pwm(0U, 0U, 0U);
    bsp_motor_outputs_enable(false);
}

void motor_set_phase_pwm(uint16_t u, uint16_t v, uint16_t w)
{
    g_pwm_u = motor_limit_pwm(u);
    g_pwm_v = motor_limit_pwm(v);
    g_pwm_w = motor_limit_pwm(w);
    bsp_tim1_set_pwm(g_pwm_u, g_pwm_v, g_pwm_w);
}

void motor_set_hold_current_level(uint16_t level)
{
    g_hold_level = level;
}

void motor_enable_hold_current(bool enable)
{
    g_hold_enable = enable;
    (void)g_hold_enable;
    if (enable) {
        motor_set_phase_pwm(g_hold_level, g_hold_level, g_hold_level);
        bsp_motor_outputs_enable(true);
    } else if (!g_motor_enabled) {
        bsp_tim1_set_pwm(0U, 0U, 0U);
    }
}

void motor_brake(bool enable)
{
    g_motor_brake = enable;
    (void)g_motor_brake;
    bsp_motor_brake_set(enable);
}

void motor_shutdown(bool enable)
{
    g_motor_shutdown = enable;
    (void)g_motor_shutdown;
    bsp_motor_shutdown_set(enable);
}
