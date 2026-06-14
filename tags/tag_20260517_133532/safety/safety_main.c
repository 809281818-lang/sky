#include "safety_main.h"

static safety_fault_t g_fault = { false, 0U };
static bool g_rehome_required = false;
static uint32_t g_motion_timer_start = 0U;
static uint32_t g_homing_timer_start = 0U;

void safety_init(void)
{
    g_fault.active = false;
    g_fault.code = 0U;
    g_rehome_required = false;
    g_motion_timer_start = 0U;
    g_homing_timer_start = 0U;
}

void safety_task_1ms(void)
{
}

void safety_set_motion_timer_start(uint32_t tick)
{
    g_motion_timer_start = tick;
    (void)g_motion_timer_start;
}

void safety_set_homing_timer_start(uint32_t tick)
{
    g_homing_timer_start = tick;
    (void)g_homing_timer_start;
}

bool safety_get_fault(safety_fault_t *fault)
{
    if (fault != 0) {
        *fault = g_fault;
    }

    return g_fault.active;
}

bool safety_is_rehome_required(void)
{
    return g_rehome_required;
}

void safety_clear_fault(void)
{
    g_fault.active = false;
    g_fault.code = 0U;
    g_rehome_required = false;
}
