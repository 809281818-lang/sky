#include "safety_main.h"

static safety_fault_t g_fault = { false, SAFETY_FAULT_CODE_NONE };
static bool g_rehome_required = false;
static uint32_t g_motion_timer_start = 0U;
static uint32_t g_homing_timer_start = 0U;
static bool g_hold_reference_valid = false;
static int32_t g_hold_reference_position = 0;

void safety_init(void)
{
    g_fault.active = false;
    g_fault.code = SAFETY_FAULT_CODE_NONE;
    g_rehome_required = false;
    g_motion_timer_start = 0U;
    g_homing_timer_start = 0U;
    g_hold_reference_valid = false;
    g_hold_reference_position = 0;
}

void safety_task_1ms(system_state_t state, bool slot_valid)
{
    (void)state;
    (void)slot_valid;
    (void)g_hold_reference_valid;
    (void)g_hold_reference_position;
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

void safety_set_hold_reference(int32_t position)
{
    g_hold_reference_valid = true;
    g_hold_reference_position = position;
}

void safety_clear_hold_reference(void)
{
    g_hold_reference_valid = false;
    g_hold_reference_position = 0;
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
    g_fault.code = SAFETY_FAULT_CODE_NONE;
    g_rehome_required = false;
}
