#ifndef SAFETY_MAIN_H
#define SAFETY_MAIN_H

#include <stdbool.h>
#include <stdint.h>
#include "common_types.h"

void safety_init(void);
void safety_task_1ms(system_state_t state, bool slot_valid);
void safety_set_motion_timer_start(uint32_t tick);
void safety_set_homing_timer_start(uint32_t tick);
void safety_set_hold_reference(int32_t position);
void safety_clear_hold_reference(void);
bool safety_get_fault(safety_fault_t *fault);
bool safety_is_rehome_required(void);
void safety_clear_fault(void);

#endif
