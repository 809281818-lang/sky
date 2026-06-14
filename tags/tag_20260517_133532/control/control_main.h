#ifndef CONTROL_MAIN_H
#define CONTROL_MAIN_H

#include <stdbool.h>
#include <stdint.h>

void control_init(void);
void control_set_target_slot(uint8_t slot);
void control_set_zero_offset(int32_t zero_offset);
void control_start_move(void);
void control_stop_move(void);
void control_enable_hold_current(bool enable);
void control_task_1ms(void);
bool control_is_target_reached(void);
bool control_take_target_reached_event(void);
bool control_is_in_positioning_zone(void);
bool control_is_move_active(void);

#endif
