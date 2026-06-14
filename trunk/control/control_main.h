#ifndef CONTROL_MAIN_H
#define CONTROL_MAIN_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool move_active;
    bool homing_search_active;
    bool positioning_active;
    uint8_t target_slot;
    uint8_t reach_stable_count;
    int32_t current_position;
    int32_t target_position;
    int32_t position_error;
    int32_t abs_position_error;
    int32_t target_speed_counts_per_s;
    int32_t speed_counts_per_s;
    int32_t speed_error;
    int32_t speed_integral;
    uint16_t pwm_base;
    uint16_t pwm_integral;
    uint16_t pwm_command;
} control_debug_status_t;

void control_init(void);
void control_set_target_slot(uint8_t slot);
void control_set_zero_offset(int32_t zero_offset);
void control_start_homing_search(bool reverse_search, uint8_t initial_step_offset);
void control_set_homing_search_fine(bool enable);
void control_start_move(void);
void control_stop_move(void);
void control_enable_hold_current(bool enable);
void control_task_1ms(void);
bool control_is_target_reached(void);
bool control_take_target_reached_event(void);
bool control_is_in_positioning_zone(void);
bool control_is_move_active(void);
void control_get_debug_status(control_debug_status_t *status);

#endif
