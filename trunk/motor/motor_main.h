#ifndef MOTOR_MAIN_H
#define MOTOR_MAIN_H

#include <stdbool.h>
#include <stdint.h>

void motor_init(void);
void motor_start(void);
void motor_stop(void);
void motor_enable_open_loop_commutation(bool enable);
void motor_set_open_loop_direction_reverse(bool reverse);
void motor_set_initial_step_offset(uint8_t offset);
void motor_set_phase_pwm(uint16_t u, uint16_t v, uint16_t w);
void motor_set_hold_current_level(uint16_t level);
void motor_enable_hold_current(bool enable);
void motor_task_fast(void);
void motor_task_1ms(void);
bool motor_is_enabled(void);
bool motor_is_hold_current_enabled(void);
bool motor_is_open_loop_commutation_enabled(void);
uint16_t motor_get_output_level(void);
uint8_t motor_get_open_loop_step(void);
bool motor_get_open_loop_activity_latched(void);
bool motor_get_outputs_enable_latched(void);
uint8_t motor_get_zero_state_debug(void);
uint8_t motor_get_sensorless_state_debug(void);
uint8_t motor_get_initial_step_latched(void);
bool motor_get_open_loop_direction_reverse(void);
uint8_t motor_get_initial_step_offset(void);
uint8_t motor_get_zero_filtered_state_debug(void);
uint8_t motor_get_zero_cross_event_count_debug(void);
uint16_t motor_get_zero_delay_target_ticks_debug(void);
uint16_t motor_get_zero_ticks_since_commutation_debug(void);
void motor_brake(bool enable);
void motor_shutdown(bool enable);

#endif
