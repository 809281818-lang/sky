#ifndef MOTOR_MAIN_H
#define MOTOR_MAIN_H

#include <stdbool.h>
#include <stdint.h>

void motor_init(void);
void motor_start(void);
void motor_stop(void);
void motor_set_phase_pwm(uint16_t u, uint16_t v, uint16_t w);
void motor_set_hold_current_level(uint16_t level);
void motor_enable_hold_current(bool enable);
void motor_brake(bool enable);
void motor_shutdown(bool enable);

#endif
