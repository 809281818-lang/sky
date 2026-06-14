#ifndef ENCODER_MAIN_H
#define ENCODER_MAIN_H

#include <stdbool.h>
#include <stdint.h>

void encoder_init(void);
int32_t encoder_get_count(void);
void encoder_clear_count(void);
void encoder_set_zero_offset(int32_t offset);
void encoder_task_1ms(void);
int32_t encoder_get_relative_position(void);
int32_t encoder_get_speed(void);
uint8_t encoder_estimate_slot(bool *valid);

#endif
