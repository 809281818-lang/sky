#ifndef SENSOR_MAIN_H
#define SENSOR_MAIN_H

#include <stdbool.h>
#include <stdint.h>
#include "common_types.h"

void sensor_init(void);
void sensor_task_1ms(void);
void sensor_on_photo_level_changed(bool level);
bool sensor_get_photo_level(void);
void sensor_clear_photo_events(void);
bool sensor_get_photo_rise_event(void);
bool sensor_get_photo_fall_event(void);
bool sensor_get_key_event(app_key_event_t *event);
uint8_t sensor_get_hall_state(void);

#endif
