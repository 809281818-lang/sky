#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "common_types.h"

void app_init(void);
void app_task_1ms(void);
void app_post_command(const app_command_t *cmd);
void app_post_key_event(app_key_event_t event);
bool app_take_position_invalid_report_event(void);
void app_clear_position_invalid_report_event(void);
system_state_t app_get_state(void);
app_status_t app_get_status(void);
uint8_t app_get_homing_stage_debug(void);
uint32_t app_get_last_homing_fail_elapsed_ms(void);
int32_t app_get_homing_rise_count_debug(void);
int32_t app_get_homing_fall_count_debug(void);
int32_t app_get_homing_center_reference_debug(void);
int32_t app_get_homing_center_stop_target_debug(void);
uint8_t app_get_homing_rise_event_count_debug(void);
uint8_t app_get_homing_fall_event_count_debug(void);
uint8_t app_get_homing_window_count_debug(void);

#endif
