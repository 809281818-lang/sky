#ifndef APP_MAIN_H
#define APP_MAIN_H

#include "common_types.h"

void app_init(void);
void app_task_1ms(void);
void app_post_command(const app_command_t *cmd);
void app_post_key_event(app_key_event_t event);
bool app_take_position_invalid_report_event(void);
system_state_t app_get_state(void);
app_status_t app_get_status(void);

#endif
