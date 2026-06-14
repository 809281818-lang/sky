#include "app_main.h"
#include "common_config.h"
#include "control_main.h"
#include "encoder_main.h"
#include "protocol_main.h"
#include "safety_main.h"
#include "sensor_main.h"

static app_status_t g_app_status = {
    SYSTEM_STATE_INIT,
    TURNTABLE_DEFAULT_SLOT,
    false,
    false
};
static uint8_t g_pending_slot = TURNTABLE_DEFAULT_SLOT;
static bool g_position_invalid_report_pending = false;

void app_init(void)
{
    g_app_status.state = SYSTEM_STATE_READY;
    g_app_status.current_slot = TURNTABLE_DEFAULT_SLOT;
    g_app_status.slot_valid = false;
    g_app_status.rehome_required = false;
    g_pending_slot = TURNTABLE_DEFAULT_SLOT;
    g_position_invalid_report_pending = false;
}

void app_task_1ms(void)
{
    app_key_event_t key_event;
    bool slot_estimate_valid = false;
    safety_fault_t fault;
    uint8_t estimated_slot;

    sensor_task_1ms();
    safety_task_1ms();
    control_task_1ms();

    if (sensor_get_key_event(&key_event)) {
        app_post_key_event(key_event);
    }

    if (control_take_target_reached_event()) {
        control_enable_hold_current(true);
        g_app_status.current_slot = g_pending_slot;
        g_app_status.slot_valid = true;
        g_app_status.rehome_required = false;
        g_app_status.state = SYSTEM_STATE_HOLD;
    }

    if (g_app_status.slot_valid
        && !control_is_move_active()
        && ((g_app_status.state == SYSTEM_STATE_READY) || (g_app_status.state == SYSTEM_STATE_HOLD))) {
        estimated_slot = encoder_estimate_slot(&slot_estimate_valid);
        if ((!slot_estimate_valid) || (estimated_slot != g_app_status.current_slot)) {
            control_stop_move();
            control_enable_hold_current(false);
            g_app_status.slot_valid = false;
            g_app_status.rehome_required = true;
            g_app_status.state = SYSTEM_STATE_REHOME_REQUIRED;
            g_position_invalid_report_pending = true;
        }
    }

    if (safety_get_fault(&fault)) {
        g_app_status.state = SYSTEM_STATE_FAULT;
        return;
    }

    if (safety_is_rehome_required()) {
        g_app_status.state = SYSTEM_STATE_REHOME_REQUIRED;
        g_app_status.rehome_required = true;
        return;
    }

    if (control_is_in_positioning_zone()) {
        g_app_status.state = SYSTEM_STATE_HOLD;
    }
}

void app_post_command(const app_command_t *cmd)
{
    if (cmd == 0) {
        return;
    }

    switch (cmd->type) {
    case APP_CMD_MOVE_SLOT:
        control_enable_hold_current(false);
        control_set_target_slot(cmd->slot);
        g_pending_slot = cmd->slot;
        control_start_move();
        g_app_status.state = SYSTEM_STATE_MOVING;
        break;

    case APP_CMD_HOME:
        control_stop_move();
        control_enable_hold_current(true);
        g_app_status.current_slot = TURNTABLE_DEFAULT_SLOT;
        g_app_status.slot_valid = true;
        g_app_status.rehome_required = false;
        g_app_status.state = SYSTEM_STATE_HOLD;
        g_pending_slot = TURNTABLE_DEFAULT_SLOT;
        break;

    case APP_CMD_SCRIPT_START:
    case APP_CMD_SCRIPT_STOP:
    case APP_CMD_SCRIPT_CONFIG:
    case APP_CMD_NONE:
    default:
        break;
    }
}

void app_post_key_event(app_key_event_t event)
{
    app_command_t cmd;

    cmd.type = APP_CMD_NONE;
    cmd.slot = g_app_status.current_slot;
    cmd.value = 0U;
    cmd.port = PROTOCOL_PORT_RS485;

    if (event == APP_KEY_EVENT_FORWARD) {
        cmd.type = APP_CMD_MOVE_SLOT;
        cmd.slot = (uint8_t)(g_app_status.current_slot + 1U);
    } else if (event == APP_KEY_EVENT_REVERSE) {
        cmd.type = APP_CMD_MOVE_SLOT;
        cmd.slot = (g_app_status.current_slot == 1U) ? TURNTABLE_SLOT_COUNT : (uint8_t)(g_app_status.current_slot - 1U);
    } else if (event == APP_KEY_EVENT_RESET) {
        cmd.type = APP_CMD_HOME;
    }

    app_post_command(&cmd);
}

bool app_take_position_invalid_report_event(void)
{
    bool pending = g_position_invalid_report_pending;

    g_position_invalid_report_pending = false;
    return pending;
}

system_state_t app_get_state(void)
{
    return g_app_status.state;
}

app_status_t app_get_status(void)
{
    return g_app_status;
}
