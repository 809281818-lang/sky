#include "app_main.h"
#include "bsp_main.h"
#include "common_config.h"
#include "control_main.h"
#include "encoder_main.h"
#include "motor_main.h"
#include "protocol_main.h"
#include "safety_main.h"
#include "sensor_main.h"

typedef enum {
    APP_HOMING_STAGE_IDLE = 0,
    APP_HOMING_STAGE_WAIT_EXIT,
    APP_HOMING_STAGE_WAIT_RESTART,
    APP_HOMING_STAGE_WAIT_RISE,
    APP_HOMING_STAGE_WAIT_FALL,
    APP_HOMING_STAGE_WAIT_CENTER,
    APP_HOMING_STAGE_WAIT_SETTLE,
    APP_HOMING_STAGE_WAIT_SHUTDOWN_RESET
} app_homing_stage_t;

static app_status_t g_app_status = {
    SYSTEM_STATE_INIT,
    TURNTABLE_DEFAULT_SLOT,
    false,
    false,
    SAFETY_FAULT_CODE_NONE
};
static uint8_t g_pending_slot = TURNTABLE_DEFAULT_SLOT;
static bool g_position_invalid_report_pending = false;
static app_command_t g_resume_command = { APP_CMD_NONE, TURNTABLE_DEFAULT_SLOT, 0U, PROTOCOL_PORT_RS485 };
static bool g_resume_command_valid = false;
static app_homing_stage_t g_homing_stage = APP_HOMING_STAGE_IDLE;
static int32_t g_homing_rise_count = 0L;
static int32_t g_homing_center_reference_count = 0L;
static int32_t g_homing_center_stop_target_count = 0L;
static bool g_homing_requested_reverse_search = false;
static uint8_t g_homing_initial_step_offset = 0U;
static uint32_t g_homing_start_tick_ms = 0U;
static uint32_t g_last_homing_fail_elapsed_ms = 0U;
static uint32_t g_homing_stage_start_tick_ms = 0U;
static uint32_t g_homing_settle_stable_ms = 0U;
static int32_t g_homing_settle_last_count = 0L;
static int32_t g_homing_debug_rise_count = 0L;
static int32_t g_homing_debug_fall_count = 0L;
static int32_t g_homing_debug_center_reference_count = 0L;
static int32_t g_homing_debug_center_stop_target_count = 0L;
static uint8_t g_homing_debug_rise_event_count = 0U;
static uint8_t g_homing_debug_fall_event_count = 0U;
static uint8_t g_homing_debug_window_count = 0U;

static void app_clear_resume_command(void)
{
    g_resume_command.type = APP_CMD_NONE;
    g_resume_command.slot = TURNTABLE_DEFAULT_SLOT;
    g_resume_command.value = 0U;
    g_resume_command.port = PROTOCOL_PORT_RS485;
    g_resume_command_valid = false;
}

static void app_reset_homing_context(void)
{
    g_homing_stage = APP_HOMING_STAGE_IDLE;
    g_homing_rise_count = 0L;
    g_homing_center_reference_count = 0L;
    g_homing_center_stop_target_count = 0L;
    g_homing_requested_reverse_search = false;
    g_homing_initial_step_offset = 0U;
    g_homing_start_tick_ms = 0U;
    g_homing_stage_start_tick_ms = 0U;
    g_homing_settle_stable_ms = 0U;
    g_homing_settle_last_count = 0L;
}

static void app_fail_homing(safety_fault_code_t fault_code)
{
    g_last_homing_fail_elapsed_ms = bsp_get_tick_ms() - g_homing_start_tick_ms;
    motor_shutdown(false);
    control_set_homing_search_fine(false);
    control_stop_move();
    control_enable_hold_current(false);
    safety_clear_hold_reference();
    app_clear_resume_command();
    app_reset_homing_context();
    g_app_status.state = SYSTEM_STATE_FAULT;
    g_app_status.slot_valid = false;
    g_app_status.rehome_required = false;
    g_app_status.fault_code = fault_code;
}

static void app_start_homing(const app_command_t *resume_cmd, bool reverse_search, uint8_t initial_step_offset)
{
    control_stop_move();
    control_enable_hold_current(false);
    safety_clear_hold_reference();
    safety_clear_fault();
    g_position_invalid_report_pending = false;
    g_pending_slot = TURNTABLE_DEFAULT_SLOT;
    if ((resume_cmd != 0) && (resume_cmd->type == APP_CMD_MOVE_SLOT) && (resume_cmd->slot != TURNTABLE_DEFAULT_SLOT)) {
        g_resume_command = *resume_cmd;
        g_resume_command_valid = true;
    } else {
        app_clear_resume_command();
    }
    app_reset_homing_context();
    sensor_clear_photo_events();
    g_last_homing_fail_elapsed_ms = 0U;
    g_homing_debug_rise_count = 0L;
    g_homing_debug_fall_count = 0L;
    g_homing_debug_center_reference_count = 0L;
    g_homing_debug_center_stop_target_count = 0L;
    g_homing_debug_rise_event_count = 0U;
    g_homing_debug_fall_event_count = 0U;
    g_homing_debug_window_count = 0U;
    g_homing_requested_reverse_search = reverse_search;
    g_homing_initial_step_offset = initial_step_offset;
    g_homing_stage = sensor_get_photo_level() ? APP_HOMING_STAGE_WAIT_EXIT : APP_HOMING_STAGE_WAIT_RISE;
    g_homing_start_tick_ms = bsp_get_tick_ms();
    g_app_status.state = SYSTEM_STATE_HOMING;
    g_app_status.slot_valid = false;
    g_app_status.rehome_required = false;
    g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
    if (g_homing_stage == APP_HOMING_STAGE_WAIT_EXIT) {
        control_start_homing_search(!g_homing_requested_reverse_search, g_homing_initial_step_offset);
    } else {
        control_start_homing_search(g_homing_requested_reverse_search, g_homing_initial_step_offset);
    }
}

static void app_complete_homing(int32_t zero_offset_count)
{
    app_command_t resume_cmd;
    bool resume_valid = g_resume_command_valid;

    motor_shutdown(false);
    control_set_homing_search_fine(false);
    control_stop_move();
    control_set_zero_offset(zero_offset_count);
    app_reset_homing_context();
    g_app_status.current_slot = TURNTABLE_DEFAULT_SLOT;
    g_app_status.slot_valid = true;
    g_app_status.rehome_required = false;
    g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
    g_app_status.state = SYSTEM_STATE_HOLD;
    g_pending_slot = TURNTABLE_DEFAULT_SLOT;
    control_enable_hold_current(true);
    safety_set_hold_reference(encoder_get_relative_position());

    if (resume_valid) {
        resume_cmd = g_resume_command;
        app_clear_resume_command();
        app_post_command(&resume_cmd);
    } else {
        app_clear_resume_command();
    }
}

static void app_process_homing(void)
{
    bool photo_rise_event;
    bool photo_fall_event;
    int32_t fall_count;
    int32_t current_count;

    if (g_homing_stage == APP_HOMING_STAGE_IDLE) {
        return;
    }

    if ((bsp_get_tick_ms() - g_homing_start_tick_ms) >= TURNTABLE_HOMING_TIMEOUT_MS) {
        app_fail_homing(SAFETY_FAULT_CODE_HOMING_TIMEOUT);
        return;
    }

    photo_rise_event = sensor_get_photo_rise_event();
    photo_fall_event = sensor_get_photo_fall_event();
    if (photo_rise_event && (g_homing_debug_rise_event_count < 255U)) {
        ++g_homing_debug_rise_event_count;
    }
    if (photo_fall_event && (g_homing_debug_fall_event_count < 255U)) {
        ++g_homing_debug_fall_event_count;
    }
    switch (g_homing_stage) {
    case APP_HOMING_STAGE_WAIT_EXIT:
        if (photo_rise_event) {
            app_fail_homing(SAFETY_FAULT_CODE_HOMING_SENSOR_SEQUENCE);
        } else if (photo_fall_event) {
            control_set_homing_search_fine(false);
            control_stop_move();
            sensor_clear_photo_events();
            g_homing_stage_start_tick_ms = bsp_get_tick_ms();
            g_homing_stage = APP_HOMING_STAGE_WAIT_RESTART;
        }
        break;

    case APP_HOMING_STAGE_WAIT_RESTART:
        if ((bsp_get_tick_ms() - g_homing_stage_start_tick_ms) >= TURNTABLE_HOMING_RESTART_DELAY_MS) {
            sensor_clear_photo_events();
            if (g_homing_debug_window_count == 0U) {
                control_start_homing_search(g_homing_requested_reverse_search, g_homing_initial_step_offset);
                g_homing_stage = APP_HOMING_STAGE_WAIT_RISE;
            } else {
                control_start_homing_search(true, g_homing_initial_step_offset);
                control_set_homing_search_fine(true);
                g_homing_stage = APP_HOMING_STAGE_WAIT_CENTER;
            }
        }
        break;

    case APP_HOMING_STAGE_WAIT_RISE:
        if (photo_fall_event) {
            app_fail_homing(SAFETY_FAULT_CODE_HOMING_SENSOR_SEQUENCE);
        } else if (photo_rise_event) {
            g_homing_rise_count = encoder_get_count();
            g_homing_debug_rise_count = g_homing_rise_count;
            control_set_homing_search_fine(true);
            g_homing_stage = APP_HOMING_STAGE_WAIT_FALL;
        }
        break;

    case APP_HOMING_STAGE_WAIT_FALL:
        if (photo_rise_event) {
            app_fail_homing(SAFETY_FAULT_CODE_HOMING_SENSOR_SEQUENCE);
        } else if (photo_fall_event) {
            fall_count = encoder_get_count();
            g_homing_debug_fall_count = fall_count;
            if (g_homing_debug_window_count < 255U) {
                ++g_homing_debug_window_count;
            }
            if (fall_count <= g_homing_rise_count) {
                app_fail_homing(SAFETY_FAULT_CODE_HOMING_CENTER_OVERSHOOT);
            } else {
                g_homing_center_reference_count = (g_homing_rise_count + fall_count) / 2L;
                g_homing_center_stop_target_count = g_homing_center_reference_count;
                g_homing_debug_center_reference_count = g_homing_center_reference_count;
                g_homing_debug_center_stop_target_count = g_homing_center_stop_target_count;
                control_set_homing_search_fine(false);
                control_stop_move();
                sensor_clear_photo_events();
                g_homing_stage_start_tick_ms = bsp_get_tick_ms();
                g_homing_stage = APP_HOMING_STAGE_WAIT_RESTART;
            }
        }
        break;

    case APP_HOMING_STAGE_WAIT_CENTER:
        current_count = encoder_get_count();
        if (current_count <= g_homing_center_stop_target_count) {
            control_set_homing_search_fine(false);
            control_stop_move();
            sensor_clear_photo_events();
            g_homing_stage_start_tick_ms = bsp_get_tick_ms();
            g_homing_settle_stable_ms = 0U;
            g_homing_settle_last_count = current_count;
            g_homing_stage = APP_HOMING_STAGE_WAIT_SETTLE;
        }
        break;

    case APP_HOMING_STAGE_WAIT_SETTLE:
        if (photo_rise_event || photo_fall_event) {
            app_fail_homing(SAFETY_FAULT_CODE_HOMING_CENTER_OVERSHOOT);
            break;
        }

        current_count = encoder_get_count();
        if ((current_count - g_homing_settle_last_count) > TURNTABLE_HOMING_SETTLE_POSITION_COUNTS
            || (g_homing_settle_last_count - current_count) > TURNTABLE_HOMING_SETTLE_POSITION_COUNTS) {
            g_homing_settle_last_count = current_count;
            g_homing_settle_stable_ms = 0U;
        } else {
            if (g_homing_settle_stable_ms < TURNTABLE_HOMING_SETTLE_STABLE_MS) {
                ++g_homing_settle_stable_ms;
            }
        }

        if ((bsp_get_tick_ms() - g_homing_stage_start_tick_ms) >= TURNTABLE_HOMING_RESTART_DELAY_MS
            && (g_homing_settle_stable_ms >= TURNTABLE_HOMING_SETTLE_STABLE_MS)) {
            motor_shutdown(true);
            g_homing_stage_start_tick_ms = bsp_get_tick_ms();
            g_homing_settle_last_count = current_count;
            g_homing_stage = APP_HOMING_STAGE_WAIT_SHUTDOWN_RESET;
        }
        break;

    case APP_HOMING_STAGE_WAIT_SHUTDOWN_RESET:
        if ((bsp_get_tick_ms() - g_homing_stage_start_tick_ms) >= TURNTABLE_HOMING_SHUTDOWN_RESET_MS) {
            motor_shutdown(false);
            app_complete_homing(g_homing_settle_last_count);
        }
        break;

    case APP_HOMING_STAGE_IDLE:
    default:
        break;
    }
}


void app_init(void)
{
    g_app_status.state = SYSTEM_STATE_READY;
    g_app_status.current_slot = TURNTABLE_DEFAULT_SLOT;
    g_app_status.slot_valid = false;
    g_app_status.rehome_required = false;
    g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
    g_pending_slot = TURNTABLE_DEFAULT_SLOT;
    app_clear_resume_command();
    app_reset_homing_context();
    g_position_invalid_report_pending = false;
}

void app_task_1ms(void)
{
    app_key_event_t key_event;
    bool slot_estimate_valid = false;
    safety_fault_t fault;
    uint8_t estimated_slot;

    sensor_task_1ms();
    encoder_task_1ms();
    control_task_1ms();
    motor_task_1ms();
    safety_task_1ms(g_app_status.state, g_app_status.slot_valid);

    if (sensor_get_key_event(&key_event)) {
        app_post_key_event(key_event);
    }

    if (safety_get_fault(&fault)) {
        control_stop_move();
        control_set_homing_search_fine(false);
        control_enable_hold_current(false);
        safety_clear_hold_reference();
        app_clear_resume_command();
        app_reset_homing_context();
        g_position_invalid_report_pending = false;
        g_app_status.state = SYSTEM_STATE_FAULT;
        g_app_status.slot_valid = false;
        g_app_status.rehome_required = false;
        g_app_status.fault_code = fault.code;
        return;
    }

    if (safety_is_rehome_required()) {
        control_stop_move();
        control_set_homing_search_fine(false);
        control_enable_hold_current(false);
        safety_clear_hold_reference();
        app_clear_resume_command();
        app_reset_homing_context();
        g_app_status.state = SYSTEM_STATE_REHOME_REQUIRED;
        g_app_status.slot_valid = false;
        g_app_status.rehome_required = true;
        g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
        g_position_invalid_report_pending = true;
        return;
    }

    app_process_homing();
    if (g_app_status.state == SYSTEM_STATE_FAULT) {
        return;
    }

    if (control_take_target_reached_event()) {
        control_enable_hold_current(true);
        safety_set_hold_reference(encoder_get_relative_position());
        g_app_status.current_slot = g_pending_slot;
        g_app_status.slot_valid = true;
        g_app_status.rehome_required = false;
        g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
        g_app_status.state = SYSTEM_STATE_HOLD;
    }

    if (control_is_in_positioning_zone()) {
        g_app_status.state = SYSTEM_STATE_POSITIONING;
    } else if (control_is_move_active() && (g_app_status.state == SYSTEM_STATE_POSITIONING)) {
        g_app_status.state = SYSTEM_STATE_MOVING;
    }

    if (g_app_status.slot_valid
        && !control_is_move_active()
        && ((g_app_status.state == SYSTEM_STATE_READY) || (g_app_status.state == SYSTEM_STATE_HOLD))) {
        estimated_slot = encoder_estimate_slot(&slot_estimate_valid);
        if ((!slot_estimate_valid) || (estimated_slot != g_app_status.current_slot)) {
            control_stop_move();
            control_enable_hold_current(false);
            safety_clear_hold_reference();
            g_app_status.slot_valid = false;
            g_app_status.rehome_required = true;
            g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
            g_app_status.state = SYSTEM_STATE_REHOME_REQUIRED;
            g_position_invalid_report_pending = true;
        }
    }
}

void app_post_command(const app_command_t *cmd)
{
    if (cmd == 0) {
        return;
    }

    switch (cmd->type) {
    case APP_CMD_MOVE_SLOT:
        if ((g_app_status.state == SYSTEM_STATE_REHOME_REQUIRED) || g_app_status.rehome_required) {
            app_start_homing(cmd, false, 0U);
            break;
        }

        control_enable_hold_current(false);
        safety_clear_hold_reference();
        safety_clear_fault();
        app_clear_resume_command();
        app_reset_homing_context();
        control_set_target_slot(cmd->slot);
        g_pending_slot = cmd->slot;
        g_app_status.rehome_required = false;
        g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
        safety_set_motion_timer_start(bsp_get_tick_ms());
        control_start_move();
        g_app_status.state = SYSTEM_STATE_MOVING;
        break;

    case APP_CMD_HOME:
        app_start_homing(0,
            (cmd->value & 0x80U) != 0U,
            (uint8_t)(cmd->value & 0x07U));
        break;

    case APP_CMD_STOP:
        control_stop_move();
        control_set_homing_search_fine(false);
        control_enable_hold_current(false);
        safety_clear_hold_reference();
        safety_set_motion_timer_start(0U);
        g_position_invalid_report_pending = false;
        app_clear_resume_command();
        app_reset_homing_context();
        if (g_app_status.state != SYSTEM_STATE_FAULT) {
            g_app_status.slot_valid = false;
            g_app_status.rehome_required = true;
            g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
            g_app_status.state = SYSTEM_STATE_REHOME_REQUIRED;
        }
        break;

    case APP_CMD_CLEAR_FAULT:
        control_stop_move();
        control_set_homing_search_fine(false);
        control_enable_hold_current(false);
        safety_clear_hold_reference();
        safety_clear_fault();
        app_clear_resume_command();
        app_reset_homing_context();
        g_app_status.slot_valid = false;
        g_app_status.rehome_required = true;
        g_app_status.fault_code = SAFETY_FAULT_CODE_NONE;
        g_app_status.state = SYSTEM_STATE_REHOME_REQUIRED;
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

void app_clear_position_invalid_report_event(void)
{
    g_position_invalid_report_pending = false;
}

system_state_t app_get_state(void)
{
    return g_app_status.state;
}

app_status_t app_get_status(void)
{
    return g_app_status;
}

uint8_t app_get_homing_stage_debug(void)
{
    return (uint8_t)g_homing_stage;
}

uint32_t app_get_last_homing_fail_elapsed_ms(void)
{
    return g_last_homing_fail_elapsed_ms;
}

int32_t app_get_homing_rise_count_debug(void)
{
    return g_homing_debug_rise_count;
}

int32_t app_get_homing_fall_count_debug(void)
{
    return g_homing_debug_fall_count;
}

int32_t app_get_homing_center_reference_debug(void)
{
    return g_homing_debug_center_reference_count;
}

int32_t app_get_homing_center_stop_target_debug(void)
{
    return g_homing_debug_center_stop_target_count;
}

uint8_t app_get_homing_rise_event_count_debug(void)
{
    return g_homing_debug_rise_event_count;
}

uint8_t app_get_homing_fall_event_count_debug(void)
{
    return g_homing_debug_fall_event_count;
}

uint8_t app_get_homing_window_count_debug(void)
{
    return g_homing_debug_window_count;
}
