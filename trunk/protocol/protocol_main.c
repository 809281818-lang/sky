#include "protocol_main.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app_main.h"
#include "bsp_main.h"
#include "common_config.h"
#include "control_main.h"
#include "encoder_main.h"
#include "motor_main.h"
#include "sensor_main.h"

#define PROTOCOL_ASCII_RX_BUFFER_SIZE 64U
#define PROTOCOL_BINARY_RX_BUFFER_SIZE 32U
#define PROTOCOL_FRAME_HEAD 0xA6U
#define PROTOCOL_FRAME_END 0x17U
#define PROTOCOL_FRAME_CMD_REQUEST 0x0BU
#define PROTOCOL_FRAME_CMD_OK 0x8BU
#define PROTOCOL_FRAME_CMD_ERROR 0xABU
#define PROTOCOL_DATA_OFFSET 0x33U
#define PROTOCOL_OPCODE_HOME 0x40U
#define PROTOCOL_OPCODE_SLOT 0x41U
#define PROTOCOL_OPCODE_STOP 0x42U
#define PROTOCOL_OPCODE_STATUS 0x43U
#define PROTOCOL_OPCODE_ENCODER 0x44U
#define PROTOCOL_OPCODE_ERROR_STATE 0x45U
#define PROTOCOL_OPCODE_LOCK_CHANNEL 0x49U
#define PROTOCOL_OPCODE_BROADCAST_SYNC 0x4AU
#define PROTOCOL_DEVICE_ADDR_DEFAULT 0x01U
#define PROTOCOL_MASTER_ADDR_DEFAULT 0x00U
#define PROTOCOL_BROADCAST_ADDR 0xFFU
#define PROTOCOL_RS485_LOCK_BYTE 0xFFU
#define PROTOCOL_RS485_UNLOCK_BYTE 0xFAU
#define PROTOCOL_RS485_MARKER_LEN 4U
#define PROTOCOL_RS485_BACKOFF_MAX_MS 30U
#define PROTOCOL_STATUS_ITEM_STATE 0x01U
#define PROTOCOL_STATUS_ITEM_SLOT_VALID 0x02U
#define PROTOCOL_STATUS_ITEM_CURRENT_SLOT 0x03U
#define PROTOCOL_STATUS_ITEM_FAULT_CODE 0x04U
#define PROTOCOL_STATUS_ITEM_DEBUG_CURRENT_POSITION 0x10U
#define PROTOCOL_STATUS_ITEM_DEBUG_TARGET_POSITION 0x11U
#define PROTOCOL_STATUS_ITEM_DEBUG_POSITION_ERROR 0x12U
#define PROTOCOL_STATUS_ITEM_DEBUG_TARGET_SPEED 0x13U
#define PROTOCOL_STATUS_ITEM_DEBUG_SPEED_FB 0x14U
#define PROTOCOL_STATUS_ITEM_DEBUG_SPEED_ERROR 0x15U
#define PROTOCOL_STATUS_ITEM_DEBUG_SPEED_INTEGRAL 0x16U
#define PROTOCOL_STATUS_ITEM_DEBUG_PWM_COMMAND 0x17U
#define PROTOCOL_STATUS_ITEM_DEBUG_PHOTO_LEVEL 0x18U
#define PROTOCOL_STATUS_ITEM_DEBUG_HOMING_STAGE 0x19U
#define PROTOCOL_STATUS_ITEM_DEBUG_PHOTO_PF15_LEVEL 0x1AU
#define PROTOCOL_STATUS_ITEM_DEBUG_PHOTO_PG4_LEVEL 0x1BU
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_BRAKE 0x1CU
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_SHUTDOWN 0x1DU
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OUTPUTS_ENABLE 0x1EU
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OPEN_LOOP_ENABLE 0x1FU
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OPEN_LOOP_STEP 0x20U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OPEN_LOOP_LATCHED 0x21U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OUTPUTS_LATCHED 0x22U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_STATE 0x23U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_SENSORLESS_STATE 0x24U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_INITIAL_STEP 0x25U
#define PROTOCOL_STATUS_ITEM_DEBUG_ENCODER_A_LEVEL 0x26U
#define PROTOCOL_STATUS_ITEM_DEBUG_ENCODER_B_LEVEL 0x27U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OPEN_LOOP_REVERSE 0x28U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_INITIAL_STEP_OFFSET 0x29U
#define PROTOCOL_STATUS_ITEM_DEBUG_LAST_HOMING_FAIL_MS 0x30U
#define PROTOCOL_STATUS_ITEM_DEBUG_HOMING_RISE_COUNT 0x31U
#define PROTOCOL_STATUS_ITEM_DEBUG_HOMING_FALL_COUNT 0x32U
#define PROTOCOL_STATUS_ITEM_DEBUG_HOMING_CENTER_REFERENCE 0x33U
#define PROTOCOL_STATUS_ITEM_DEBUG_HOMING_CENTER_STOP_TARGET 0x34U
#define PROTOCOL_STATUS_ITEM_DEBUG_HOMING_RISE_EVENT_COUNT 0x35U
#define PROTOCOL_STATUS_ITEM_DEBUG_HOMING_FALL_EVENT_COUNT 0x36U
#define PROTOCOL_STATUS_ITEM_DEBUG_HOMING_WINDOW_COUNT 0x37U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_FILTERED_STATE 0x38U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_EVENT_COUNT 0x39U
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_DELAY_TICKS 0x3AU
#define PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_COMMUTATION_TICKS 0x3BU

typedef enum {
    PENDING_REPLY_NONE = 0,
    PENDING_REPLY_ASCII_SLOT_REPORT,
    PENDING_REPLY_ASCII_MOVE_COMPLETE,
    PENDING_REPLY_BINARY_SLOT_REPORT,
    PENDING_REPLY_BINARY_MOVE_COMPLETE
} protocol_pending_reply_type_t;

typedef enum {
    RS485_PROTOCOL_ASCII = 0,
    RS485_PROTOCOL_BINARY
} protocol_rs485_format_t;

typedef struct {
    bool active;
    protocol_pending_reply_type_t type;
    protocol_port_t port;
    uint8_t slot;
    uint32_t start_tick_ms;
    uint32_t timeout_ms;
    uint8_t target_addr;
    uint8_t source_addr;
    uint8_t opcode;
} protocol_pending_motion_reply_t;

typedef struct {
    bool pending;
    bool waiting_backoff;
    uint32_t due_tick_ms;
    uint8_t target_addr;
    uint8_t source_addr;
    uint8_t cmd_type;
    uint8_t payload[8];
    uint8_t payload_len;
} protocol_active_report_t;

typedef struct {
    bool received;
    bool resync_pending;
    uint8_t master_addr;
    uint8_t slot_valid;
    uint8_t current_slot;
    uint8_t state;
    uint32_t last_tick_ms;
} protocol_broadcast_sync_t;

typedef struct {
    char ascii_line[PROTOCOL_ASCII_RX_BUFFER_SIZE];
    uint16_t ascii_len;
    uint8_t binary_frame[PROTOCOL_BINARY_RX_BUFFER_SIZE];
    uint16_t binary_len;
    uint16_t binary_expected_len;
} protocol_rx_context_t;

static volatile uint16_t g_last_usb_len = 0U;
static volatile protocol_port_t g_last_reply_port = PROTOCOL_PORT_RS485;
static protocol_reply_t g_last_reply = { false, 0U, {0}, 0U };
static protocol_rx_context_t g_rs485_rx = { {0}, 0U, {0}, 0U, 0U };
static protocol_rx_context_t g_usb_rx = { {0}, 0U, {0}, 0U, 0U };
static motion_reply_mode_t g_gstn_reply_mode = (motion_reply_mode_t)TURNTABLE_GSTN_REPLY_MODE_DEFAULT;
static protocol_pending_motion_reply_t g_pending_motion_reply = { false, PENDING_REPLY_NONE, PROTOCOL_PORT_RS485, TURNTABLE_DEFAULT_SLOT, 0U, 0U, 0U, 0U, 0U };
static protocol_active_report_t g_active_report = { false, false, 0U, 0U, 0U, PROTOCOL_FRAME_CMD_OK, {0}, 0U };
static protocol_broadcast_sync_t g_broadcast_sync = { false, false, PROTOCOL_MASTER_ADDR_DEFAULT, 0U, TURNTABLE_DEFAULT_SLOT, (uint8_t)SYSTEM_STATE_READY, 0U };
static protocol_rs485_format_t g_last_rs485_format = RS485_PROTOCOL_ASCII;
static protocol_port_t g_last_ascii_port = PROTOCOL_PORT_RS485;
static uint8_t g_last_binary_target_addr = 0U;
static uint8_t g_last_binary_source_addr = 0U;
static bool g_rs485_bus_locked = false;
static uint8_t g_rs485_ff_count = 0U;
static uint8_t g_rs485_fa_count = 0U;
static uint32_t g_rs485_backoff_seed = 1U;
static const char g_ascii_firmware_version[] = "R VER 0613A4";

static bool protocol_str_equal(const char *lhs, const char *rhs)
{
    while ((*lhs != '\0') && (*rhs != '\0')) {
        if (*lhs != *rhs) {
            return false;
        }
        ++lhs;
        ++rhs;
    }

    return (*lhs == '\0') && (*rhs == '\0');
}

static bool protocol_parse_home_param(const char *param_text, bool *reverse_search, uint8_t *initial_step_offset)
{
    unsigned long numeric_value;
    char *end_ptr;

    if ((reverse_search == 0) || (initial_step_offset == 0)) {
        return false;
    }

    *reverse_search = false;
    *initial_step_offset = 0U;
    if ((param_text == 0) || (*param_text == '\0')) {
        return true;
    }

    if (protocol_str_equal(param_text, "1")) {
        *reverse_search = true;
        return true;
    }

    if (((param_text[0] == 'F') || (param_text[0] == 'f') || (param_text[0] == 'R') || (param_text[0] == 'r'))
        && (param_text[1] != '\0')) {
        numeric_value = strtoul(&param_text[1], &end_ptr, 10);
        if ((*end_ptr != '\0') || (numeric_value > 5UL)) {
            return false;
        }
        *reverse_search = (param_text[0] == 'R') || (param_text[0] == 'r');
        *initial_step_offset = (uint8_t)numeric_value;
        return true;
    }

    return false;
}

static void protocol_send_ascii(protocol_port_t port, const char *text)
{
    protocol_reply_t reply;
    uint16_t index = 0U;

    reply.ok = true;
    reply.code = 0U;

    while ((text[index] != '\0') && (index < (sizeof(reply.payload) - 2U))) {
        reply.payload[index] = (uint8_t)text[index];
        ++index;
    }

    reply.payload[index++] = '\r';
    reply.payload[index++] = '\n';
    reply.payload_len = index;
    protocol_send_reply(port, &reply);
}

static void protocol_clear_pending_motion_reply(void)
{
    g_pending_motion_reply.active = false;
    g_pending_motion_reply.type = PENDING_REPLY_NONE;
    g_pending_motion_reply.port = PROTOCOL_PORT_RS485;
    g_pending_motion_reply.slot = TURNTABLE_DEFAULT_SLOT;
    g_pending_motion_reply.start_tick_ms = 0U;
    g_pending_motion_reply.timeout_ms = 0U;
    g_pending_motion_reply.target_addr = 0U;
    g_pending_motion_reply.source_addr = 0U;
    g_pending_motion_reply.opcode = 0U;
}

static void protocol_clear_active_report(void)
{
    g_active_report.pending = false;
    g_active_report.waiting_backoff = false;
    g_active_report.due_tick_ms = 0U;
    g_active_report.target_addr = 0U;
    g_active_report.source_addr = 0U;
    g_active_report.cmd_type = PROTOCOL_FRAME_CMD_OK;
    g_active_report.payload_len = 0U;
}

static void protocol_clear_pending_replies(void)
{
    protocol_clear_pending_motion_reply();
    protocol_clear_active_report();
    app_clear_position_invalid_report_event();
}

static uint8_t protocol_status_summary_state(void)
{
    return (uint8_t)app_get_state();
}

static uint8_t protocol_status_summary_slot_valid(void)
{
    app_status_t status = app_get_status();

    return status.slot_valid ? 1U : 0U;
}

static uint8_t protocol_status_summary_current_slot(void)
{
    app_status_t status = app_get_status();

    return status.current_slot;
}

static uint8_t protocol_status_summary_fault_code(void)
{
    app_status_t status = app_get_status();

    return (uint8_t)status.fault_code;
}

static bool protocol_get_status_item_u8(uint8_t item, uint8_t *value)
{
    if (value == 0) {
        return false;
    }

    if (item == PROTOCOL_STATUS_ITEM_STATE) {
        *value = protocol_status_summary_state();
    } else if (item == PROTOCOL_STATUS_ITEM_SLOT_VALID) {
        *value = protocol_status_summary_slot_valid();
    } else if (item == PROTOCOL_STATUS_ITEM_CURRENT_SLOT) {
        *value = protocol_status_summary_current_slot();
    } else if (item == PROTOCOL_STATUS_ITEM_FAULT_CODE) {
        *value = protocol_status_summary_fault_code();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_PHOTO_LEVEL) {
        *value = sensor_get_photo_level() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_HOMING_STAGE) {
        *value = app_get_homing_stage_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_PHOTO_PF15_LEVEL) {
        *value = bsp_photo_pf15_get_level() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_PHOTO_PG4_LEVEL) {
        *value = bsp_photo_pg4_get_level() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_BRAKE) {
        *value = bsp_motor_brake_get() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_SHUTDOWN) {
        *value = bsp_motor_shutdown_get() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OUTPUTS_ENABLE) {
        *value = bsp_motor_outputs_are_enabled() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OPEN_LOOP_ENABLE) {
        *value = motor_is_open_loop_commutation_enabled() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OPEN_LOOP_STEP) {
        *value = motor_get_open_loop_step();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OPEN_LOOP_LATCHED) {
        *value = motor_get_open_loop_activity_latched() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OUTPUTS_LATCHED) {
        *value = motor_get_outputs_enable_latched() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_STATE) {
        *value = motor_get_zero_state_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_SENSORLESS_STATE) {
        *value = motor_get_sensorless_state_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_INITIAL_STEP) {
        *value = motor_get_initial_step_latched();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_ENCODER_A_LEVEL) {
        *value = bsp_encoder_a_get_level() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_ENCODER_B_LEVEL) {
        *value = bsp_encoder_b_get_level() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_OPEN_LOOP_REVERSE) {
        *value = motor_get_open_loop_direction_reverse() ? 1U : 0U;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_INITIAL_STEP_OFFSET) {
        *value = motor_get_initial_step_offset();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_HOMING_RISE_EVENT_COUNT) {
        *value = app_get_homing_rise_event_count_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_HOMING_FALL_EVENT_COUNT) {
        *value = app_get_homing_fall_event_count_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_HOMING_WINDOW_COUNT) {
        *value = app_get_homing_window_count_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_FILTERED_STATE) {
        *value = motor_get_zero_filtered_state_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_EVENT_COUNT) {
        *value = motor_get_zero_cross_event_count_debug();
    } else {
        return false;
    }

    return true;
}

static bool protocol_get_status_item_i32(uint8_t item, int32_t *value)
{
    control_debug_status_t debug_status;

    if (value == 0) {
        return false;
    }

    control_get_debug_status(&debug_status);
    if (item == PROTOCOL_STATUS_ITEM_DEBUG_CURRENT_POSITION) {
        *value = debug_status.current_position;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_TARGET_POSITION) {
        *value = debug_status.target_position;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_POSITION_ERROR) {
        *value = debug_status.position_error;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_TARGET_SPEED) {
        *value = debug_status.target_speed_counts_per_s;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_SPEED_FB) {
        *value = debug_status.speed_counts_per_s;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_SPEED_ERROR) {
        *value = debug_status.speed_error;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_SPEED_INTEGRAL) {
        *value = debug_status.speed_integral;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_PWM_COMMAND) {
        *value = (int32_t)debug_status.pwm_command;
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_LAST_HOMING_FAIL_MS) {
        *value = (int32_t)app_get_last_homing_fail_elapsed_ms();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_HOMING_RISE_COUNT) {
        *value = app_get_homing_rise_count_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_HOMING_FALL_COUNT) {
        *value = app_get_homing_fall_count_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_HOMING_CENTER_REFERENCE) {
        *value = app_get_homing_center_reference_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_HOMING_CENTER_STOP_TARGET) {
        *value = app_get_homing_center_stop_target_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_DELAY_TICKS) {
        *value = (int32_t)motor_get_zero_delay_target_ticks_debug();
    } else if (item == PROTOCOL_STATUS_ITEM_DEBUG_MOTOR_ZERO_COMMUTATION_TICKS) {
        *value = (int32_t)motor_get_zero_ticks_since_commutation_debug();
    } else {
        return false;
    }

    return true;
}

static bool protocol_target_addr_matches(uint8_t target_addr)
{
    return (target_addr == PROTOCOL_DEVICE_ADDR_DEFAULT) || (target_addr == PROTOCOL_BROADCAST_ADDR);
}

static uint8_t protocol_get_local_source_addr(uint8_t received_target_addr)
{
    if (received_target_addr == PROTOCOL_BROADCAST_ADDR) {
        return PROTOCOL_DEVICE_ADDR_DEFAULT;
    }

    return received_target_addr;
}

static void protocol_reset_rx_context(protocol_rx_context_t *ctx)
{
    if (ctx == 0) {
        return;
    }

    ctx->ascii_len = 0U;
    ctx->binary_len = 0U;
    ctx->binary_expected_len = 0U;
}

static void protocol_rs485_track_marker_byte(uint8_t byte)
{
    if (byte == PROTOCOL_RS485_LOCK_BYTE) {
        if (g_rs485_ff_count < PROTOCOL_RS485_MARKER_LEN) {
            ++g_rs485_ff_count;
        }
        g_rs485_fa_count = 0U;
        if (g_rs485_ff_count >= PROTOCOL_RS485_MARKER_LEN) {
            g_rs485_bus_locked = true;
        }
        return;
    }

    if (byte == PROTOCOL_RS485_UNLOCK_BYTE) {
        if (g_rs485_fa_count < PROTOCOL_RS485_MARKER_LEN) {
            ++g_rs485_fa_count;
        }
        g_rs485_ff_count = 0U;
        if (g_rs485_fa_count >= PROTOCOL_RS485_MARKER_LEN) {
            g_rs485_bus_locked = false;
            if (g_active_report.pending) {
                g_active_report.waiting_backoff = false;
            }
        }
        return;
    }

    g_rs485_ff_count = 0U;
    g_rs485_fa_count = 0U;
}

static uint32_t protocol_next_backoff_ms(void)
{
    g_rs485_backoff_seed = (g_rs485_backoff_seed * 1103515245UL) + 12345UL + bsp_get_tick_ms();
    return (g_rs485_backoff_seed % (PROTOCOL_RS485_BACKOFF_MAX_MS + 1U));
}

static void protocol_send_rs485_marker(uint8_t marker)
{
    uint8_t index;

    bsp_rs485_set_tx_mode(true);
    for (index = 0U; index < PROTOCOL_RS485_MARKER_LEN; ++index) {
        bsp_rs485_write_byte(marker);
    }
    while (!bsp_rs485_tx_complete()) {
    }
    bsp_rs485_set_tx_mode(false);
}

static uint8_t protocol_binary_checksum(const uint8_t *buf, uint16_t len)
{
    uint16_t index;
    uint32_t sum = 0U;

    for (index = 0U; index < len; ++index) {
        sum += buf[index];
    }

    return (uint8_t)(sum & 0xFFU);
}

static void protocol_send_binary(protocol_port_t port,
    uint8_t target_addr,
    uint8_t source_addr,
    uint8_t cmd_type,
    const uint8_t *data,
    uint8_t data_len,
    bool prepend_lock,
    bool append_unlock)
{
    protocol_reply_t reply;
    uint16_t index;

    if ((uint16_t)(data_len + 8U) > sizeof(reply.payload)) {
        return;
    }

    reply.ok = true;
    reply.code = 0U;
    reply.payload[0] = PROTOCOL_FRAME_HEAD;
    reply.payload[1] = target_addr;
    reply.payload[2] = source_addr;
    reply.payload[3] = PROTOCOL_FRAME_HEAD;
    reply.payload[4] = cmd_type;
    reply.payload[5] = data_len;

    for (index = 0U; index < data_len; ++index) {
        reply.payload[6U + index] = (uint8_t)(data[index] + PROTOCOL_DATA_OFFSET);
    }

    reply.payload[6U + data_len] = protocol_binary_checksum(reply.payload, (uint16_t)(6U + data_len));
    reply.payload[7U + data_len] = PROTOCOL_FRAME_END;
    reply.payload_len = (uint16_t)(8U + data_len);
    if ((port == PROTOCOL_PORT_RS485) && prepend_lock) {
        protocol_send_rs485_marker(PROTOCOL_RS485_LOCK_BYTE);
        g_rs485_bus_locked = true;
    }
    protocol_send_reply(port, &reply);
    if ((port == PROTOCOL_PORT_RS485) && append_unlock) {
        protocol_send_rs485_marker(PROTOCOL_RS485_UNLOCK_BYTE);
        g_rs485_bus_locked = false;
        g_rs485_ff_count = 0U;
        g_rs485_fa_count = 0U;
    }
}

static void protocol_send_binary_exec_ok(protocol_port_t port, uint8_t target_addr, uint8_t source_addr, uint8_t opcode)
{
    uint8_t data[2];

    data[0] = opcode;
    data[1] = 0x99U;
    protocol_send_binary(port, target_addr, source_addr, PROTOCOL_FRAME_CMD_OK, data, 2U, false, true);
}

static void protocol_send_binary_read_reply(protocol_port_t port, uint8_t target_addr, uint8_t source_addr, uint8_t opcode, uint8_t value)
{
    uint8_t data[2];

    data[0] = opcode;
    data[1] = value;
    protocol_send_binary(port, target_addr, source_addr, PROTOCOL_FRAME_CMD_OK, data, 2U, false, true);
}

static void protocol_send_binary_data_reply(protocol_port_t port,
    uint8_t target_addr,
    uint8_t source_addr,
    const uint8_t *data,
    uint8_t data_len)
{
    protocol_send_binary(port, target_addr, source_addr, PROTOCOL_FRAME_CMD_OK, data, data_len, false, true);
}

static void protocol_send_binary_i32_status_reply(protocol_port_t port,
    uint8_t target_addr,
    uint8_t source_addr,
    uint8_t item,
    int32_t value)
{
    uint8_t data[6];
    uint32_t raw_value = (uint32_t)value;

    data[0] = PROTOCOL_OPCODE_STATUS;
    data[1] = item;
    data[2] = (uint8_t)(raw_value & 0xFFU);
    data[3] = (uint8_t)((raw_value >> 8) & 0xFFU);
    data[4] = (uint8_t)((raw_value >> 16) & 0xFFU);
    data[5] = (uint8_t)((raw_value >> 24) & 0xFFU);
    protocol_send_binary_data_reply(port, target_addr, source_addr, data, 6U);
}

static void protocol_send_binary_error(protocol_port_t port, uint8_t target_addr, uint8_t source_addr, uint8_t opcode, uint8_t error_code)
{
    uint8_t data[2];

    data[0] = opcode;
    data[1] = error_code;
    protocol_send_binary(port, target_addr, source_addr, PROTOCOL_FRAME_CMD_ERROR, data, 2U, false, true);
}

static void protocol_send_binary_lock_command(uint8_t target_addr, uint8_t source_addr)
{
    uint8_t data[1];

    data[0] = PROTOCOL_OPCODE_LOCK_CHANNEL;
    protocol_send_binary(PROTOCOL_PORT_RS485, target_addr, source_addr, PROTOCOL_FRAME_CMD_REQUEST, data, 1U, true, false);
}

static void protocol_queue_binary_active_report(uint8_t cmd_type,
    uint8_t target_addr,
    uint8_t source_addr,
    const uint8_t *payload,
    uint8_t payload_len)
{
    uint8_t index;

    if ((payload == 0) || (payload_len == 0U) || (payload_len > sizeof(g_active_report.payload))) {
        return;
    }

    g_active_report.pending = true;
    g_active_report.waiting_backoff = false;
    g_active_report.due_tick_ms = 0U;
    g_active_report.target_addr = target_addr;
    g_active_report.source_addr = source_addr;
    g_active_report.cmd_type = cmd_type;
    g_active_report.payload_len = payload_len;
    for (index = 0U; index < payload_len; ++index) {
        g_active_report.payload[index] = payload[index];
    }
}

static void protocol_queue_binary_read_active_report(uint8_t target_addr,
    uint8_t source_addr,
    uint8_t opcode,
    uint8_t value)
{
    uint8_t data[2];

    data[0] = opcode;
    data[1] = value;
    protocol_queue_binary_active_report(PROTOCOL_FRAME_CMD_OK, target_addr, source_addr, data, 2U);
}

static void protocol_queue_binary_exec_ok_active_report(uint8_t target_addr,
    uint8_t source_addr,
    uint8_t opcode)
{
    uint8_t data[2];

    data[0] = opcode;
    data[1] = 0x99U;
    protocol_queue_binary_active_report(PROTOCOL_FRAME_CMD_OK, target_addr, source_addr, data, 2U);
}

static void protocol_queue_binary_error_active_report(uint8_t target_addr,
    uint8_t source_addr,
    uint8_t opcode,
    uint8_t error_code)
{
    uint8_t data[2];

    data[0] = opcode;
    data[1] = error_code;
    protocol_queue_binary_active_report(PROTOCOL_FRAME_CMD_ERROR, target_addr, source_addr, data, 2U);
}

static void protocol_queue_binary_status_summary_active_report(uint8_t target_addr, uint8_t source_addr)
{
    uint8_t data[5];

    data[0] = PROTOCOL_OPCODE_STATUS;
    data[1] = protocol_status_summary_state();
    data[2] = protocol_status_summary_slot_valid();
    data[3] = protocol_status_summary_current_slot();
    data[4] = protocol_status_summary_fault_code();
    protocol_queue_binary_active_report(PROTOCOL_FRAME_CMD_OK, target_addr, source_addr, data, 5U);
}

static void protocol_handle_binary_broadcast_sync(uint8_t source_addr, const uint8_t *data, uint8_t data_len)
{
    app_status_t status;
    uint8_t local_slot_valid;
    uint8_t local_slot;
    uint8_t local_state;

    if (data_len != 4U) {
        return;
    }

    status = app_get_status();
    local_slot_valid = status.slot_valid ? 1U : 0U;
    local_slot = status.current_slot;
    local_state = (uint8_t)status.state;

    g_broadcast_sync.received = true;
    g_broadcast_sync.master_addr = source_addr;
    g_broadcast_sync.slot_valid = data[1];
    g_broadcast_sync.current_slot = data[2];
    g_broadcast_sync.state = data[3];
    g_broadcast_sync.last_tick_ms = bsp_get_tick_ms();

    if ((local_slot_valid != data[1])
        || (local_slot != data[2])
        || (local_state != data[3])) {
        g_broadcast_sync.resync_pending = true;
        if (source_addr != PROTOCOL_BROADCAST_ADDR) {
            g_last_rs485_format = RS485_PROTOCOL_BINARY;
            g_last_binary_target_addr = PROTOCOL_DEVICE_ADDR_DEFAULT;
            g_last_binary_source_addr = source_addr;
        }
    } else {
        g_broadcast_sync.resync_pending = false;
    }
}

static void protocol_handle_binary_status(protocol_port_t port,
    uint8_t target_addr,
    uint8_t source_addr,
    const uint8_t *data,
    uint8_t data_len)
{
    uint8_t reply[5];
    uint8_t item_value;
    int32_t debug_value;

    if (data_len == 1U) {
        reply[0] = PROTOCOL_OPCODE_STATUS;
        reply[1] = protocol_status_summary_state();
        reply[2] = protocol_status_summary_slot_valid();
        reply[3] = protocol_status_summary_current_slot();
        reply[4] = protocol_status_summary_fault_code();
        protocol_send_binary_data_reply(port, source_addr, target_addr, reply, 5U);
        return;
    }

    if (data_len != 2U) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_STATUS, 2U);
        return;
    }

    reply[0] = PROTOCOL_OPCODE_STATUS;
    reply[1] = data[1];
    if (protocol_get_status_item_u8(data[1], &item_value)) {
        reply[2] = item_value;
        protocol_send_binary_data_reply(port, source_addr, target_addr, reply, 3U);
        return;
    }

    if (protocol_get_status_item_i32(data[1], &debug_value)) {
        protocol_send_binary_i32_status_reply(port, source_addr, target_addr, data[1], debug_value);
        return;
    }

    protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_STATUS, 2U);
}

static void protocol_handle_stat(protocol_port_t port, const char *param_text)
{
    unsigned long item_value;
    char *end_ptr;
    char reply_text[16];
    uint8_t item_u8;
    int32_t item_i32;

    if ((param_text == 0) || (*param_text == '\0')) {
        (void)snprintf(reply_text,
            sizeof(reply_text),
            "R %u %u %u %u",
            (unsigned int)protocol_status_summary_state(),
            (unsigned int)protocol_status_summary_slot_valid(),
            (unsigned int)protocol_status_summary_current_slot(),
            (unsigned int)protocol_status_summary_fault_code());
        protocol_send_ascii(port, reply_text);
        return;
    }

    item_value = strtoul(param_text, &end_ptr, 10);
    if ((*param_text == '\0') || (*end_ptr != '\0') || (item_value > 255UL)) {
        protocol_send_ascii(port, "ERR-2");
        return;
    }

    if (protocol_get_status_item_u8((uint8_t)item_value, &item_u8)) {
        (void)snprintf(reply_text, sizeof(reply_text), "R %u", (unsigned int)item_u8);
        protocol_send_ascii(port, reply_text);
        return;
    }

    if (protocol_get_status_item_i32((uint8_t)item_value, &item_i32)) {
        (void)snprintf(reply_text, sizeof(reply_text), "R %ld", (long)item_i32);
        protocol_send_ascii(port, reply_text);
        return;
    }

    protocol_send_ascii(port, "ERR-2");
}

static void protocol_handle_errr(protocol_port_t port, const char *param_text)
{
    app_command_t cmd;
    app_status_t status;
    unsigned long clear_value;
    char *end_ptr;
    char reply_text[12];

    if ((param_text == 0) || (*param_text == '\0')) {
        status = app_get_status();
        (void)snprintf(reply_text, sizeof(reply_text), "R %u", (unsigned int)status.fault_code);
        protocol_send_ascii(port, reply_text);
        return;
    }

    clear_value = strtoul(param_text, &end_ptr, 10);
    if ((*param_text == '\0') || (*end_ptr != '\0') || (clear_value != 1UL)) {
        protocol_send_ascii(port, "ERR-2");
        return;
    }

    protocol_clear_pending_replies();
    cmd.type = APP_CMD_CLEAR_FAULT;
    cmd.slot = 0U;
    cmd.value = 0U;
    cmd.port = port;
    app_post_command(&cmd);
    protocol_send_ascii(port, "0");
}

static void protocol_handle_stop(protocol_port_t port, const char *param_text)
{
    app_command_t cmd;

    if ((param_text != 0) && (*param_text != '\0')) {
        protocol_send_ascii(port, "ERR-2");
        return;
    }

    protocol_clear_pending_replies();
    cmd.type = APP_CMD_STOP;
    cmd.slot = 0U;
    cmd.value = 0U;
    cmd.port = port;
    app_post_command(&cmd);
    protocol_send_ascii(port, "0");
}

static void protocol_handle_ver(protocol_port_t port, const char *param_text)
{
    if ((param_text != 0) && (*param_text != '\0')) {
        protocol_send_ascii(port, "ERR-2");
        return;
    }

    protocol_send_ascii(port, g_ascii_firmware_version);
}

static void protocol_handle_binary_encoder(protocol_port_t port,
    uint8_t target_addr,
    uint8_t source_addr,
    uint8_t data_len)
{
    int32_t position;
    uint8_t reply[5];

    if (data_len != 1U) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_ENCODER, 2U);
        return;
    }

    position = encoder_get_relative_position();
    reply[0] = PROTOCOL_OPCODE_ENCODER;
    reply[1] = (uint8_t)((uint32_t)position & 0xFFU);
    reply[2] = (uint8_t)(((uint32_t)position >> 8) & 0xFFU);
    reply[3] = (uint8_t)(((uint32_t)position >> 16) & 0xFFU);
    reply[4] = (uint8_t)(((uint32_t)position >> 24) & 0xFFU);
    protocol_send_binary_data_reply(port, source_addr, target_addr, reply, 5U);
}

static void protocol_handle_binary_error_state(protocol_port_t port,
    uint8_t target_addr,
    uint8_t source_addr,
    const uint8_t *data,
    uint8_t data_len)
{
    app_command_t cmd;
    uint8_t reply[2];

    if (data_len == 1U) {
        reply[0] = PROTOCOL_OPCODE_ERROR_STATE;
        reply[1] = protocol_status_summary_fault_code();
        protocol_send_binary_data_reply(port, source_addr, target_addr, reply, 2U);
        return;
    }

    if ((data_len != 2U) || (data[1] != 0x01U)) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_ERROR_STATE, 2U);
        return;
    }

    protocol_clear_pending_replies();
    cmd.type = APP_CMD_CLEAR_FAULT;
    cmd.slot = 0U;
    cmd.value = 0U;
    cmd.port = port;
    app_post_command(&cmd);
    protocol_send_binary_exec_ok(port, source_addr, target_addr, PROTOCOL_OPCODE_ERROR_STATE);
}

static void protocol_handle_binary_stop(protocol_port_t port,
    uint8_t target_addr,
    uint8_t source_addr,
    uint8_t data_len)
{
    app_command_t cmd;

    if (data_len != 1U) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_STOP, 2U);
        return;
    }

    protocol_clear_pending_replies();
    cmd.type = APP_CMD_STOP;
    cmd.slot = 0U;
    cmd.value = 0U;
    cmd.port = port;
    app_post_command(&cmd);

    if (port == PROTOCOL_PORT_RS485) {
        g_last_rs485_format = RS485_PROTOCOL_BINARY;
        g_last_binary_target_addr = target_addr;
        g_last_binary_source_addr = source_addr;
    }

    protocol_send_binary_exec_ok(port, source_addr, target_addr, PROTOCOL_OPCODE_STOP);
}

static void protocol_handle_gstn(protocol_port_t port, const char *param_text)
{
    app_command_t cmd;
    app_status_t status;
    unsigned long slot_value;
    char *end_ptr;
    char reply_text[12];
    uint32_t completion_timeout_ms;

    if ((param_text == 0) || (*param_text == '\0')) {
        status = app_get_status();
        if (control_is_move_active()) {
            protocol_send_ascii(port, "ERR-9");
            return;
        }
        if (!status.slot_valid) {
            protocol_send_ascii(port, "ERR-0");
            return;
        }

        (void)snprintf(reply_text, sizeof(reply_text), "R %u", (unsigned int)status.current_slot);
        protocol_send_ascii(port, reply_text);
        return;
    }

    slot_value = strtoul(param_text, &end_ptr, 10);
    if ((*param_text == '\0') || (*end_ptr != '\0') || (slot_value < 1UL) || (slot_value > TURNTABLE_SLOT_COUNT)) {
        protocol_send_ascii(port, "ERR-2");
        return;
    }

    if (g_pending_motion_reply.active) {
        protocol_send_ascii(port, "ERR-9");
        return;
    }

    cmd.type = APP_CMD_MOVE_SLOT;
    cmd.slot = (uint8_t)slot_value;
    cmd.value = 0U;
    cmd.port = port;
    status = app_get_status();
    completion_timeout_ms = status.rehome_required
        ? (TURNTABLE_HOMING_TIMEOUT_MS + TURNTABLE_MOTION_TIMEOUT_MS)
        : TURNTABLE_MOTION_TIMEOUT_MS;
    app_post_command(&cmd);

    if (g_gstn_reply_mode == MOTION_REPLY_MODE_IMMEDIATE) {
        protocol_send_ascii(port, "R ACK");
        g_pending_motion_reply.active = true;
        g_pending_motion_reply.type = PENDING_REPLY_ASCII_SLOT_REPORT;
        g_pending_motion_reply.port = port;
        g_pending_motion_reply.slot = cmd.slot;
        g_pending_motion_reply.start_tick_ms = bsp_get_tick_ms();
        g_pending_motion_reply.timeout_ms = completion_timeout_ms;
    } else {
        g_pending_motion_reply.active = true;
        g_pending_motion_reply.type = PENDING_REPLY_ASCII_MOVE_COMPLETE;
        g_pending_motion_reply.port = port;
        g_pending_motion_reply.slot = cmd.slot;
        g_pending_motion_reply.start_tick_ms = bsp_get_tick_ms();
        g_pending_motion_reply.timeout_ms = completion_timeout_ms;
    }
}

static void protocol_handle_home(protocol_port_t port, const char *param_text)
{
    app_command_t cmd;
    bool reverse_search = false;
    uint8_t initial_step_offset = 0U;

    if (!protocol_parse_home_param(param_text, &reverse_search, &initial_step_offset)) {
        protocol_send_ascii(port, "ERR-2");
        return;
    }

    if (g_pending_motion_reply.active) {
        protocol_send_ascii(port, "ERR-9");
        return;
    }

    cmd.type = APP_CMD_HOME;
    cmd.slot = TURNTABLE_DEFAULT_SLOT;
    cmd.value = (uint32_t)initial_step_offset;
    if (reverse_search) {
        cmd.value |= 0x80U;
    }
    cmd.port = port;
    app_post_command(&cmd);

    if (g_gstn_reply_mode == MOTION_REPLY_MODE_IMMEDIATE) {
        protocol_send_ascii(port, "R ACK");
        g_pending_motion_reply.active = true;
        g_pending_motion_reply.type = PENDING_REPLY_ASCII_SLOT_REPORT;
        g_pending_motion_reply.port = port;
        g_pending_motion_reply.slot = TURNTABLE_DEFAULT_SLOT;
        g_pending_motion_reply.start_tick_ms = bsp_get_tick_ms();
        g_pending_motion_reply.timeout_ms = TURNTABLE_HOMING_TIMEOUT_MS;
    } else {
        g_pending_motion_reply.active = true;
        g_pending_motion_reply.type = PENDING_REPLY_ASCII_MOVE_COMPLETE;
        g_pending_motion_reply.port = port;
        g_pending_motion_reply.slot = TURNTABLE_DEFAULT_SLOT;
        g_pending_motion_reply.start_tick_ms = bsp_get_tick_ms();
        g_pending_motion_reply.timeout_ms = TURNTABLE_HOMING_TIMEOUT_MS;
    }
}

static void protocol_handle_binary_slot(protocol_port_t port,
    uint8_t target_addr,
    uint8_t source_addr,
    const uint8_t *data,
    uint8_t data_len)
{
    app_command_t cmd;
    app_status_t status;
    uint32_t completion_timeout_ms;

    if (data_len == 1U) {
        status = app_get_status();
        if (control_is_move_active()) {
            protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_SLOT, 9U);
            return;
        }
        if (!status.slot_valid) {
            protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_SLOT, 0U);
            return;
        }

        protocol_send_binary_read_reply(port, source_addr, target_addr, PROTOCOL_OPCODE_SLOT, status.current_slot);
        return;
    }

    if (data_len != 2U) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_SLOT, 2U);
        return;
    }

    if ((data[1] < 1U) || (data[1] > TURNTABLE_SLOT_COUNT)) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_SLOT, 2U);
        return;
    }

    if (g_pending_motion_reply.active) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_SLOT, 9U);
        return;
    }

    cmd.type = APP_CMD_MOVE_SLOT;
    cmd.slot = data[1];
    cmd.value = 0U;
    cmd.port = port;
    status = app_get_status();
    completion_timeout_ms = status.rehome_required
        ? (TURNTABLE_HOMING_TIMEOUT_MS + TURNTABLE_MOTION_TIMEOUT_MS)
        : TURNTABLE_MOTION_TIMEOUT_MS;
    app_post_command(&cmd);

    if (port == PROTOCOL_PORT_RS485) {
        g_last_rs485_format = RS485_PROTOCOL_BINARY;
        g_last_binary_target_addr = target_addr;
        g_last_binary_source_addr = source_addr;
    }

    if (g_gstn_reply_mode == MOTION_REPLY_MODE_IMMEDIATE) {
        protocol_send_binary_exec_ok(port, source_addr, target_addr, PROTOCOL_OPCODE_SLOT);
        g_pending_motion_reply.active = true;
        g_pending_motion_reply.type = PENDING_REPLY_BINARY_SLOT_REPORT;
        g_pending_motion_reply.port = port;
        g_pending_motion_reply.slot = cmd.slot;
        g_pending_motion_reply.start_tick_ms = bsp_get_tick_ms();
        g_pending_motion_reply.timeout_ms = completion_timeout_ms;
        g_pending_motion_reply.target_addr = source_addr;
        g_pending_motion_reply.source_addr = target_addr;
        g_pending_motion_reply.opcode = PROTOCOL_OPCODE_SLOT;
    } else {
        g_pending_motion_reply.active = true;
        g_pending_motion_reply.type = PENDING_REPLY_BINARY_MOVE_COMPLETE;
        g_pending_motion_reply.port = port;
        g_pending_motion_reply.slot = cmd.slot;
        g_pending_motion_reply.start_tick_ms = bsp_get_tick_ms();
        g_pending_motion_reply.timeout_ms = completion_timeout_ms;
        g_pending_motion_reply.target_addr = source_addr;
        g_pending_motion_reply.source_addr = target_addr;
        g_pending_motion_reply.opcode = PROTOCOL_OPCODE_SLOT;
    }
}

static void protocol_handle_binary_home(protocol_port_t port, uint8_t target_addr, uint8_t source_addr, uint8_t data_len)
{
    app_command_t cmd;

    if (data_len != 1U) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_HOME, 2U);
        return;
    }

    if (g_pending_motion_reply.active) {
        protocol_send_binary_error(port, source_addr, target_addr, PROTOCOL_OPCODE_HOME, 9U);
        return;
    }

    cmd.type = APP_CMD_HOME;
    cmd.slot = TURNTABLE_DEFAULT_SLOT;
    cmd.value = 0U;
    cmd.port = port;
    app_post_command(&cmd);

    if (port == PROTOCOL_PORT_RS485) {
        g_last_rs485_format = RS485_PROTOCOL_BINARY;
        g_last_binary_target_addr = target_addr;
        g_last_binary_source_addr = source_addr;
    }

    if (g_gstn_reply_mode == MOTION_REPLY_MODE_IMMEDIATE) {
        protocol_send_binary_exec_ok(port, source_addr, target_addr, PROTOCOL_OPCODE_HOME);
        g_pending_motion_reply.active = true;
        g_pending_motion_reply.type = PENDING_REPLY_BINARY_SLOT_REPORT;
        g_pending_motion_reply.port = port;
        g_pending_motion_reply.slot = TURNTABLE_DEFAULT_SLOT;
        g_pending_motion_reply.start_tick_ms = bsp_get_tick_ms();
        g_pending_motion_reply.timeout_ms = TURNTABLE_HOMING_TIMEOUT_MS;
        g_pending_motion_reply.target_addr = source_addr;
        g_pending_motion_reply.source_addr = target_addr;
        g_pending_motion_reply.opcode = PROTOCOL_OPCODE_SLOT;
    } else {
        g_pending_motion_reply.active = true;
        g_pending_motion_reply.type = PENDING_REPLY_BINARY_MOVE_COMPLETE;
        g_pending_motion_reply.port = port;
        g_pending_motion_reply.slot = TURNTABLE_DEFAULT_SLOT;
        g_pending_motion_reply.start_tick_ms = bsp_get_tick_ms();
        g_pending_motion_reply.timeout_ms = TURNTABLE_HOMING_TIMEOUT_MS;
        g_pending_motion_reply.target_addr = source_addr;
        g_pending_motion_reply.source_addr = target_addr;
        g_pending_motion_reply.opcode = PROTOCOL_OPCODE_HOME;
    }
}

static void protocol_handle_binary_frame(protocol_port_t port, const uint8_t *frame, uint16_t len)
{
    uint8_t data_len;
    uint8_t opcode = 0U;
    uint8_t data[8];
    uint8_t index;

    if ((len < 8U) || (frame[0] != PROTOCOL_FRAME_HEAD) || (frame[3] != PROTOCOL_FRAME_HEAD)) {
        return;
    }

    if (!protocol_target_addr_matches(frame[1])) {
        return;
    }

    data_len = frame[5];
    if (len != (uint16_t)(8U + data_len)) {
        return;
    }

    if (data_len > sizeof(data)) {
        protocol_send_binary_error(port, frame[2], frame[1], 0x00U, 2U);
        return;
    }

    if (frame[7U + data_len] != PROTOCOL_FRAME_END) {
        opcode = (data_len > 0U) ? (uint8_t)(frame[6] - PROTOCOL_DATA_OFFSET) : 0x00U;
        protocol_send_binary_error(port, frame[2], frame[1], opcode, 7U);
        return;
    }

    if (frame[6U + data_len] != protocol_binary_checksum(frame, (uint16_t)(6U + data_len))) {
        opcode = (data_len > 0U) ? (uint8_t)(frame[6] - PROTOCOL_DATA_OFFSET) : 0x00U;
        protocol_send_binary_error(port, frame[2], frame[1], opcode, 6U);
        return;
    }

    for (index = 0U; index < data_len; ++index) {
        data[index] = (uint8_t)(frame[6U + index] - PROTOCOL_DATA_OFFSET);
    }

    opcode = (data_len > 0U) ? data[0] : 0x00U;
    if (frame[4] != PROTOCOL_FRAME_CMD_REQUEST) {
        protocol_send_binary_error(port, frame[2], frame[1], opcode, 3U);
        return;
    }

    if (opcode == PROTOCOL_OPCODE_LOCK_CHANNEL) {
        return;
    } else if (opcode == PROTOCOL_OPCODE_BROADCAST_SYNC) {
        protocol_handle_binary_broadcast_sync(frame[2], data, data_len);
        return;
    } else if (opcode == PROTOCOL_OPCODE_SLOT) {
        protocol_handle_binary_slot(port, frame[1], frame[2], data, data_len);
    } else if (opcode == PROTOCOL_OPCODE_HOME) {
        protocol_handle_binary_home(port, frame[1], frame[2], data_len);
    } else if (opcode == PROTOCOL_OPCODE_STOP) {
        protocol_handle_binary_stop(port, frame[1], frame[2], data_len);
    } else if (opcode == PROTOCOL_OPCODE_STATUS) {
        protocol_handle_binary_status(port, frame[1], frame[2], data, data_len);
    } else if (opcode == PROTOCOL_OPCODE_ENCODER) {
        protocol_handle_binary_encoder(port, frame[1], frame[2], data_len);
    } else if (opcode == PROTOCOL_OPCODE_ERROR_STATE) {
        protocol_handle_binary_error_state(port, frame[1], frame[2], data, data_len);
    } else {
        protocol_send_binary_error(port, frame[2], frame[1], opcode, 3U);
    }
}

static void protocol_handle_ascii_line(protocol_port_t port, char *line)
{
    char *cmd_text = line;
    char *param_text = 0;
    char *space_ptr = 0;

    while ((*cmd_text == ' ') || (*cmd_text == '\t')) {
        ++cmd_text;
    }

    if (*cmd_text == '\0') {
        return;
    }

    g_last_ascii_port = port;
    if (port == PROTOCOL_PORT_RS485) {
        g_last_rs485_format = RS485_PROTOCOL_ASCII;
    }

    space_ptr = cmd_text;
    while ((*space_ptr != '\0') && (*space_ptr != ' ') && (*space_ptr != '\t')) {
        ++space_ptr;
    }

    if (*space_ptr != '\0') {
        *space_ptr = '\0';
        param_text = space_ptr + 1;
        while ((*param_text == ' ') || (*param_text == '\t')) {
            ++param_text;
        }
    }

    if (protocol_str_equal(cmd_text, "STAT")) {
        protocol_handle_stat(port, param_text);
    } else if (protocol_str_equal(cmd_text, "VER")) {
        protocol_handle_ver(port, param_text);
    } else if (protocol_str_equal(cmd_text, "ERRR")) {
        protocol_handle_errr(port, param_text);
    } else if (protocol_str_equal(cmd_text, "STOP")) {
        protocol_handle_stop(port, param_text);
    } else if (protocol_str_equal(cmd_text, "GSTN")) {
        protocol_handle_gstn(port, param_text);
    } else if (protocol_str_equal(cmd_text, "HOME") || protocol_str_equal(cmd_text, "GHOM")) {
        protocol_handle_home(port, param_text);
    } else {
        protocol_send_ascii(port, "ERR-3");
    }
}

static void protocol_process_rx_byte(protocol_port_t port, protocol_rx_context_t *ctx, uint8_t byte)
{
    if (ctx == 0) {
        return;
    }

    if (port == PROTOCOL_PORT_RS485) {
        protocol_rs485_track_marker_byte(byte);

        if ((ctx->ascii_len == 0U) && ((byte == PROTOCOL_RS485_LOCK_BYTE) || (byte == PROTOCOL_RS485_UNLOCK_BYTE))) {
            return;
        }
    }

    if ((ctx->binary_len > 0U) || ((ctx->ascii_len == 0U) && (byte == PROTOCOL_FRAME_HEAD))) {
        if (ctx->binary_len == 0U) {
            ctx->binary_frame[0] = byte;
            ctx->binary_len = 1U;
            ctx->binary_expected_len = 0U;
            return;
        }

        if (ctx->binary_len < PROTOCOL_BINARY_RX_BUFFER_SIZE) {
            ctx->binary_frame[ctx->binary_len++] = byte;
        } else {
            ctx->binary_len = 0U;
            ctx->binary_expected_len = 0U;
            return;
        }

        if (ctx->binary_len == 6U) {
            ctx->binary_expected_len = (uint16_t)(8U + ctx->binary_frame[5]);
            if (ctx->binary_expected_len > PROTOCOL_BINARY_RX_BUFFER_SIZE) {
                ctx->binary_len = 0U;
                ctx->binary_expected_len = 0U;
                return;
            }
        }

        if ((ctx->binary_expected_len > 0U) && (ctx->binary_len >= ctx->binary_expected_len)) {
            protocol_handle_binary_frame(port, ctx->binary_frame, ctx->binary_expected_len);
            ctx->binary_len = 0U;
            ctx->binary_expected_len = 0U;
        }
        return;
    }

    if ((byte == '\r') || (byte == '\n')) {
        if (ctx->ascii_len > 0U) {
            ctx->ascii_line[ctx->ascii_len] = '\0';
            protocol_handle_ascii_line(port, ctx->ascii_line);
            ctx->ascii_len = 0U;
        }
        return;
    }

    if (ctx->ascii_len < (PROTOCOL_ASCII_RX_BUFFER_SIZE - 1U)) {
        ctx->ascii_line[ctx->ascii_len++] = (char)byte;
    } else {
        ctx->ascii_len = 0U;
        protocol_send_ascii(port, "ERR-2");
    }
}

void protocol_init(void)
{
    g_last_usb_len = 0U;
    g_last_reply_port = PROTOCOL_PORT_RS485;
    g_last_reply.ok = false;
    g_last_reply.code = 0U;
    g_last_reply.payload_len = 0U;
    protocol_reset_rx_context(&g_rs485_rx);
    protocol_reset_rx_context(&g_usb_rx);
    g_gstn_reply_mode = (motion_reply_mode_t)TURNTABLE_GSTN_REPLY_MODE_DEFAULT;
    protocol_clear_pending_replies();
    g_broadcast_sync.received = false;
    g_broadcast_sync.resync_pending = false;
    g_broadcast_sync.master_addr = PROTOCOL_MASTER_ADDR_DEFAULT;
    g_broadcast_sync.slot_valid = 0U;
    g_broadcast_sync.current_slot = TURNTABLE_DEFAULT_SLOT;
    g_broadcast_sync.state = (uint8_t)SYSTEM_STATE_READY;
    g_broadcast_sync.last_tick_ms = 0U;
    g_last_rs485_format = RS485_PROTOCOL_ASCII;
    g_last_ascii_port = PROTOCOL_PORT_USB;
    g_last_binary_target_addr = 0U;
    g_last_binary_source_addr = 0U;
    g_rs485_bus_locked = false;
    g_rs485_ff_count = 0U;
    g_rs485_fa_count = 0U;
    g_rs485_backoff_seed = 1U;
}

void protocol_task(void)
{
    app_status_t status;
    char reply_text[12];

    (void)g_last_reply;

    if (app_take_position_invalid_report_event()) {
        if (g_last_rs485_format == RS485_PROTOCOL_BINARY) {
            protocol_queue_binary_error_active_report(g_last_binary_source_addr,
                g_last_binary_target_addr,
                PROTOCOL_OPCODE_SLOT,
                0U);
        } else {
            protocol_send_ascii(g_last_ascii_port, "ERR-0");
        }
        protocol_clear_pending_motion_reply();
    }

    if (g_pending_motion_reply.active) {
        status = app_get_status();

        if (status.state == SYSTEM_STATE_FAULT) {
            if ((g_pending_motion_reply.type == PENDING_REPLY_BINARY_MOVE_COMPLETE)
                || (g_pending_motion_reply.type == PENDING_REPLY_BINARY_SLOT_REPORT)) {
                protocol_queue_binary_error_active_report(g_pending_motion_reply.target_addr,
                    g_pending_motion_reply.source_addr,
                    g_pending_motion_reply.opcode,
                    10U);
            } else {
                protocol_send_ascii(g_pending_motion_reply.port, "ERR-10");
            }
            protocol_clear_pending_motion_reply();
        } else if (status.slot_valid
            && (status.current_slot == g_pending_motion_reply.slot)
            && (status.state == SYSTEM_STATE_HOLD)) {
            if (g_pending_motion_reply.type == PENDING_REPLY_BINARY_SLOT_REPORT) {
                protocol_queue_binary_read_active_report(g_pending_motion_reply.target_addr,
                    g_pending_motion_reply.source_addr,
                    g_pending_motion_reply.opcode,
                    status.current_slot);
            } else if (g_pending_motion_reply.type == PENDING_REPLY_BINARY_MOVE_COMPLETE) {
                protocol_queue_binary_exec_ok_active_report(g_pending_motion_reply.target_addr,
                    g_pending_motion_reply.source_addr,
                    g_pending_motion_reply.opcode);
            } else {
                (void)snprintf(reply_text, sizeof(reply_text), "R %u", (unsigned int)g_pending_motion_reply.slot);
                protocol_send_ascii(g_pending_motion_reply.port, reply_text);
            }
            protocol_clear_pending_motion_reply();
        } else if ((bsp_get_tick_ms() - g_pending_motion_reply.start_tick_ms) >= g_pending_motion_reply.timeout_ms) {
            if ((g_pending_motion_reply.type == PENDING_REPLY_BINARY_MOVE_COMPLETE)
                || (g_pending_motion_reply.type == PENDING_REPLY_BINARY_SLOT_REPORT)) {
                protocol_queue_binary_error_active_report(g_pending_motion_reply.target_addr,
                    g_pending_motion_reply.source_addr,
                    g_pending_motion_reply.opcode,
                    10U);
            } else {
                protocol_send_ascii(g_pending_motion_reply.port, "ERR-10");
            }
            protocol_clear_pending_motion_reply();
        }
    }

    if (g_active_report.pending && (g_last_rs485_format == RS485_PROTOCOL_BINARY)) {
        if (g_rs485_bus_locked) {
            g_active_report.waiting_backoff = false;
        } else if (!g_active_report.waiting_backoff) {
            g_active_report.due_tick_ms = bsp_get_tick_ms() + protocol_next_backoff_ms();
            g_active_report.waiting_backoff = true;
        } else if ((int32_t)(bsp_get_tick_ms() - g_active_report.due_tick_ms) >= 0) {
            protocol_send_binary_lock_command(g_active_report.target_addr, g_active_report.source_addr);
            protocol_send_binary(PROTOCOL_PORT_RS485,
                g_active_report.target_addr,
                g_active_report.source_addr,
                g_active_report.cmd_type,
                g_active_report.payload,
                g_active_report.payload_len,
                false,
                true);

            protocol_clear_active_report();
        }
    }

    if (g_broadcast_sync.resync_pending
        && !g_active_report.pending
        && !g_pending_motion_reply.active
        && (g_last_rs485_format == RS485_PROTOCOL_BINARY)) {
        status = app_get_status();
        if ((status.state != (system_state_t)g_broadcast_sync.state)
            || ((status.slot_valid ? 1U : 0U) != g_broadcast_sync.slot_valid)) {
            protocol_queue_binary_status_summary_active_report(g_broadcast_sync.master_addr,
                protocol_get_local_source_addr(PROTOCOL_BROADCAST_ADDR));
        } else if (status.slot_valid) {
            protocol_queue_binary_read_active_report(g_broadcast_sync.master_addr,
                protocol_get_local_source_addr(PROTOCOL_BROADCAST_ADDR),
                PROTOCOL_OPCODE_SLOT,
                status.current_slot);
        } else {
            protocol_queue_binary_error_active_report(g_broadcast_sync.master_addr,
                protocol_get_local_source_addr(PROTOCOL_BROADCAST_ADDR),
                PROTOCOL_OPCODE_SLOT,
                0U);
        }
        g_broadcast_sync.resync_pending = false;
    }

    while (bsp_rs485_rx_ready()) {
        protocol_on_rs485_rx_byte(bsp_rs485_read_byte());
    }

    while (bsp_pc_uart_rx_ready()) {
        uint8_t byte = bsp_pc_uart_read_byte();
        protocol_on_usb_rx_data(&byte, 1U);
    }
}

void protocol_on_rs485_rx_byte(uint8_t byte)
{
    protocol_process_rx_byte(PROTOCOL_PORT_RS485, &g_rs485_rx, byte);
}

void protocol_on_usb_rx_data(const uint8_t *buf, uint16_t len)
{
    uint16_t index;

    if (buf == 0) {
        g_last_usb_len = 0U;
        return;
    }

    g_last_usb_len = len;
    for (index = 0U; index < len; ++index) {
        protocol_process_rx_byte(PROTOCOL_PORT_USB, &g_usb_rx, buf[index]);
    }
}

void protocol_send_reply(protocol_port_t port, const protocol_reply_t *reply)
{
    uint16_t index;

    g_last_reply_port = port;
    if (reply == 0) {
        return;
    }

    g_last_reply = *reply;

    if (port == PROTOCOL_PORT_RS485) {
        bsp_rs485_set_tx_mode(true);
        for (index = 0U; index < reply->payload_len; ++index) {
            bsp_rs485_write_byte(reply->payload[index]);
        }
        while (!bsp_rs485_tx_complete()) {
        }
        bsp_rs485_set_tx_mode(false);
    } else if (port == PROTOCOL_PORT_USB) {
        bsp_pc_uart_write(reply->payload, reply->payload_len);
    }
}

void protocol_set_gstn_reply_mode(motion_reply_mode_t mode)
{
    if ((mode == MOTION_REPLY_MODE_IMMEDIATE) || (mode == MOTION_REPLY_MODE_ON_REACHED)) {
        g_gstn_reply_mode = mode;
    }
}

motion_reply_mode_t protocol_get_gstn_reply_mode(void)
{
    return g_gstn_reply_mode;
}
