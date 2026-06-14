#ifndef COMMON_TYPES_H
#define COMMON_TYPES_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SYSTEM_STATE_INIT = 0,
    SYSTEM_STATE_HOMING,
    SYSTEM_STATE_READY,
    SYSTEM_STATE_MOVING,
    SYSTEM_STATE_POSITIONING,
    SYSTEM_STATE_HOLD,
    SYSTEM_STATE_REHOME_REQUIRED,
    SYSTEM_STATE_FAULT
} system_state_t;

typedef enum {
    APP_KEY_EVENT_NONE = 0,
    APP_KEY_EVENT_FORWARD,
    APP_KEY_EVENT_REVERSE,
    APP_KEY_EVENT_RESET
} app_key_event_t;

typedef enum {
    APP_CMD_NONE = 0,
    APP_CMD_MOVE_SLOT,
    APP_CMD_HOME,
    APP_CMD_SCRIPT_START,
    APP_CMD_SCRIPT_STOP,
    APP_CMD_SCRIPT_CONFIG
} app_command_type_t;

typedef enum {
    PROTOCOL_PORT_RS485 = 0,
    PROTOCOL_PORT_USB = 1
} protocol_port_t;

typedef enum {
    MOTION_REPLY_MODE_IMMEDIATE = 0,
    MOTION_REPLY_MODE_ON_REACHED = 1
} motion_reply_mode_t;

typedef struct {
    app_command_type_t type;
    uint8_t slot;
    uint32_t value;
    protocol_port_t port;
} app_command_t;

typedef struct {
    system_state_t state;
    uint8_t current_slot;
    bool slot_valid;
    bool rehome_required;
} app_status_t;

typedef struct {
    bool ok;
    uint8_t code;
    uint8_t payload[16];
    uint16_t payload_len;
} protocol_reply_t;

typedef struct {
    bool active;
    uint8_t code;
} safety_fault_t;

#endif
