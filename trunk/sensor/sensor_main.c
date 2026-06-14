#include "sensor_main.h"
#include "bsp_main.h"

static bool g_photo_level = false;
static bool g_photo_rise_event = false;
static bool g_photo_fall_event = false;
static bool g_forward_pressed = false;
static bool g_reverse_pressed = false;
static uint16_t g_dual_key_hold_ms = 0U;
static bool g_reset_reported = false;
static app_key_event_t g_pending_key_event = APP_KEY_EVENT_NONE;

void sensor_on_photo_level_changed(bool level)
{
    if ((!g_photo_level) && level) {
        g_photo_rise_event = true;
    } else if (g_photo_level && (!level)) {
        g_photo_fall_event = true;
    }

    g_photo_level = level;
}

void sensor_init(void)
{
    g_photo_level = bsp_photo_get_level();
    g_photo_rise_event = false;
    g_photo_fall_event = false;
    g_forward_pressed = bsp_key_forward_is_pressed();
    g_reverse_pressed = bsp_key_reverse_is_pressed();
    g_dual_key_hold_ms = 0U;
    g_reset_reported = false;
    g_pending_key_event = APP_KEY_EVENT_NONE;
}

void sensor_task_1ms(void)
{
    bool photo_level = bsp_photo_get_level();
    bool forward_pressed = bsp_key_forward_is_pressed();
    bool reverse_pressed = bsp_key_reverse_is_pressed();

    sensor_on_photo_level_changed(photo_level);

    if (forward_pressed && reverse_pressed) {
        if (g_dual_key_hold_ms < 5000U) {
            ++g_dual_key_hold_ms;
        }

        if ((g_dual_key_hold_ms >= 5000U) && (!g_reset_reported)) {
            g_pending_key_event = APP_KEY_EVENT_RESET;
            g_reset_reported = true;
        }
    } else {
        if ((!g_reset_reported) && forward_pressed && (!g_forward_pressed) && (!reverse_pressed)) {
            g_pending_key_event = APP_KEY_EVENT_FORWARD;
        } else if ((!g_reset_reported) && reverse_pressed && (!g_reverse_pressed) && (!forward_pressed)) {
            g_pending_key_event = APP_KEY_EVENT_REVERSE;
        }

        g_dual_key_hold_ms = 0U;
        g_reset_reported = false;
    }

    g_forward_pressed = forward_pressed;
    g_reverse_pressed = reverse_pressed;
}

bool sensor_get_photo_level(void)
{
    return g_photo_level;
}

void sensor_clear_photo_events(void)
{
    g_photo_rise_event = false;
    g_photo_fall_event = false;
}

bool sensor_get_photo_rise_event(void)
{
    bool event = g_photo_rise_event;
    g_photo_rise_event = false;
    return event;
}

bool sensor_get_photo_fall_event(void)
{
    bool event = g_photo_fall_event;
    g_photo_fall_event = false;
    return event;
}

bool sensor_get_key_event(app_key_event_t *event)
{
    if (event != 0) {
        *event = g_pending_key_event;
    }

    if (g_pending_key_event != APP_KEY_EVENT_NONE) {
        g_pending_key_event = APP_KEY_EVENT_NONE;
        return true;
    }

    return false;
}

uint8_t sensor_get_hall_state(void)
{
    return bsp_get_hall_state();
}
