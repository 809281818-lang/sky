#ifndef STM32F40_41xxx
#define STM32F40_41xxx
#endif

#include "stm32f4xx.h"
#include "app_main.h"
#include "bsp_main.h"
#include "control_main.h"
#include "encoder_main.h"
#include "motor_main.h"
#include "protocol_main.h"
#include "safety_main.h"
#include "sensor_main.h"

int main(void)
{
    uint32_t last_tick = 0U;

    SystemCoreClockUpdate();
    bsp_init();
    encoder_init();
    motor_init();
    control_init();
    sensor_init();
    safety_init();
    protocol_init();
    app_init();
    bsp_usb_cdc_init();

    while (1) {
        bsp_usb_cdc_task();
        protocol_task();

        if (bsp_get_tick_ms() != last_tick) {
            last_tick = bsp_get_tick_ms();
            app_task_1ms();
        }
    }
}
