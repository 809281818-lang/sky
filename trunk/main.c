#ifndef STM32F40_41xxx
#define STM32F40_41xxx
#endif

#include "stm32f4xx.h"
#include "cmsis_os.h"
#include "app_main.h"
#include "bsp_main.h"
#include "control_main.h"
#include "encoder_main.h"
#include "motor_main.h"
#include "protocol_main.h"
#include "safety_main.h"
#include "sensor_main.h"

extern volatile uint32_t g_dbg_app_thread_create_id;
extern volatile uint32_t g_dbg_app_thread_started;
extern volatile uint32_t g_dbg_kernel_running_at_boot;
extern volatile int32_t g_dbg_kernel_initialize_ret;
extern volatile int32_t g_dbg_kernel_start_ret;

typedef struct {
    uint32_t reason;
    uint32_t msp;
    uint32_t psp;
    uint32_t lr;
    uint32_t xpsr;
    uint32_t pc;
    uint32_t r0;
    uint32_t r1;
    uint32_t r2;
    uint32_t r3;
    uint32_t r12;
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t dfsr;
    uint32_t afsr;
    uint32_t mmfar;
    uint32_t bfar;
} fault_info_t;

volatile fault_info_t g_fault_info;

static void main_delay_ms(uint32_t ms);

static void main_delay_ms(uint32_t ms)
{
    uint32_t cycles_per_ms = SystemCoreClock / 8000U;
    volatile uint32_t count = cycles_per_ms * ms;
    while (count > 0U) {
        __NOP();
        count--;
    }
}

static void app_main_thread(const void *argument)
{
    uint32_t last_tick = 0U;
    uint32_t last_heartbeat_tick = 0U;
    uint32_t now;

    (void)argument;

    g_dbg_app_thread_started++;

    while (1) {
        now = bsp_get_tick_ms();

        if ((now - last_heartbeat_tick) >= 500U) {
            last_heartbeat_tick = now;
            GPIOE->ODR ^= (1U << 0U);
        }

        protocol_task();

        if (now != last_tick) {
            last_tick = now;
            app_task_1ms();
        }

        osDelay(1U);
    }
}

osThreadDef(app_main_thread, osPriorityNormal, 1U, 512U);

void fault_capture(uint32_t *sp, uint32_t reason)
{
    g_fault_info.reason = reason;
    g_fault_info.msp = __get_MSP();
    g_fault_info.psp = __get_PSP();
    g_fault_info.lr = sp[5];
    g_fault_info.pc = sp[6];
    g_fault_info.xpsr = sp[7];
    g_fault_info.r0 = sp[0];
    g_fault_info.r1 = sp[1];
    g_fault_info.r2 = sp[2];
    g_fault_info.r3 = sp[3];
    g_fault_info.r12 = sp[4];
    g_fault_info.cfsr = SCB->CFSR;
    g_fault_info.hfsr = SCB->HFSR;
    g_fault_info.dfsr = SCB->DFSR;
    g_fault_info.afsr = SCB->AFSR;
    g_fault_info.mmfar = SCB->MMFAR;
    g_fault_info.bfar = SCB->BFAR;

    GPIOE->ODR &= ~(1U << 1U);
    while (1) {
    }
}

__asm void HardFault_Handler(void)
{
    IMPORT fault_capture
    TST LR, #4
    ITE EQ
    MRSEQ R0, MSP
    MRSNE R0, PSP
    MOV R1, #1
    B fault_capture
}

__asm void MemManage_Handler(void)
{
    IMPORT fault_capture
    TST LR, #4
    ITE EQ
    MRSEQ R0, MSP
    MRSNE R0, PSP
    MOV R1, #2
    B fault_capture
}

__asm void BusFault_Handler(void)
{
    IMPORT fault_capture
    TST LR, #4
    ITE EQ
    MRSEQ R0, MSP
    MRSNE R0, PSP
    MOV R1, #3
    B fault_capture
}

__asm void UsageFault_Handler(void)
{
    IMPORT fault_capture
    TST LR, #4
    ITE EQ
    MRSEQ R0, MSP
    MRSNE R0, PSP
    MOV R1, #4
    B fault_capture
}

int main(void)
{
    uint32_t i;
    osThreadId thread_id;
    int32_t kernel_running;

    SystemCoreClockUpdate();
    kernel_running = osKernelRunning();
    g_dbg_kernel_running_at_boot = (uint32_t)kernel_running;
    bsp_init();
    g_dbg_kernel_initialize_ret = (int32_t)osKernelInitialize();

    for (i = 0U; i < 6U; i++) {
        GPIOE->ODR ^= (1U << 0U);
        main_delay_ms(250U);
    }

    GPIOE->ODR &= ~(1U << 0U);

    encoder_init();
    motor_init();
    control_init();
    sensor_init();
    safety_init();
    protocol_init();
    app_init();

    thread_id = osThreadCreate(osThread(app_main_thread), 0);
    g_dbg_app_thread_create_id = (uint32_t)thread_id;
    if (thread_id == 0) {
        for (;;) {
            GPIOE->ODR ^= (1U << 0U);
            main_delay_ms(100U);
        }
    }

    g_dbg_kernel_start_ret = (int32_t)osKernelStart();
    for (;;) {
    }


//    for (;;) {
//        osDelay(1000U);
//    }
}
