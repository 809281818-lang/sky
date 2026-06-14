#include "cmsis_os.h"

extern volatile uint32_t g_dbg_os_error_code;

#ifndef OS_TASKCNT
#define OS_TASKCNT 24
#endif

#ifndef OS_STKSIZE
#define OS_STKSIZE 128
#endif

#ifndef OS_MAINSTKSIZE
#define OS_MAINSTKSIZE 1024
#endif

#ifndef OS_PRIVCNT
#define OS_PRIVCNT 4
#endif

#ifndef OS_PRIVSTKSIZE
#define OS_PRIVSTKSIZE 512
#endif

#ifndef OS_STKCHECK
#define OS_STKCHECK 1
#endif

#ifndef OS_RUNPRIV
#define OS_RUNPRIV 1
#endif

#ifndef OS_SYSTICK
#define OS_SYSTICK 1
#endif

#ifndef OS_CLOCK
#define OS_CLOCK 180000000
#endif

#ifndef OS_TICK
#define OS_TICK 1000
#endif

#ifndef OS_ROBIN
#define OS_ROBIN 1
#endif

#ifndef OS_ROBINTOUT
#define OS_ROBINTOUT 5
#endif

#ifndef OS_TIMERS
#define OS_TIMERS 1
#endif

#ifndef OS_TIMERPRIO
#define OS_TIMERPRIO 5
#endif

#ifndef OS_TIMERSTKSZ
#define OS_TIMERSTKSZ 256
#endif

#ifndef OS_TIMERCBQS
#define OS_TIMERCBQS 16
#endif

#ifndef OS_FIFOSZ
#define OS_FIFOSZ 32
#endif

#ifndef OS_MUTEXCNT
#define OS_MUTEXCNT 16
#endif

#define OS_TRV ((uint32_t)(((double)OS_CLOCK * (double)OS_TICK) / 1E6) - 1U)

void os_idle_demon(void)
{
    for (;;) {
    }
}

#if (OS_SYSTICK == 0)
int os_tick_init(void)
{
    return -1;
}

uint32_t os_tick_val(void)
{
    return 0U;
}

uint32_t os_tick_ovf(void)
{
    return 0U;
}

void os_tick_irqack(void)
{
}
#endif

extern osThreadId svcThreadGetId(void);

void os_error(uint32_t error_code)
{
    (void)error_code;
    g_dbg_os_error_code = error_code;
    for (;;) {
    }
}

#include "RTX_CM_lib.h"
