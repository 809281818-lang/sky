#ifndef DRIVER_COMMON_H
#define DRIVER_COMMON_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint16_t api;
    uint16_t drv;
} ARM_DRV_VERSION;

#define ARM_DRV_VERSION_MAJOR_MINOR(major, minor) (uint16_t)((((major)&0xFFU) << 8) | ((minor)&0xFFU))

typedef ARM_DRV_VERSION ARM_DRIVER_VERSION;

#define ARM_DRIVER_VERSION_MAJOR_MINOR ARM_DRV_VERSION_MAJOR_MINOR

typedef enum {
    ARM_POWER_OFF = 0,
    ARM_POWER_LOW,
    ARM_POWER_FULL
} ARM_POWER_STATE;

#endif
