#ifndef DRIVER_USBH_H
#define DRIVER_USBH_H

#include <stdint.h>
#include <stdbool.h>
#include "Driver_USB.h"

typedef struct _ARM_DRIVER_USBH {
    ARM_DRV_VERSION (*GetVersion)(void);
} const ARM_DRIVER_USBH;

#endif
