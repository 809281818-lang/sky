#ifndef DRIVER_USBD_H
#define DRIVER_USBD_H

#include <stdint.h>
#include <stdbool.h>
#include "Driver_USB.h"
#include "C:\\Keil_v5\\ARM\\Pack\\ARM\\CMSIS\\4.2.0\\CMSIS\\Driver\\Include\\Driver_USBD.h"

typedef int32_t ARM_USBD_STATUS;
#define ARM_USBD_OK    ARM_DRIVER_OK
#define ARM_USBD_ERROR ARM_DRIVER_ERROR

#define ARM_USBD_EP_EVENT_SETUP ARM_USBD_EVENT_SETUP
#define ARM_USBD_EP_EVENT_OUT   ARM_USBD_EVENT_OUT
#define ARM_USBD_EP_EVENT_IN    ARM_USBD_EVENT_IN

#endif
