#ifndef DRIVER_USB_H
#define DRIVER_USB_H

#include <stdint.h>
#include <stdbool.h>
#include "Driver_Common.h"

#define ARM_USB_SPEED_LOW  0U
#define ARM_USB_SPEED_FULL 1U
#define ARM_USB_SPEED_HIGH 2U

#define ARM_USB_ROLE_NONE   0U
#define ARM_USB_ROLE_HOST   1U
#define ARM_USB_ROLE_DEVICE 2U

#define ARM_USB_ENDPOINT_DIRECTION_MASK      0x80U
#define ARM_USB_ENDPOINT_NUMBER_MASK         0x0FU
#define ARM_USB_ENDPOINT_MAX_PACKET_SIZE_MASK 0x07FFU

typedef enum {
    ARM_USB_ENDPOINT_CONTROL = 0,
    ARM_USB_ENDPOINT_ISOCHRONOUS,
    ARM_USB_ENDPOINT_BULK,
    ARM_USB_ENDPOINT_INTERRUPT
} ARM_USB_ENDPOINT_TYPE;

#define ARM_USB_PIN_DP  (1U << 0)
#define ARM_USB_PIN_DM  (1U << 1)
#define ARM_USB_PIN_ID  (1U << 2)
#define ARM_USB_PIN_VBUS (1U << 3)
#define ARM_USB_PIN_OC  (1U << 4)

#endif
