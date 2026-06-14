#ifndef DRIVER_USBD_H
#define DRIVER_USBD_H

#include <stdint.h>
#include <stdbool.h>
#include "Driver_USB.h"

#define ARM_USBD_API_VERSION ARM_DRV_VERSION_MAJOR_MINOR(1,10)

typedef struct {
    uint8_t powered;
    uint8_t connected;
    uint8_t active;
    uint8_t speed;
} ARM_USBD_STATE;

typedef struct {
    uint32_t event_power_on      : 1;
    uint32_t event_power_off     : 1;
    uint32_t event_connect       : 1;
    uint32_t event_disconnect    : 1;
    uint32_t event_reset         : 1;
    uint32_t event_high_speed    : 1;
    uint32_t event_suspend       : 1;
    uint32_t event_resume        : 1;
    uint32_t event_remote_wakeup : 1;
    uint32_t reserved            : 23;
} ARM_USBD_CAPABILITIES;

typedef int32_t ARM_USBD_STATUS;

#define ARM_USBD_OK      (0)
#define ARM_USBD_ERROR   (-1)

typedef void (*ARM_USBD_SignalDeviceEvent_t)(uint32_t event);
typedef void (*ARM_USBD_SignalEndpointEvent_t)(uint8_t ep_num, uint32_t event);

#define ARM_USBD_EVENT_POWER_ON      (1UL << 0)
#define ARM_USBD_EVENT_POWER_OFF     (1UL << 1)
#define ARM_USBD_EVENT_CONNECT       (1UL << 2)
#define ARM_USBD_EVENT_DISCONNECT    (1UL << 3)
#define ARM_USBD_EVENT_RESET         (1UL << 4)
#define ARM_USBD_EVENT_HIGH_SPEED    (1UL << 5)
#define ARM_USBD_EVENT_SUSPEND       (1UL << 6)
#define ARM_USBD_EVENT_RESUME        (1UL << 7)
#define ARM_USBD_EVENT_REMOTE_WAKEUP (1UL << 8)

#define ARM_USBD_EP_EVENT_SETUP      (1UL << 0)
#define ARM_USBD_EP_EVENT_OUT        (1UL << 1)
#define ARM_USBD_EP_EVENT_IN         (1UL << 2)

typedef enum {
    ARM_USBD_SET_ADDRESS = 0,
    ARM_USBD_SET_ADDRESS_END
} ARM_USBD_SET_ADDRESS_STAGE;

typedef struct _ARM_DRIVER_USBD {
    ARM_DRV_VERSION (*GetVersion)(void);
    ARM_USBD_CAPABILITIES (*GetCapabilities)(void);
    ARM_USBD_STATUS (*Initialize)(ARM_USBD_SignalDeviceEvent_t cb_device_event,
        ARM_USBD_SignalEndpointEvent_t cb_endpoint_event);
    ARM_USBD_STATUS (*Uninitialize)(void);
    ARM_USBD_STATUS (*PowerControl)(ARM_POWER_STATE state);
    ARM_USBD_STATUS (*DeviceConnect)(void);
    ARM_USBD_STATUS (*DeviceDisconnect)(void);
    ARM_USBD_STATE (*DeviceGetState)(void);
    ARM_USBD_STATUS (*DeviceRemoteWakeup)(void);
    ARM_USBD_STATUS (*DeviceSetAddress)(uint8_t dev_addr, ARM_USBD_SET_ADDRESS_STAGE stage);
    ARM_USBD_STATUS (*DeviceConfigure)(bool configure);
    ARM_USBD_STATUS (*EndpointConfigure)(uint8_t ep_addr, ARM_USB_ENDPOINT_TYPE ep_type, uint16_t ep_max_packet_size);
    ARM_USBD_STATUS (*EndpointUnconfigure)(uint8_t ep_addr);
    ARM_USBD_STATUS (*EndpointStall)(uint8_t ep_addr, bool stall);
    ARM_USBD_STATUS (*EndpointReadStart)(uint8_t ep_addr, uint8_t *buf, uint32_t len);
    int32_t (*EndpointRead)(uint8_t ep_addr, uint8_t *buf, uint32_t len);
    int32_t (*EndpointWrite)(uint8_t ep_addr, const uint8_t *buf, uint32_t len);
    ARM_USBD_STATUS (*EndpointAbort)(uint8_t ep_addr);
    uint16_t (*GetFrameNumber)(void);
} const ARM_DRIVER_USBD;

#endif
