/* Minimal USB device configuration for CDC ACM on STM32F407 FS. */

#define USBD0_PORT                      0
#define USBD0_HS                        0

#define USBD0_MAX_PACKET0               64
#define USBD0_DEV_DESC_IDVENDOR         0x1209
#define USBD0_DEV_DESC_IDPRODUCT        0x4070
#define USBD0_DEV_DESC_BCDDEVICE        0x0100

#define USBD0_CFG_DESC_BMATTRIBUTES     0x80
#define USBD0_CFG_DESC_BMAXPOWER        250

#define USBD0_STR_DESC_LANGID           0x0409
#define USBD0_STR_DESC_MAN              L"SOLO"
#define USBD0_STR_DESC_PROD             L"Color Filter Turntable CDC"
#define USBD0_STR_DESC_SER_EN           1
#define USBD0_STR_DESC_SER              L"CFT0001"

#define USBD0_CORE_THREAD_STACK_SIZE    512
#define USBD0_CORE_THREAD_PRIORITY      osPriorityAboveNormal

#include "..\RTE_Components.h"
#include "USBD_Config_CDC_0.h"

#include "..\..\Driver_Common.h"
#include "..\..\Driver_USB.h"
#include "..\..\Driver_USBD.h"
#include "usbd_config.h"
