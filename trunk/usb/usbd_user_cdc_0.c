#include <stdbool.h>
#include "rl_usb.h"

static CDC_LINE_CODING g_line_coding = {
    115200U,
    0U,
    0U,
    8U
};

void USBD_CDC0_ACM_Initialize(void)
{
}

void USBD_CDC0_ACM_Uninitialize(void)
{
}

void USBD_CDC0_ACM_Reset(void)
{
}

bool USBD_CDC0_ACM_SetLineCoding(CDC_LINE_CODING *line_coding)
{
    if (line_coding == 0) {
        return false;
    }

    g_line_coding = *line_coding;
    return true;
}

bool USBD_CDC0_ACM_GetLineCoding(CDC_LINE_CODING *line_coding)
{
    if (line_coding == 0) {
        return false;
    }

    *line_coding = g_line_coding;
    return true;
}

bool USBD_CDC0_ACM_SetControlLineState(uint16_t state)
{
    (void)state;
    return true;
}
