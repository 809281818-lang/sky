#ifndef PROTOCOL_MAIN_H
#define PROTOCOL_MAIN_H

#include <stdint.h>
#include "common_types.h"

void protocol_init(void);
void protocol_task(void);
void protocol_on_rs485_rx_byte(uint8_t byte);
void protocol_on_usb_rx_data(const uint8_t *buf, uint16_t len);
void protocol_send_reply(protocol_port_t port, const protocol_reply_t *reply);
void protocol_set_gstn_reply_mode(motion_reply_mode_t mode);
motion_reply_mode_t protocol_get_gstn_reply_mode(void);

#endif
