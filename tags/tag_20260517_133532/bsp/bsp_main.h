#ifndef BSP_MAIN_H
#define BSP_MAIN_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_TIM1_PWM_PERIOD 4199U

void bsp_init(void);
void bsp_tick_inc(void);
uint32_t bsp_get_tick_ms(void);

bool bsp_photo_get_level(void);
bool bsp_key_forward_is_pressed(void);
bool bsp_key_reverse_is_pressed(void);
uint8_t bsp_get_hall_state(void);

int32_t bsp_encoder_get_count(void);
void bsp_encoder_set_count(int32_t count);

uint16_t bsp_tim1_get_period(void);
void bsp_tim1_set_pwm(uint16_t u, uint16_t v, uint16_t w);
void bsp_motor_outputs_enable(bool enable);
void bsp_motor_brake_set(bool enable);
void bsp_motor_shutdown_set(bool enable);

void bsp_rs485_set_tx_mode(bool enable);
bool bsp_rs485_rx_ready(void);
bool bsp_rs485_tx_complete(void);
uint8_t bsp_rs485_read_byte(void);
void bsp_rs485_write_byte(uint8_t byte);

void bsp_usb_cdc_init(void);
void bsp_usb_cdc_task(void);
bool bsp_usb_cdc_rx_ready(void);
uint8_t bsp_usb_cdc_read_byte(void);
void bsp_usb_cdc_push_rx_data(const uint8_t *buf, uint16_t len);
void bsp_usb_cdc_write(const uint8_t *buf, uint16_t len);
bool bsp_usb_cdc_tx_pending(void);
uint8_t bsp_usb_cdc_peek_tx_byte(void);
void bsp_usb_cdc_drop_tx_byte(void);

#endif
