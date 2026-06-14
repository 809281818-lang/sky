#ifndef BSP_MAIN_H
#define BSP_MAIN_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_TIM1_PWM_PERIOD 4199U
#define BSP_TIM1_OUTPUT_UH 0x01U
#define BSP_TIM1_OUTPUT_UL 0x02U
#define BSP_TIM1_OUTPUT_VH 0x04U
#define BSP_TIM1_OUTPUT_VL 0x08U
#define BSP_TIM1_OUTPUT_WH 0x10U
#define BSP_TIM1_OUTPUT_WL 0x20U
#define BSP_TIM1_OUTPUT_ALL (BSP_TIM1_OUTPUT_UH | BSP_TIM1_OUTPUT_UL | BSP_TIM1_OUTPUT_VH | BSP_TIM1_OUTPUT_VL | BSP_TIM1_OUTPUT_WH | BSP_TIM1_OUTPUT_WL)

void bsp_init(void);
void bsp_tick_inc(void);
uint32_t bsp_get_tick_ms(void);

bool bsp_photo_get_level(void);
bool bsp_photo_pf15_get_level(void);
bool bsp_photo_pg4_get_level(void);
bool bsp_key_forward_is_pressed(void);
bool bsp_key_reverse_is_pressed(void);
bool bsp_key0_is_pressed(void);
uint8_t bsp_get_hall_state(void);
bool bsp_zero_u_get_level(void);
bool bsp_zero_v_get_level(void);
bool bsp_zero_w_get_level(void);
bool bsp_encoder_a_get_level(void);
bool bsp_encoder_b_get_level(void);

int32_t bsp_encoder_get_count(void);
void bsp_encoder_set_count(int32_t count);

uint16_t bsp_tim1_get_period(void);
void bsp_tim1_set_phase_drive(uint16_t u, uint16_t v, uint16_t w, uint8_t output_mask);
void bsp_tim1_set_pwm(uint16_t u, uint16_t v, uint16_t w);
void bsp_motor_outputs_enable(bool enable);
bool bsp_motor_outputs_are_enabled(void);
void bsp_motor_brake_set(bool enable);
bool bsp_motor_brake_get(void);
void bsp_motor_shutdown_set(bool enable);
bool bsp_motor_shutdown_get(void);

void bsp_rs485_set_tx_mode(bool enable);
bool bsp_rs485_rx_ready(void);
bool bsp_rs485_tx_complete(void);
uint8_t bsp_rs485_read_byte(void);
void bsp_rs485_write_byte(uint8_t byte);

bool bsp_pc_uart_rx_ready(void);
uint8_t bsp_pc_uart_read_byte(void);
void bsp_pc_uart_write_byte(uint8_t byte);
void bsp_pc_uart_write(const uint8_t *buf, uint16_t len);

#endif
