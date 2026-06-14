#include "bsp_main.h"
#include "cmsis_os.h"
#include "rl_usb.h"

#ifndef STM32F40_41xxx
#define STM32F40_41xxx
#endif

#include "stm32f4xx.h"

#define BSP_USB_CDC_RX_BUFFER_SIZE 128U
#define BSP_USB_CDC_TX_BUFFER_SIZE 64U

static volatile uint8_t g_usb_cdc_rx_buffer[BSP_USB_CDC_RX_BUFFER_SIZE];
static volatile uint16_t g_usb_cdc_rx_head = 0U;
static volatile uint16_t g_usb_cdc_rx_tail = 0U;
static volatile uint8_t g_usb_cdc_tx_buffer[BSP_USB_CDC_TX_BUFFER_SIZE];
static volatile uint16_t g_usb_cdc_tx_head = 0U;
static volatile uint16_t g_usb_cdc_tx_tail = 0U;
static bool g_usb_cdc_initialized = false;

static void bsp_gpio_set_af(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
    uint32_t shift = (pin & 0x7U) * 4U;
    uint32_t index = pin >> 3U;

    port->AFR[index] &= ~(0xFU << shift);
    port->AFR[index] |= (af << shift);
}

static void bsp_gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN
                  | RCC_AHB1ENR_GPIOBEN
                  | RCC_AHB1ENR_GPIOCEN
                  | RCC_AHB1ENR_GPIOFEN
                  | RCC_AHB1ENR_GPIOGEN
                  | RCC_AHB1ENR_GPIOHEN;
    (void)RCC->AHB1ENR;

    GPIOG->MODER &= ~((3U << (4U * 2U)) | (3U << (2U * 2U)) | (3U << (3U * 2U)));
    GPIOG->PUPDR &= ~((3U << (4U * 2U)) | (3U << (2U * 2U)) | (3U << (3U * 2U)));
    GPIOG->PUPDR |= (1U << (2U * 2U)) | (1U << (3U * 2U));

    GPIOH->MODER &= ~((3U << (10U * 2U)) | (3U << (11U * 2U)) | (3U << (12U * 2U)));
    GPIOH->PUPDR &= ~((3U << (10U * 2U)) | (3U << (11U * 2U)) | (3U << (12U * 2U)));

    GPIOC->MODER &= ~(3U << (13U * 2U));
    GPIOC->MODER |= (1U << (13U * 2U));
    GPIOC->OTYPER &= ~(1U << 13U);
    GPIOC->OSPEEDR |= (3U << (13U * 2U));
    GPIOC->ODR &= ~(1U << 13U);

    GPIOB->MODER &= ~(3U << (12U * 2U));
    GPIOB->MODER |= (1U << (12U * 2U));
    GPIOB->OTYPER &= ~(1U << 12U);
    GPIOB->OSPEEDR |= (3U << (12U * 2U));
    GPIOB->ODR &= ~(1U << 12U);

    GPIOF->MODER &= ~(3U << (10U * 2U));
    GPIOF->MODER |= (1U << (10U * 2U));
    GPIOF->OTYPER &= ~(1U << 10U);
    GPIOF->OSPEEDR |= (3U << (10U * 2U));
    GPIOF->ODR &= ~(1U << 10U);

    GPIOA->MODER &= ~((3U << (8U * 2U)) | (3U << (9U * 2U)) | (3U << (10U * 2U)));
    GPIOA->MODER |= (2U << (8U * 2U)) | (2U << (9U * 2U)) | (2U << (10U * 2U));
    GPIOA->OSPEEDR |= (3U << (8U * 2U)) | (3U << (9U * 2U)) | (3U << (10U * 2U));
    GPIOA->PUPDR &= ~((3U << (8U * 2U)) | (3U << (9U * 2U)) | (3U << (10U * 2U)));
    bsp_gpio_set_af(GPIOA, 8U, 1U);
    bsp_gpio_set_af(GPIOA, 9U, 1U);
    bsp_gpio_set_af(GPIOA, 10U, 1U);

    GPIOB->MODER &= ~((3U << (13U * 2U)) | (3U << (14U * 2U)) | (3U << (15U * 2U)));
    GPIOB->MODER |= (2U << (13U * 2U)) | (2U << (14U * 2U)) | (2U << (15U * 2U));
    GPIOB->OSPEEDR |= (3U << (13U * 2U)) | (3U << (14U * 2U)) | (3U << (15U * 2U));
    GPIOB->PUPDR &= ~((3U << (13U * 2U)) | (3U << (14U * 2U)) | (3U << (15U * 2U)));
    bsp_gpio_set_af(GPIOB, 13U, 1U);
    bsp_gpio_set_af(GPIOB, 14U, 1U);
    bsp_gpio_set_af(GPIOB, 15U, 1U);

    GPIOC->MODER &= ~((3U << (6U * 2U)) | (3U << (7U * 2U)));
    GPIOC->MODER |= (2U << (6U * 2U)) | (2U << (7U * 2U));
    GPIOC->PUPDR &= ~((3U << (6U * 2U)) | (3U << (7U * 2U)));
    GPIOC->PUPDR |= (1U << (6U * 2U)) | (1U << (7U * 2U));
    bsp_gpio_set_af(GPIOC, 6U, 3U);
    bsp_gpio_set_af(GPIOC, 7U, 3U);

    GPIOB->MODER &= ~((3U << (10U * 2U)) | (3U << (11U * 2U)));
    GPIOB->MODER |= (2U << (10U * 2U)) | (2U << (11U * 2U));
    GPIOB->OSPEEDR |= (3U << (10U * 2U)) | (3U << (11U * 2U));
    GPIOB->PUPDR &= ~((3U << (10U * 2U)) | (3U << (11U * 2U)));
    GPIOB->PUPDR |= (1U << (11U * 2U));
    bsp_gpio_set_af(GPIOB, 10U, 7U);
    bsp_gpio_set_af(GPIOB, 11U, 7U);
}

static void bsp_tim1_pwm_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    TIM1->CR1 = 0U;
    TIM1->PSC = 0U;
    TIM1->ARR = BSP_TIM1_PWM_PERIOD;
    TIM1->CCR1 = 0U;
    TIM1->CCR2 = 0U;
    TIM1->CCR3 = 0U;
    TIM1->CCMR1 = TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE | (6U << 4U) | (6U << 12U);
    TIM1->CCMR2 = TIM_CCMR2_OC3PE | (6U << 4U);
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE
               | TIM_CCER_CC2E | TIM_CCER_CC2NE
               | TIM_CCER_CC3E | TIM_CCER_CC3NE;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void bsp_tim8_encoder_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    (void)RCC->APB2ENR;

    TIM8->CR1 = 0U;
    TIM8->PSC = 0U;
    TIM8->ARR = 0xFFFFU;
    TIM8->CNT = 0U;
    TIM8->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0;
    TIM8->CCER = 0U;
    TIM8->SMCR = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;
    TIM8->CR1 = TIM_CR1_CEN;
}

static void bsp_usart3_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    (void)RCC->APB1ENR;

    USART3->CR1 = 0U;
    USART3->CR2 = 0U;
    USART3->CR3 = 0U;
    USART3->BRR = 0x016DU;
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void bsp_init(void)
{
    SystemCoreClockUpdate();
    bsp_gpio_init();
    bsp_tim1_pwm_init();
    bsp_tim8_encoder_init();
    bsp_usart3_init();
    g_usb_cdc_rx_head = 0U;
    g_usb_cdc_rx_tail = 0U;
    g_usb_cdc_tx_head = 0U;
    g_usb_cdc_tx_tail = 0U;
    g_usb_cdc_initialized = false;
}

void bsp_tick_inc(void)
{
}

uint32_t bsp_get_tick_ms(void)
{
    return osKernelSysTick();
}

bool bsp_photo_get_level(void)
{
    return (GPIOG->IDR & (1U << 4U)) != 0U;
}

bool bsp_key_forward_is_pressed(void)
{
    return (GPIOG->IDR & (1U << 2U)) == 0U;
}

bool bsp_key_reverse_is_pressed(void)
{
    return (GPIOG->IDR & (1U << 3U)) == 0U;
}

uint8_t bsp_get_hall_state(void)
{
    uint8_t hall = 0U;

    if ((GPIOH->IDR & (1U << 10U)) != 0U) {
        hall |= 0x01U;
    }
    if ((GPIOH->IDR & (1U << 11U)) != 0U) {
        hall |= 0x02U;
    }
    if ((GPIOH->IDR & (1U << 12U)) != 0U) {
        hall |= 0x04U;
    }

    return hall;
}

int32_t bsp_encoder_get_count(void)
{
    return (int32_t)((int16_t)TIM8->CNT);
}

void bsp_encoder_set_count(int32_t count)
{
    TIM8->CNT = (uint32_t)((uint16_t)count);
}

uint16_t bsp_tim1_get_period(void)
{
    return (uint16_t)TIM1->ARR;
}

void bsp_tim1_set_pwm(uint16_t u, uint16_t v, uint16_t w)
{
    TIM1->CCR1 = u;
    TIM1->CCR2 = v;
    TIM1->CCR3 = w;
}

void bsp_motor_outputs_enable(bool enable)
{
    if (enable) {
        TIM1->BDTR |= TIM_BDTR_MOE;
    } else {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }
}

void bsp_motor_brake_set(bool enable)
{
    if (enable) {
        GPIOB->ODR |= (1U << 12U);
    } else {
        GPIOB->ODR &= ~(1U << 12U);
    }
}

void bsp_motor_shutdown_set(bool enable)
{
    if (enable) {
        GPIOF->ODR |= (1U << 10U);
    } else {
        GPIOF->ODR &= ~(1U << 10U);
    }
}

void bsp_rs485_set_tx_mode(bool enable)
{
    if (enable) {
        GPIOC->ODR |= (1U << 13U);
    } else {
        GPIOC->ODR &= ~(1U << 13U);
    }
}

bool bsp_rs485_rx_ready(void)
{
    return (USART3->SR & USART_SR_RXNE) != 0U;
}

bool bsp_rs485_tx_complete(void)
{
    return (USART3->SR & USART_SR_TC) != 0U;
}

uint8_t bsp_rs485_read_byte(void)
{
    return (uint8_t)USART3->DR;
}

void bsp_rs485_write_byte(uint8_t byte)
{
    while ((USART3->SR & USART_SR_TXE) == 0U) {
    }
    USART3->DR = byte;
}

void bsp_usb_cdc_init(void)
{
    if (g_usb_cdc_initialized) {
        return;
    }

    (void)USBD_Initialize(0U);
    (void)USBD_Connect(0U);
    g_usb_cdc_initialized = true;
}

void bsp_usb_cdc_task(void)
{
    int32_t ch;
    uint8_t byte;
    uint16_t processed = 0U;

    if (!g_usb_cdc_initialized) {
        return;
    }

    if (!USBD_Configured(0U)) {
        return;
    }

    while (processed < 32U) {
        ch = USBD_CDC_ACM_GetChar(0U);
        if (ch < 0) {
            break;
        }

        byte = (uint8_t)ch;
        bsp_usb_cdc_push_rx_data(&byte, 1U);
        ++processed;
    }

    processed = 0U;
    while (bsp_usb_cdc_tx_pending() && (processed < 32U)) {
        byte = bsp_usb_cdc_peek_tx_byte();
        ch = USBD_CDC_ACM_PutChar(0U, byte);
        if (ch < 0) {
            break;
        }

        bsp_usb_cdc_drop_tx_byte();
        ++processed;
    }
}

bool bsp_usb_cdc_rx_ready(void)
{
    return g_usb_cdc_rx_head != g_usb_cdc_rx_tail;
}

uint8_t bsp_usb_cdc_read_byte(void)
{
    uint8_t byte = 0U;

    if (g_usb_cdc_rx_head != g_usb_cdc_rx_tail) {
        byte = g_usb_cdc_rx_buffer[g_usb_cdc_rx_tail];
        g_usb_cdc_rx_tail = (uint16_t)((g_usb_cdc_rx_tail + 1U) % BSP_USB_CDC_RX_BUFFER_SIZE);
    }

    return byte;
}

void bsp_usb_cdc_push_rx_data(const uint8_t *buf, uint16_t len)
{
    uint16_t index;
    uint16_t next_head;

    if (buf == 0) {
        return;
    }

    for (index = 0U; index < len; ++index) {
        next_head = (uint16_t)((g_usb_cdc_rx_head + 1U) % BSP_USB_CDC_RX_BUFFER_SIZE);
        if (next_head == g_usb_cdc_rx_tail) {
            g_usb_cdc_rx_tail = (uint16_t)((g_usb_cdc_rx_tail + 1U) % BSP_USB_CDC_RX_BUFFER_SIZE);
        }
        g_usb_cdc_rx_buffer[g_usb_cdc_rx_head] = buf[index];
        g_usb_cdc_rx_head = next_head;
    }
}

void bsp_usb_cdc_write(const uint8_t *buf, uint16_t len)
{
    uint16_t index;
    uint16_t next_head;

    if (buf == 0) {
        g_usb_cdc_tx_head = 0U;
        g_usb_cdc_tx_tail = 0U;
        return;
    }

    for (index = 0U; index < len; ++index) {
        next_head = (uint16_t)((g_usb_cdc_tx_head + 1U) % BSP_USB_CDC_TX_BUFFER_SIZE);
        if (next_head == g_usb_cdc_tx_tail) {
            break;
        }
        g_usb_cdc_tx_buffer[g_usb_cdc_tx_head] = buf[index];
        g_usb_cdc_tx_head = next_head;
    }
}

bool bsp_usb_cdc_tx_pending(void)
{
    return g_usb_cdc_tx_head != g_usb_cdc_tx_tail;
}

uint8_t bsp_usb_cdc_peek_tx_byte(void)
{
    if (g_usb_cdc_tx_head == g_usb_cdc_tx_tail) {
        return 0U;
    }

    return g_usb_cdc_tx_buffer[g_usb_cdc_tx_tail];
}

void bsp_usb_cdc_drop_tx_byte(void)
{
    if (g_usb_cdc_tx_head != g_usb_cdc_tx_tail) {
        g_usb_cdc_tx_tail = (uint16_t)((g_usb_cdc_tx_tail + 1U) % BSP_USB_CDC_TX_BUFFER_SIZE);
    }
}
