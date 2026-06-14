#include "bsp_main.h"
#include "cmsis_os.h"
#include "motor_main.h"
#include "sensor_main.h"

#ifndef STM32F40_41xxx
#define STM32F40_41xxx
#endif

#include "stm32f4xx.h"

#if defined(__CC_ARM)
#define BSP_FW_TAG_SECTION __attribute__((section(".FW_TAG")))
#define BSP_FW_TAG_RO_AT __attribute__((at(0x080091C0)))
#define BSP_FW_DBG_ADDR_AT __attribute__((at(0x080091D0)))
#define BSP_USED __attribute__((used))
#else
#define BSP_FW_TAG_SECTION
#define BSP_FW_TAG_RO_AT
#define BSP_FW_DBG_ADDR_AT
#define BSP_USED
#endif

extern osThreadId usbd_core_thread_id[];
extern uint32_t os_time;

#define BSP_PC_UART_RX_BUFFER_SIZE 256U

static volatile uint8_t g_pc_uart_rx_buffer[BSP_PC_UART_RX_BUFFER_SIZE];
static volatile uint16_t g_pc_uart_rx_head = 0U;
static volatile uint16_t g_pc_uart_rx_tail = 0U;

volatile uint32_t g_fw_build_tag BSP_FW_TAG_SECTION = 0x20260618U;
volatile uint32_t g_usbd_dbg_magic BSP_FW_TAG_SECTION = 0x52534554U;
volatile uint32_t g_usbd_dbg_reset_calls BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_ep0_arm_calls BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_cb_endpoint_event_addr BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_setup_event_calls BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_setup_event_last BSP_FW_TAG_SECTION = 0U;

volatile uint32_t g_usb_fs_irq_count BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_fs_irq_count BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_fs_reset_count BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_fs_enum_done_count BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_fs_setup_count BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_ep0_in_write_calls BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_ep0_in_write_len BSP_FW_TAG_SECTION = 0U;
volatile uint8_t g_usbd_ep0_in_write_first[32] BSP_FW_TAG_SECTION;
volatile uint32_t g_usbd_ep0_in_capture_len BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_ep0_in_capture_desc_type BSP_FW_TAG_SECTION = 0U;
volatile uint8_t g_usbd_ep0_in_capture_first[32] BSP_FW_TAG_SECTION;
volatile uint32_t g_usbd_ep0_in_xfcr_count BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_ep0_in_xfcr_last_len BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_ep0_setup_last_count BSP_FW_TAG_SECTION = 0U;
volatile uint8_t g_usbd_ep0_setup_last[8] BSP_FW_TAG_SECTION;
volatile uint32_t g_usbd_dbg_grxstsp_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_setup_sz_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_setup_read_ret_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_ep0_out_buf_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_ep0_out_data_size_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_ep0_out_buffer_index_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_doepctl0_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_ep0_in_write_to_fifo_ret_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_dtxfsts0_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_diepctl0_last BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_dieptsiz0_last BSP_FW_TAG_SECTION = 0U;

volatile uint32_t g_usbd_dbg_ep0_endpoint_read_calls BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_ep0_endpoint_read_len_last BSP_FW_TAG_SECTION = 0U;
volatile uint8_t g_usbd_dbg_ep0_endpoint_read_first[8] BSP_FW_TAG_SECTION;
volatile uint32_t g_usbd_dbg_usbd_core_calls BSP_FW_TAG_SECTION = 0U;
volatile int32_t g_usbd_dbg_usbd_initialize_ret BSP_FW_TAG_SECTION = 0;
volatile int32_t g_usbd_dbg_powercontrol_ret BSP_FW_TAG_SECTION = 0;
volatile int32_t g_usbd_dbg_connect_ret BSP_FW_TAG_SECTION = 0;
volatile uint32_t g_usbd_dbg_usb_cdc_init_calls BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_usbd_dbg_usb_preinit_calls BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_dbg_app_thread_create_id BSP_FW_TAG_SECTION = 0xFFFFFFFFU;
volatile uint32_t g_dbg_app_thread_started BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_dbg_kernel_running_at_boot BSP_FW_TAG_SECTION = 0xFFFFFFFFU;
volatile int32_t g_dbg_kernel_initialize_ret BSP_FW_TAG_SECTION = 0x7FFFFFFF;
volatile int32_t g_dbg_kernel_start_ret BSP_FW_TAG_SECTION = 0x7FFFFFFF;
volatile uint32_t g_dbg_os_error_code BSP_FW_TAG_SECTION = 0xFFFFFFFFU;
volatile uint32_t g_pc_uart1_rx_count BSP_FW_TAG_SECTION = 0U;
volatile uint32_t g_pc_uart1_tx_count BSP_FW_TAG_SECTION = 0U;

const uint32_t g_fw_build_tag_ro[4] BSP_FW_TAG_RO_AT BSP_USED = { 0x20260618U, 0x46575447U, 0x00000001U, 0x00000000U };

typedef struct
{
    uint32_t magic;
    uint32_t version;
    uint32_t addr_g_fw_build_tag;
    uint32_t addr_g_usbd_ep0_in_write_calls;
    uint32_t addr_g_usbd_ep0_in_write_first;
    uint32_t addr_g_usbd_ep0_setup_last_count;
    uint32_t addr_g_usbd_ep0_setup_last;
    uint32_t addr_g_usbd_dbg_setup_read_ret_last;
    uint32_t addr_g_usbd_dbg_cb_endpoint_event_addr;
    uint32_t addr_g_usbd_dbg_setup_event_calls;
    uint32_t addr_g_usbd_dbg_setup_event_last;

    uint32_t addr_g_usbd_dbg_ep0_endpoint_read_calls;
    uint32_t addr_g_usbd_dbg_ep0_endpoint_read_first;
    uint32_t addr_usbd_core_thread_id;
    uint32_t addr_g_usbd_dbg_usbd_core_calls;

    uint32_t addr_g_usb_fs_irq_count;
    uint32_t addr_g_usbd_fs_irq_count;
    uint32_t addr_g_usbd_fs_reset_count;
    uint32_t addr_g_usbd_fs_enum_done_count;
    uint32_t addr_g_usbd_fs_setup_count;

    uint32_t addr_g_usbd_dbg_usbd_initialize_ret;
    uint32_t addr_g_usbd_dbg_powercontrol_ret;
    uint32_t addr_g_usbd_dbg_connect_ret;
    uint32_t addr_g_usbd_dbg_usb_cdc_init_calls;
    uint32_t addr_g_usbd_dbg_usb_preinit_calls;
    uint32_t addr_g_dbg_app_thread_create_id;
    uint32_t addr_g_dbg_app_thread_started;
    uint32_t addr_g_dbg_kernel_running_at_boot;
    uint32_t addr_g_dbg_kernel_initialize_ret;
    uint32_t addr_g_dbg_kernel_start_ret;
    uint32_t addr_g_dbg_os_error_code;
    uint32_t addr_g_pc_uart1_rx_count;
    uint32_t addr_g_pc_uart1_tx_count;
} bsp_fw_dbg_addr_table_t;

#if defined(__CC_ARM)
#pragma diag_suppress 1296
#endif
const bsp_fw_dbg_addr_table_t g_fw_dbg_addr_table BSP_FW_DBG_ADDR_AT BSP_USED = {
    0x54424447U,
    0x20260618U,
    (uint32_t)&g_fw_build_tag,
    (uint32_t)&g_usbd_ep0_in_write_calls,
    (uint32_t)&g_usbd_ep0_in_write_first[0],
    (uint32_t)&g_usbd_ep0_setup_last_count,
    (uint32_t)&g_usbd_ep0_setup_last[0],
    (uint32_t)&g_usbd_dbg_setup_read_ret_last,
    (uint32_t)&g_usbd_dbg_cb_endpoint_event_addr,
    (uint32_t)&g_usbd_dbg_setup_event_calls,
    (uint32_t)&g_usbd_dbg_setup_event_last,

    (uint32_t)&g_usbd_dbg_ep0_endpoint_read_calls,
    (uint32_t)&g_usbd_dbg_ep0_endpoint_read_first[0],
    (uint32_t)&usbd_core_thread_id[0],
    (uint32_t)&g_usbd_dbg_usbd_core_calls,

    (uint32_t)&g_usb_fs_irq_count,
    (uint32_t)&g_usbd_fs_irq_count,
    (uint32_t)&g_usbd_fs_reset_count,
    (uint32_t)&g_usbd_fs_enum_done_count,
    (uint32_t)&g_usbd_fs_setup_count,

    (uint32_t)&g_usbd_dbg_usbd_initialize_ret,
    (uint32_t)&g_usbd_dbg_powercontrol_ret,
    (uint32_t)&g_usbd_dbg_connect_ret,
    (uint32_t)&g_usbd_dbg_usb_cdc_init_calls,
    (uint32_t)&g_usbd_dbg_usb_preinit_calls,
    (uint32_t)&g_dbg_app_thread_create_id,
    (uint32_t)&g_dbg_app_thread_started,
    (uint32_t)&g_dbg_kernel_running_at_boot,
    (uint32_t)&g_dbg_kernel_initialize_ret,
    (uint32_t)&g_dbg_kernel_start_ret,
    (uint32_t)&g_dbg_os_error_code,
    (uint32_t)&g_pc_uart1_rx_count,
    (uint32_t)&g_pc_uart1_tx_count,
};
#if defined(__CC_ARM)
#pragma diag_default 1296
#endif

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
                  | RCC_AHB1ENR_GPIOEEN
                  | RCC_AHB1ENR_GPIOFEN
                  | RCC_AHB1ENR_GPIOGEN
                  | RCC_AHB1ENR_GPIOHEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->AHB1ENR;

    GPIOE->MODER &= ~((3U << (0U * 2U)) | (3U << (1U * 2U)));
    GPIOE->MODER |= (1U << (0U * 2U)) | (1U << (1U * 2U));
    GPIOE->OTYPER &= ~((1U << 0U) | (1U << 1U));
    GPIOE->OSPEEDR |= (3U << (0U * 2U)) | (3U << (1U * 2U));
    GPIOE->PUPDR &= ~((3U << (0U * 2U)) | (3U << (1U * 2U)));
    GPIOE->ODR |= (1U << 0U) | (1U << 1U);

    GPIOE->MODER &= ~((3U << (2U * 2U)) | (3U << (3U * 2U)) | (3U << (4U * 2U)));
    GPIOE->PUPDR &= ~((3U << (2U * 2U)) | (3U << (3U * 2U)) | (3U << (4U * 2U)));
    GPIOE->PUPDR |= (1U << (2U * 2U)) | (1U << (3U * 2U)) | (1U << (4U * 2U));

    GPIOG->MODER &= ~((3U << (4U * 2U)) | (3U << (2U * 2U)) | (3U << (3U * 2U)));
    GPIOG->PUPDR &= ~((3U << (4U * 2U)) | (3U << (2U * 2U)) | (3U << (3U * 2U)));
    GPIOG->PUPDR |= (1U << (2U * 2U)) | (1U << (3U * 2U));

    SYSCFG->EXTICR[1] &= ~(0xFU << 0U);
    SYSCFG->EXTICR[1] |= (0x6U << 0U);
    EXTI->IMR |= (1U << 4U);
    EXTI->RTSR |= (1U << 4U);
    EXTI->FTSR |= (1U << 4U);
    EXTI->PR = (1U << 4U);
    NVIC_SetPriority(EXTI4_IRQn, 5U);
    NVIC_EnableIRQ(EXTI4_IRQn);

    GPIOF->MODER &= ~(3U << (15U * 2U));
    GPIOF->PUPDR &= ~(3U << (15U * 2U));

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
    GPIOB->MODER |= (1U << (13U * 2U)) | (1U << (14U * 2U)) | (1U << (15U * 2U));
    GPIOB->OTYPER &= ~((1U << 13U) | (1U << 14U) | (1U << 15U));
    GPIOB->OSPEEDR |= (3U << (13U * 2U)) | (3U << (14U * 2U)) | (3U << (15U * 2U));
    GPIOB->PUPDR &= ~((3U << (13U * 2U)) | (3U << (14U * 2U)) | (3U << (15U * 2U)));
    GPIOB->ODR &= ~((1U << 13U) | (1U << 14U) | (1U << 15U));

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

    GPIOB->MODER &= ~((3U << (6U * 2U)) | (3U << (7U * 2U)));
    GPIOB->MODER |= (2U << (6U * 2U)) | (2U << (7U * 2U));
    GPIOB->OSPEEDR |= (3U << (6U * 2U)) | (3U << (7U * 2U));
    GPIOB->PUPDR &= ~((3U << (6U * 2U)) | (3U << (7U * 2U)));
    GPIOB->PUPDR |= (1U << (7U * 2U));
    bsp_gpio_set_af(GPIOB, 6U, 7U);
    bsp_gpio_set_af(GPIOB, 7U, 7U);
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
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM1->DIER = TIM_DIER_UIE;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    NVIC_SetPriority(TIM1_UP_TIM10_IRQn, 6U);
    NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);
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

static void bsp_usart1_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;

    USART1->CR1 = 0U;
    USART1->CR2 = 0U;
    USART1->CR3 = 0U;
    USART1->BRR = 0x02D9U;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
    USART1->CR1 |= USART_CR1_RXNEIE;
    USART1->CR3 |= USART_CR3_EIE;
    NVIC_SetPriority(USART1_IRQn, 5U);
    NVIC_EnableIRQ(USART1_IRQn);
}

void USART1_IRQHandler(void)
{
    uint32_t sr;
    uint16_t next_head;
    uint8_t byte;

    sr = USART1->SR;
    while ((sr & USART_SR_RXNE) != 0U) {
        byte = (uint8_t)USART1->DR;
        next_head = (uint16_t)((g_pc_uart_rx_head + 1U) % BSP_PC_UART_RX_BUFFER_SIZE);
        if (next_head == g_pc_uart_rx_tail) {
            g_pc_uart_rx_tail = (uint16_t)((g_pc_uart_rx_tail + 1U) % BSP_PC_UART_RX_BUFFER_SIZE);
        }
        g_pc_uart_rx_buffer[g_pc_uart_rx_head] = byte;
        g_pc_uart_rx_head = next_head;
        g_pc_uart1_rx_count++;
        sr = USART1->SR;
    }

    if ((sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) != 0U) {
        (void)USART1->DR;
    }
}

void TIM1_UP_TIM10_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_UIF) != 0U) {
        TIM1->SR &= ~TIM_SR_UIF;
        motor_task_fast();
    }
}

void EXTI4_IRQHandler(void)
{
    if ((EXTI->PR & (1U << 4U)) != 0U) {
        EXTI->PR = (1U << 4U);
        sensor_on_photo_level_changed(bsp_photo_get_level());
    }
}

void bsp_init(void)
{
    SystemCoreClockUpdate();
    bsp_gpio_init();
    bsp_tim1_pwm_init();
    bsp_tim8_encoder_init();
    bsp_usart3_init();
    bsp_usart1_init();
    bsp_pc_uart_write((const uint8_t *)"U1OK\r\n", 6U);
    g_usb_fs_irq_count = 0U;
    g_usbd_fs_irq_count = 0U;
    g_usbd_fs_reset_count = 0U;
    g_usbd_fs_enum_done_count = 0U;
    g_usbd_fs_setup_count = 0U;
}

void bsp_tick_inc(void)
{
}

uint32_t bsp_get_tick_ms(void)
{
    return os_time;
}

bool bsp_photo_get_level(void)
{
    /* The installed optocoupler now presents an active-low raw level on PG4. */
    return !bsp_photo_pg4_get_level();
}

bool bsp_photo_pf15_get_level(void)
{
    return (GPIOF->IDR & (1U << 15U)) != 0U;
}

bool bsp_photo_pg4_get_level(void)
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

bool bsp_key0_is_pressed(void)
{
    return (GPIOE->IDR & (1U << 2U)) == 0U;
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

bool bsp_zero_u_get_level(void)
{
    return (GPIOH->IDR & (1U << 10U)) != 0U;
}

bool bsp_zero_v_get_level(void)
{
    return (GPIOH->IDR & (1U << 11U)) != 0U;
}

bool bsp_zero_w_get_level(void)
{
    return (GPIOH->IDR & (1U << 12U)) != 0U;
}

bool bsp_encoder_a_get_level(void)
{
    return (GPIOC->IDR & (1U << 6U)) != 0U;
}

bool bsp_encoder_b_get_level(void)
{
    return (GPIOC->IDR & (1U << 7U)) != 0U;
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

void bsp_tim1_set_phase_drive(uint16_t u, uint16_t v, uint16_t w, uint8_t output_mask)
{
    TIM1->CCR1 = u;
    TIM1->CCR2 = v;
    TIM1->CCR3 = w;
    GPIOB->ODR &= ~((1U << 13U) | (1U << 14U) | (1U << 15U));
    if ((output_mask & BSP_TIM1_OUTPUT_UL) != 0U) {
        GPIOB->ODR |= (1U << 13U);
    }
    if ((output_mask & BSP_TIM1_OUTPUT_VL) != 0U) {
        GPIOB->ODR |= (1U << 14U);
    }
    if ((output_mask & BSP_TIM1_OUTPUT_WL) != 0U) {
        GPIOB->ODR |= (1U << 15U);
    }
}

void bsp_tim1_set_pwm(uint16_t u, uint16_t v, uint16_t w)
{
    bsp_tim1_set_phase_drive(u, v, w, BSP_TIM1_OUTPUT_ALL);
}

void bsp_motor_outputs_enable(bool enable)
{
    if (enable) {
        TIM1->BDTR |= TIM_BDTR_MOE;
    } else {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    }
}

bool bsp_motor_outputs_are_enabled(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) != 0U;
}

void bsp_motor_brake_set(bool enable)
{
    if (enable) {
        GPIOB->ODR |= (1U << 12U);
    } else {
        GPIOB->ODR &= ~(1U << 12U);
    }
}

bool bsp_motor_brake_get(void)
{
    return (GPIOB->ODR & (1U << 12U)) != 0U;
}

void bsp_motor_shutdown_set(bool enable)
{
    if (enable) {
        GPIOF->ODR &= ~(1U << 10U);
    } else {
        GPIOF->ODR |= (1U << 10U);
    }
}

bool bsp_motor_shutdown_get(void)
{
    return (GPIOF->ODR & (1U << 10U)) != 0U;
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

bool bsp_pc_uart_rx_ready(void)
{
    return g_pc_uart_rx_head != g_pc_uart_rx_tail;
}

uint8_t bsp_pc_uart_read_byte(void)
{
    uint8_t byte;
    
    
    if (g_pc_uart_rx_head == g_pc_uart_rx_tail) {
        return 0U;
    }

    byte = g_pc_uart_rx_buffer[g_pc_uart_rx_tail];
    g_pc_uart_rx_tail = (uint16_t)((g_pc_uart_rx_tail + 1U) % BSP_PC_UART_RX_BUFFER_SIZE);
    return byte;
}

void bsp_pc_uart_write_byte(uint8_t byte)
{
    while ((USART1->SR & USART_SR_TXE) == 0U) {
    }
    USART1->DR = byte;
    g_pc_uart1_tx_count++;
}

void bsp_pc_uart_write(const uint8_t *buf, uint16_t len)
{
    uint16_t index;

    if (buf == 0) {
        return;
    }

    for (index = 0U; index < len; ++index) {
        bsp_pc_uart_write_byte(buf[index]);
    }
    while ((USART1->SR & USART_SR_TC) == 0U) {
    }
}
