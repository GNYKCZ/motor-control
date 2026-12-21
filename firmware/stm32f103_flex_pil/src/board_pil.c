#include "board_pil.h"
#include "stm32f103_regs.h"

#define RX_RING_SIZE 256u
#define RX_RING_MASK (RX_RING_SIZE - 1u)

static volatile uint8_t g_rx_ring[RX_RING_SIZE];
static volatile uint32_t g_rx_head = 0u;
static volatile uint32_t g_rx_tail = 0u;
static void (*volatile g_tim2_cb)(void) = 0;

extern uint32_t _estack;
extern uint32_t _stack_bottom;

void board_pil_clock_init(void)
{
    /* HSE 8 MHz -> PLL x9 = 72 MHz, AHB=72 MHz, APB1=36 MHz, APB2=72 MHz, 2 Flash wait states */
    RCC->CR |= RCC_CR_HSEON;
    while ((RCC->CR & RCC_CR_HSERDY) == 0u) {
    }

    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;
    RCC->CFGR = RCC_CFGR_HPRE_DIV1
              | RCC_CFGR_PPRE1_DIV2
              | RCC_CFGR_PPRE2_DIV1
              | RCC_CFGR_PLLSRC
              | RCC_CFGR_PLLMULL9;

    RCC->CR |= RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0u) {
    }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }
}

void board_pil_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t board_pil_dwt_cycles(void)
{
    return DWT->CYCCNT;
}

void board_pil_uart_init(uint32_t baud)
{
    /* USART2: PA2 TX (AF PP 50MHz), PA3 RX (Floating Input), APB1 = 36 MHz */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;

    uint32_t crl = GPIOA->CRL;
    crl &= ~(0xFu << (2u * 4u));
    crl |= (0xBu << (2u * 4u)); /* PA2: AF Push-Pull 50 MHz */
    crl &= ~(0xFu << (3u * 4u));
    crl |= (0x4u << (3u * 4u)); /* PA3: Floating input */
    GPIOA->CRL = crl;

    USART2->CR1 = 0u;
    USART2->CR2 = 0u;
    USART2->CR3 = 0u;
    /* PCLK1 = 36 MHz, oversampling x16 -> BRR = round(36e6 / baud) */
    uint32_t pclk1 = BOARD_PIL_SYSCLK_HZ / 2u;
    USART2->BRR = (pclk1 + (baud / 2u)) / baud;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    NVIC_SetPriority(USART2_IRQn, 2u);
    NVIC_EnableIRQ(USART2_IRQn);
}

void board_pil_uart_write(const uint8_t *data, size_t len)
{
    for (size_t i = 0u; i < len; ++i) {
        while ((USART2->SR & USART_SR_TXE) == 0u) {
        }
        USART2->DR = data[i];
    }
    while ((USART2->SR & USART_SR_TC) == 0u) {
    }
}

void board_pil_uart_puts(const char *s)
{
    while (*s != '\0') {
        while ((USART2->SR & USART_SR_TXE) == 0u) {
        }
        USART2->DR = (uint8_t)(*s++);
    }
    while ((USART2->SR & USART_SR_TC) == 0u) {
    }
}

bool board_pil_uart_pop_rx(uint8_t *byte_out)
{
    uint32_t tail = g_rx_tail;
    if (tail == g_rx_head) {
        return false;
    }
    *byte_out = g_rx_ring[tail];
    __DMB();
    g_rx_tail = (tail + 1u) & RX_RING_MASK;
    return true;
}

void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u) {
        uint8_t b = (uint8_t)(USART2->DR & 0xFFu);
        uint32_t head = g_rx_head;
        uint32_t next = (head + 1u) & RX_RING_MASK;
        if (next != g_rx_tail) {
            g_rx_ring[head] = b;
            __DMB();
            g_rx_head = next;
        }
    }
}

void board_pil_tim2_1khz_start(void (*tick_cb)(void))
{
    g_tim2_cb = tick_cb;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->CR1 = 0u;
    /* APB1 prescaler = 2 -> TIM2CLK = 72 MHz; PSC=71 -> 1 MHz; ARR=999 -> 1.000 kHz */
    TIM2->PSC = 71u;
    TIM2->ARR = 999u;
    TIM2->CNT = 0u;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0u;
    TIM2->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM2_IRQn, 1u);
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 = TIM_CR1_CEN;
}

void board_pil_tim2_stop(void)
{
    TIM2->CR1 = 0u;
    TIM2->DIER = 0u;
    NVIC_DisableIRQ(TIM2_IRQn);
    g_tim2_cb = 0;
}

void TIM2_IRQHandler(void)
{
    if ((TIM2->SR & TIM_SR_UIF) != 0u) {
        TIM2->SR = ~TIM_SR_UIF;
        __DSB();
        void (*cb)(void) = g_tim2_cb;
        if (cb != 0) {
            cb();
        }
    }
}

uint16_t board_pil_stack_peak_bytes(void)
{
    const uint32_t *w = &_stack_bottom;
    const uint32_t *top = &_estack;
    while (w < top && *w == 0xA5A5A5A5u) {
        ++w;
    }
    uintptr_t used = (uintptr_t)top - (uintptr_t)w;
    if (used > 0xFFFFu) {
        return 0xFFFFu;
    }
    return (uint16_t)used;
}
