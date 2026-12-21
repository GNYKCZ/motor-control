#ifndef STM32F103_REGS_H
#define STM32F103_REGS_H

/* Minimal, self-contained STM32F103xB (RM0008) & ARM Cortex-M3 (ARMv7-M TRM)
 * register definitions for GNU Arm Embedded GCC (-std=c99 -pedantic -Werror),
 * decoupling this standalone PIL firmware from Keil-only CMSIS headers.
 */

#include <stdint.h>

#define REG_IO volatile

typedef struct {
    REG_IO uint32_t CR;
    REG_IO uint32_t CFGR;
    REG_IO uint32_t CIR;
    REG_IO uint32_t APB2RSTR;
    REG_IO uint32_t APB1RSTR;
    REG_IO uint32_t AHBENR;
    REG_IO uint32_t APB2ENR;
    REG_IO uint32_t APB1ENR;
    REG_IO uint32_t BDCR;
    REG_IO uint32_t CSR;
} RCC_TypeDef;

typedef struct {
    REG_IO uint32_t ACR;
    REG_IO uint32_t KEYR;
    REG_IO uint32_t OPTKEYR;
    REG_IO uint32_t SR;
    REG_IO uint32_t CR;
    REG_IO uint32_t AR;
    REG_IO uint32_t RESERVED;
    REG_IO uint32_t OBR;
    REG_IO uint32_t WRPR;
} FLASH_TypeDef;

typedef struct {
    REG_IO uint32_t CRL;
    REG_IO uint32_t CRH;
    REG_IO uint32_t IDR;
    REG_IO uint32_t ODR;
    REG_IO uint32_t BSRR;
    REG_IO uint32_t BRR;
    REG_IO uint32_t LCKR;
} GPIO_TypeDef;

typedef struct {
    REG_IO uint32_t SR;
    REG_IO uint32_t DR;
    REG_IO uint32_t BRR;
    REG_IO uint32_t CR1;
    REG_IO uint32_t CR2;
    REG_IO uint32_t CR3;
    REG_IO uint32_t GTPR;
} USART_TypeDef;

typedef struct {
    REG_IO uint32_t CR1;
    REG_IO uint32_t CR2;
    REG_IO uint32_t SMCR;
    REG_IO uint32_t DIER;
    REG_IO uint32_t SR;
    REG_IO uint32_t EGR;
    REG_IO uint32_t CCMR1;
    REG_IO uint32_t CCMR2;
    REG_IO uint32_t CCER;
    REG_IO uint32_t CNT;
    REG_IO uint32_t PSC;
    REG_IO uint32_t ARR;
    REG_IO uint32_t RCR;
    REG_IO uint32_t CCR1;
    REG_IO uint32_t CCR2;
    REG_IO uint32_t CCR3;
    REG_IO uint32_t CCR4;
    REG_IO uint32_t BDTR;
    REG_IO uint32_t DCR;
    REG_IO uint32_t DMAR;
} TIM_TypeDef;

typedef struct {
    REG_IO uint32_t CTRL;
    REG_IO uint32_t CYCCNT;
} DWT_Type;

typedef struct {
    REG_IO uint32_t DHCSR;
    REG_IO uint32_t DCRSR;
    REG_IO uint32_t DCRDR;
    REG_IO uint32_t DEMCR;
} CoreDebug_Type;

typedef struct {
    REG_IO uint32_t ISER[8u];
           uint32_t RESERVED0[24u];
    REG_IO uint32_t ICER[8u];
           uint32_t RESERVED1[24u];
    REG_IO uint32_t ISPR[8u];
           uint32_t RESERVED2[24u];
    REG_IO uint32_t ICPR[8u];
           uint32_t RESERVED3[24u];
    REG_IO uint32_t IABR[8u];
           uint32_t RESERVED4[56u];
    REG_IO uint8_t  IP[240u];
} NVIC_Type;

/* Peripheral & Core Base Addresses */
#define PERIPH_BASE         0x40000000UL
#define APB1PERIPH_BASE     PERIPH_BASE
#define APB2PERIPH_BASE     (PERIPH_BASE + 0x00010000UL)
#define AHBPERIPH_BASE      (PERIPH_BASE + 0x00020000UL)

#define TIM2_BASE           (APB1PERIPH_BASE + 0x00000000UL)
#define USART2_BASE         (APB1PERIPH_BASE + 0x00004400UL)
#define GPIOA_BASE          (APB2PERIPH_BASE + 0x00000800UL)
#define RCC_BASE            (AHBPERIPH_BASE  + 0x00001000UL)
#define FLASH_R_BASE        (AHBPERIPH_BASE  + 0x00002000UL)

#define DWT_BASE            0xE0001000UL
#define NVIC_BASE           0xE000E100UL
#define CoreDebug_BASE      0xE000EDF0UL

#define TIM2                ((TIM_TypeDef *)TIM2_BASE)
#define USART2              ((USART_TypeDef *)USART2_BASE)
#define GPIOA               ((GPIO_TypeDef *)GPIOA_BASE)
#define RCC                 ((RCC_TypeDef *)RCC_BASE)
#define FLASH               ((FLASH_TypeDef *)FLASH_R_BASE)
#define DWT                 ((DWT_Type *)DWT_BASE)
#define NVIC                ((NVIC_Type *)NVIC_BASE)
#define CoreDebug           ((CoreDebug_Type *)CoreDebug_BASE)

/* RCC bit definitions */
#define RCC_CR_HSEON        (1UL << 16)
#define RCC_CR_HSERDY       (1UL << 17)
#define RCC_CR_PLLON        (1UL << 24)
#define RCC_CR_PLLRDY       (1UL << 25)

#define RCC_CFGR_SW         (0x3UL << 0)
#define RCC_CFGR_SW_PLL     (0x2UL << 0)
#define RCC_CFGR_SWS        (0x3UL << 2)
#define RCC_CFGR_SWS_PLL    (0x2UL << 2)
#define RCC_CFGR_HPRE_DIV1  (0x0UL << 4)
#define RCC_CFGR_PPRE1_DIV2 (0x4UL << 8)
#define RCC_CFGR_PPRE2_DIV1 (0x0UL << 11)
#define RCC_CFGR_PLLSRC     (1UL << 16)
#define RCC_CFGR_PLLMULL9   (0x7UL << 18)

#define RCC_APB2ENR_AFIOEN  (1UL << 0)
#define RCC_APB2ENR_IOPAEN  (1UL << 2)
#define RCC_APB1ENR_TIM2EN  (1UL << 0)
#define RCC_APB1ENR_USART2EN (1UL << 17)

/* FLASH ACR bit definitions */
#define FLASH_ACR_LATENCY_2 (0x2UL << 0)
#define FLASH_ACR_PRFTBE    (1UL << 4)

/* USART bit definitions */
#define USART_SR_ORE        (1UL << 3)
#define USART_SR_RXNE       (1UL << 5)
#define USART_SR_TC         (1UL << 6)
#define USART_SR_TXE        (1UL << 7)

#define USART_CR1_RE        (1UL << 2)
#define USART_CR1_TE        (1UL << 3)
#define USART_CR1_RXNEIE    (1UL << 5)
#define USART_CR1_UE        (1UL << 13)

/* TIM bit definitions */
#define TIM_CR1_CEN         (1UL << 0)
#define TIM_DIER_UIE        (1UL << 0)
#define TIM_SR_UIF          (1UL << 0)
#define TIM_EGR_UG          (1UL << 0)

/* Cortex-M3 CoreDebug / DWT bit definitions */
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
#define DWT_CTRL_CYCCNTENA_Msk     (1UL << 0)

/* External IRQ numbers (STM32F103xB) */
typedef enum {
    TIM2_IRQn   = 28,
    USART2_IRQn = 38
} IRQn_Type;

static inline void __DMB(void)
{
    __asm__ volatile ("dmb 0xF" ::: "memory");
}

static inline void __DSB(void)
{
    __asm__ volatile ("dsb 0xF" ::: "memory");
}

static inline void __ISB(void)
{
    __asm__ volatile ("isb 0xF" ::: "memory");
}

static inline void NVIC_SetPriority(IRQn_Type irqn, uint32_t priority)
{
    /* STM32F103 implements 4 upper priority bits (__NVIC_PRIO_BITS = 4) */
    NVIC->IP[(uint32_t)irqn] = (uint8_t)((priority << 4u) & 0xFFu);
}

static inline void NVIC_EnableIRQ(IRQn_Type irqn)
{
    uint32_t idx = (uint32_t)irqn;
    NVIC->ISER[idx >> 5u] = (1UL << (idx & 0x1Fu));
}

static inline void NVIC_DisableIRQ(IRQn_Type irqn)
{
    uint32_t idx = (uint32_t)irqn;
    NVIC->ICER[idx >> 5u] = (1UL << (idx & 0x1Fu));
    __DSB();
    __ISB();
}

#endif /* STM32F103_REGS_H */
