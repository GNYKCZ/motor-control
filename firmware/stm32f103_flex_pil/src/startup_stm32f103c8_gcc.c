#include <stdint.h>

extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;
extern uint32_t _estack;
extern uint32_t _stack_bottom;

int main(void);

void Default_Handler(void)
{
    for (;;) {
    }
}

void NMI_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)     __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void TIM2_IRQHandler(void)    __attribute__((weak, alias("Default_Handler")));
void USART2_IRQHandler(void)  __attribute__((weak, alias("Default_Handler")));

void Reset_Handler(void)
{
    /* 1. Copy .data from Flash to SRAM */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    /* 2. Zero .bss */
    dst = &_sbss;
    while (dst < &_ebss) {
        *dst++ = 0u;
    }

    /* 3. Paint stack watermark (0xA5A5A5A5) below current SP with 64-byte guard margin */
    uint32_t sp_val = 0u;
    __asm__ volatile ("mov %0, sp" : "=r" (sp_val));
    uint32_t *paint_end = (uint32_t *)(uintptr_t)((sp_val > 64u) ? ((sp_val - 64u) & ~3u) : 0u);
    uint32_t *w = &_stack_bottom;
    while (w < paint_end) {
        *w++ = 0xA5A5A5A5u;
    }

    (void)main();
    for (;;) {
    }
}

/* STM32F103xB Vector Table (ISO C99 pedantic-clean union, zero object-to-function casts) */
typedef union {
    void (*handler)(void);
    void *stack_ptr;
} vector_entry_t;

__attribute__((section(".isr_vector"), used))
const vector_entry_t g_isr_vector[16u + 43u] = {
    [0]       = { .stack_ptr = &_estack },
    [1]       = { .handler = Reset_Handler },
    [2]       = { .handler = NMI_Handler },
    [3]       = { .handler = HardFault_Handler },
    [4]       = { .handler = MemManage_Handler },
    [5]       = { .handler = BusFault_Handler },
    [6]       = { .handler = UsageFault_Handler },
    [11]      = { .handler = SVC_Handler },
    [12]      = { .handler = DebugMon_Handler },
    [14]      = { .handler = PendSV_Handler },
    [15]      = { .handler = SysTick_Handler },
    /* External IRQs: TIM2 = IRQ28 -> index 44; USART2 = IRQ38 -> index 54 */
    [16 + 28] = { .handler = TIM2_IRQHandler },
    [16 + 38] = { .handler = USART2_IRQHandler }
};
