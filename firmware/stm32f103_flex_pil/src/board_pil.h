#ifndef BOARD_PIL_H
#define BOARD_PIL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BOARD_PIL_SYSCLK_HZ 72000000u
#ifndef PIL_UART_BAUD
#define PIL_UART_BAUD 230400u
#endif

void board_pil_clock_init(void);
void board_pil_dwt_init(void);
uint32_t board_pil_dwt_cycles(void);

void board_pil_uart_init(uint32_t baud);
void board_pil_uart_write(const uint8_t *data, size_t len);
void board_pil_uart_puts(const char *s);
bool board_pil_uart_pop_rx(uint8_t *byte_out);

void board_pil_tim2_1khz_start(void (*tick_cb)(void));
void board_pil_tim2_stop(void);

/* 扫描 0xA5A5A5A5 栈水印并返回运行期真实栈峰值使用字节数（上限 2048 B）。 */
uint16_t board_pil_stack_peak_bytes(void);

#endif /* BOARD_PIL_H */
