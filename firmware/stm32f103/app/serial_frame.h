#ifndef APP_SERIAL_FRAME_H
#define APP_SERIAL_FRAME_H

#include <stdint.h>

/* CRC-16/CCITT-FALSE。初值 0xffff，由各协议调用者定义参与计算的字节范围。 */
static inline uint16_t serial_crc_byte(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)((uint16_t)byte << 8);
    for (unsigned bit = 0; bit < 8u; ++bit) {
        crc = (uint16_t)(((uint32_t)crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}

static inline char serial_hex_digit(uint32_t value, unsigned shift)
{
    static const char digits[] = "0123456789ABCDEF";
    return digits[(value >> shift) & 15u];
}

/* 调用者为 CRC 和 CRLF 留出 6 字节，返回最终长度。
 * 独立收尾避免 Keil 将逐位 CRC 展开到多个固定帧路径，增加 Flash 占用。 */
static __attribute__((noinline, unused)) unsigned serial_finish_line(char *line, unsigned length)
{
    uint16_t crc = 0xffffu;
#if defined(__clang__)
#pragma clang loop unroll(disable)
#endif
    for (unsigned i = 0; i < length; ++i) {
        crc = serial_crc_byte(crc, (uint8_t)line[i]);
    }
    for (unsigned i = 0; i < 4u; ++i) {
        line[length++] = serial_hex_digit(crc, 12u - 4u * i);
    }
    line[length++] = '\r';
    line[length++] = '\n';
    return length;
}

#endif
