/** 阅读定位：串口命令与自动准备提示：RX IRQ只累积和校验固定CRC帧，STOP先撤输出；main消费命令并借用静态TX缓冲至UART完成。STATUS/采零/读取不赋予运动资格；默认运动只由READY后的新PA12手势触发。
 * 完整调用链、当前板测事实和文件地图见docs/code_reading_guide.md。 */
/** P1a-1无输出命令：IRQ逐字节校验，STOP先禁用再排回执；不提供使能入口。 */
#ifndef COMMAND_H
#define COMMAND_H
#include <stdbool.h>
#include <stdint.h>

/** 采样/串口IRQ启用前调用一次；重启清序号和待回执，不重放动作。 */
void command_init(void);
/** main初始化后启用一次启动版本报告；不使能PWM、不消耗命令序号。 */
void command_enable_version_report(void);
/** 采样已启动后显式启用；仅两点固件自动准备/报告，绝不触发输出或重试动作。 */
void command_enable_local_flow(void);
/** UART RX IRQ调用，单字节、最多8轮CRC；now_us为设备时间。 */
void command_receive_byte(uint8_t byte, uint32_t now_us);
/** UART错误IRQ调用：丢到真实LF边界，不将尾片段当新命令。 */
void command_receive_error(void);
/** 前台每次最多生成一个回执字符；true表示回执占用发送优先级，日志本轮让出。 */
bool command_poll(uint32_t now_us);
#endif
