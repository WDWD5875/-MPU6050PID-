#ifndef BSP_USART1_H
#define BSP_USART1_H

#include "stm32f10x.h"
#include <stdint.h>

/* 初始化USART1发送口。
 * 当前工程把PA9配置为TX，仅发送总线舵机控制指令，不启用接收。 */
void bsp_usart1_init(uint32_t baudrate);

/* 发送单个字节。
 * 内部轮询TXE标志位，确保发送数据寄存器已空。 */
void bsp_usart1_send_byte(uint8_t byte);

/* 连续发送一段缓冲区数据。
 * 常用于发送已经组好的多字节命令帧。 */
void bsp_usart1_send_buffer(const uint8_t *buffer, uint16_t length);

/* 发送以\0结尾的字符串。
 * 适合直接发送 "#000P1500T0100!" 这种ASCII协议文本。 */
void bsp_usart1_send_string(const char *string);

#endif
