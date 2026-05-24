#ifndef BUS_SERVO_H
#define BUS_SERVO_H

#include <stdint.h>

#define BUS_SERVO_ID_000            0U
#define BUS_SERVO_ID_001            1U
#define BUS_SERVO_BAUDRATE_DEFAULT  115200U

/* 初始化总线舵机驱动。
 * 本质上是初始化底层USART1发送口。 */
void bus_servo_init(uint32_t baudrate);

/* 控制单个舵机移动。
 * 会按上位机协议格式组出一帧ASCII命令，例如：
 * #001P1500T0100! */
void bus_servo_move(uint8_t id, uint16_t position, uint16_t time_ms);

/* 同时给000号和001号舵机下发组合命令。
 * 适合需要两个舵机尽量同步动作的场景。 */
void bus_servo_move_pair(uint16_t position_000, uint16_t position_001, uint16_t time_ms);

#endif
