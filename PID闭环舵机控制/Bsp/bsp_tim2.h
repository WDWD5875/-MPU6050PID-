#ifndef BSP_TIM2_H
#define BSP_TIM2_H

#include "stm32f10x.h"
#include <stdint.h>

/*
 * TIM2 5ms节拍定时器
 * 说明：
 * 1. 采用自动重装载模式
 * 2. 主循环轮询更新标志位(UIF)
 * 3. 适合做裸机控制节拍，不依赖中断
 */
void bsp_tim2_init(uint16_t period_ms);

/* 读取TIM2更新事件标志位，返回1表示已经到达一个控制周期 */
uint8_t bsp_tim2_get_update_flag(void);

/* 清除TIM2更新事件标志位，为下一次轮询做准备 */
void bsp_tim2_clear_update_flag(void);

#endif
