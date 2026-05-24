#ifndef DELAY_H
#define DELAY_H

#include "stm32f10x.h"
#include <stdint.h>

void delay_init(void);
void delay_ms(uint32_t ms);
void delay_us(uint32_t us);
uint32_t delay_get_ms(void);
void delay_tick_inc(void);

#endif
