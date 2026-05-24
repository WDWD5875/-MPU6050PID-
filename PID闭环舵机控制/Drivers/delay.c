


#include "delay.h"

static volatile uint32_t delay_ms_ticks;

void delay_init(void)
{
    delay_ms_ticks = 0U;
    SysTick_Config(SystemCoreClock / 1000U);
}

void delay_tick_inc(void)
{
    delay_ms_ticks++;
}

uint32_t delay_get_ms(void)
{
    return delay_ms_ticks;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = delay_get_ms();

    while ((delay_get_ms() - start) < ms) {
    }
}

void delay_us(uint32_t us)
{
    uint32_t count;

    count = (SystemCoreClock / 8000000U) * us;
    if (count == 0U) {
        count = 1U;
    }

    while (count-- != 0U) {
        __NOP();
    }
}
