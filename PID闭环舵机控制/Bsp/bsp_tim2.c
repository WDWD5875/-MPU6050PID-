#include "bsp_tim2.h"

void bsp_tim2_init(uint16_t period_ms)
{
    TIM_TimeBaseInitTypeDef tim;
    uint16_t prescaler;
    uint16_t arr;

    /* 避免调用者传入0导致自动重装载值无意义 */
    if (period_ms == 0U) {
        period_ms = 1U;
    }

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /*
     * 当前工程按72MHz系统时钟配置。
     * 先把TIM2计数频率分到10kHz，也就是0.1ms一个计数。
     */
    prescaler = (uint16_t)((SystemCoreClock / 10000U) - 1U);
    arr = (uint16_t)((period_ms * 10U) - 1U);

    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler = prescaler;
    tim.TIM_CounterMode = TIM_CounterMode_Up;
    tim.TIM_Period = arr;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    tim.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM2, &tim);

    /* 先清一次更新标志，再启动计数器 */
    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    TIM_Cmd(TIM2, ENABLE);
}

uint8_t bsp_tim2_get_update_flag(void)
{
    /* 主循环通过轮询这个标志来判断是否到达新的控制时刻 */
    return (TIM_GetFlagStatus(TIM2, TIM_FLAG_Update) != RESET) ? 1U : 0U;
}

void bsp_tim2_clear_update_flag(void)
{
    /* 每次处理完一个控制周期后都要清除UIF */
    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
}
