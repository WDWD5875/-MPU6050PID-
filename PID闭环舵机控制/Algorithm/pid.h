#ifndef PID_H
#define PID_H

#include <stdint.h>

/*
 * PID控制器结构体
 * 说明：
 * 1. kp/ki/kd 为可动态修改的控制参数
 * 2. dt_s 为控制周期，单位为秒
 * 3. target 为目标值，feedback 为反馈值
 * 4. integral / prev_error 为内部状态，供计算函数使用
 */
typedef struct
{
    /* 比例、积分、微分三个控制参数 */
    float kp;
    float ki;
    float kd;

    /* 控制周期，单位为秒 */
    float dt_s;

    /* 当前目标值与反馈值 */
    float target;
    float feedback;

    /* 当前误差与上一次误差 */
    float error;
    float prev_error;

    /* 积分累计值与最终输出值 */
    float integral;
    float output;

    /* 积分限幅和输出正负限幅 */
    float integral_limit;
    float output_limit_pos;
    float output_limit_neg;
} pid_t;

/* 初始化PID结构体，把全部状态清零 */
void pid_init(pid_t *pid);

/* 配置PID参数与限幅范围，便于在应用层统一调参 */
void pid_set_params(pid_t *pid,
                    float kp,
                    float ki,
                    float kd,
                    float dt_s,
                    float integral_limit,
                    float output_limit_neg,
                    float output_limit_pos);

/* 根据目标值和反馈值计算一次新的PID输出 */
float pid_calc(pid_t *pid, float target, float feedback);

#endif
