#include "pid.h"

/*
 * 归一化限幅
 * 说明：把数值限制在[min_value, max_value]之间。
 */
static float pid_clamp_f32(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }

    return value;
}

void pid_init(pid_t *pid)
{
    /* 防止上层传入空指针导致访问异常 */
    if (pid == 0) {
        return;
    }

    /* 初始化后全部状态清零，由应用层再写入实际参数 */
    pid->kp = 0.0f;
    pid->ki = 0.0f;
    pid->kd = 0.0f;
    pid->dt_s = 0.01f;
    pid->target = 0.0f;
    pid->feedback = 0.0f;
    pid->error = 0.0f;
    pid->prev_error = 0.0f;
    pid->integral = 0.0f;
    pid->output = 0.0f;
    pid->integral_limit = 0.0f;
    pid->output_limit_pos = 0.0f;
    pid->output_limit_neg = 0.0f;
}

void pid_set_params(pid_t *pid,
                    float kp,
                    float ki,
                    float kd,
                    float dt_s,
                    float integral_limit,
                    float output_limit_neg,
                    float output_limit_pos)
{
    if (pid == 0) {
        return;
    }

    /* 把控制参数和限幅参数统一写入结构体，后续主循环直接调用 pid_calc 即可 */
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->dt_s = dt_s;
    pid->integral_limit = integral_limit;
    pid->output_limit_neg = output_limit_neg;
    pid->output_limit_pos = output_limit_pos;
}

float pid_calc(pid_t *pid, float target, float feedback)
{
    float derivative;

    if (pid == 0) {
        return 0.0f;
    }

    /* 保存本次输入，便于调试时直接观察结构体中的实时状态 */
    pid->target = target;
    pid->feedback = feedback;
    pid->error = pid->target - pid->feedback;

    /* 积分项按离散积分公式累加，并做抗积分饱和限幅 */
    pid->integral += pid->error * pid->dt_s;
    pid->integral = pid_clamp_f32(pid->integral, -pid->integral_limit, pid->integral_limit);

    /* 微分项使用相邻两次误差差分近似 */
    derivative = (pid->error - pid->prev_error) / pid->dt_s;

    /* 按标准离散PID公式计算输出 */
    pid->output = (pid->kp * pid->error) +
                  (pid->ki * pid->integral) +
                  (pid->kd * derivative);

    /* 输出限幅用于约束舵机目标量，避免控制量过大 */
    pid->output = pid_clamp_f32(pid->output, -pid->output_limit_neg, pid->output_limit_pos);

    /* 保存本次误差，供下一次微分计算使用 */
    pid->prev_error = pid->error;

    return pid->output;
}
