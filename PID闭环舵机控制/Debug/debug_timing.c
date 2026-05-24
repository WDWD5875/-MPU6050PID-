#include "debug_timing.h"

#include "delay.h"

/* 这些变量统一用volatile修饰，方便在调试器中实时观察，
 * 同时避免被编译器优化到难以追踪。 */
volatile uint32_t debug_mpu_read_cycles;
volatile uint32_t debug_mpu_read_us;
volatile uint32_t debug_oled_refresh_cycles;
volatile uint32_t debug_oled_refresh_us;
volatile uint32_t debug_total_update_cycles;
volatile uint32_t debug_total_update_us;
volatile uint32_t debug_update_count;
volatile uint32_t debug_last_read_ok;
volatile int16_t debug_gyro_raw_x;
volatile int16_t debug_gyro_raw_y;
volatile int16_t debug_gyro_raw_z;
volatile int16_t debug_accel_raw_x;
volatile int16_t debug_accel_raw_y;
volatile int16_t debug_accel_raw_z;
volatile uint32_t debug_raw_update_count;
volatile float debug_pitch_deg;
volatile float debug_roll_deg;
volatile float debug_yaw_deg;
volatile float debug_roll_feedback_deg;
volatile float debug_roll_error_deg;
volatile float debug_pid_output;
volatile int16_t debug_servo001_target;

void debug_timing_init(void)
{
    /* 启动时全部清零，确保每次复位后的调试视图一致。 */
    debug_mpu_read_cycles = 0U;
    debug_mpu_read_us = 0U;
    debug_oled_refresh_cycles = 0U;
    debug_oled_refresh_us = 0U;
    debug_total_update_cycles = 0U;
    debug_total_update_us = 0U;
    debug_update_count = 0U;
    debug_last_read_ok = 0U;
    debug_gyro_raw_x = 0;
    debug_gyro_raw_y = 0;
    debug_gyro_raw_z = 0;
    debug_accel_raw_x = 0;
    debug_accel_raw_y = 0;
    debug_accel_raw_z = 0;
    debug_raw_update_count = 0U;
    debug_pitch_deg = 0.0f;
    debug_roll_deg = 0.0f;
    debug_yaw_deg = 0.0f;
    debug_roll_feedback_deg = 0.0f;
    debug_roll_error_deg = 0.0f;
    debug_pid_output = 0.0f;
    debug_servo001_target = 1500;
}

uint32_t debug_timing_get_cycles(void)
{
    /* 当前项目不再使用DWT，统一改为毫秒级系统计数。 */
    return delay_get_ms();
}

uint32_t debug_timing_elapsed_cycles(uint32_t start, uint32_t end)
{
    /* 这里直接做差，当前使用场景下足以满足调试统计。 */
    return end - start;
}

uint32_t debug_timing_cycles_to_us(uint32_t cycles)
{
    /* 由于当前“cycles”实际是毫秒，所以这里乘1000换算成微秒显示。 */
    return cycles * 1000U;
}

void debug_timing_record_mpu_read(uint32_t cycles, uint32_t ok)
{
    /* ok=1表示本次姿态读取成功，ok=0表示失败。 */
    debug_mpu_read_cycles = cycles;
    debug_mpu_read_us = debug_timing_cycles_to_us(cycles);
    debug_last_read_ok = ok;
}

void debug_timing_record_oled_refresh(uint32_t cycles)
{
    debug_oled_refresh_cycles = cycles;
    debug_oled_refresh_us = debug_timing_cycles_to_us(cycles);
}

void debug_timing_record_total_update(uint32_t cycles)
{
    debug_total_update_cycles = cycles;
    debug_total_update_us = debug_timing_cycles_to_us(cycles);

    /* 每记录一次总耗时，就说明完成了一次有效控制周期统计。 */
    debug_update_count++;
}

void debug_record_mpu_raw(const short gyro[3], const short accel[3])
{
    if ((gyro == 0) || (accel == 0)) {
        return;
    }

    /* 保存一份原始值快照，主要用于观察预热期XYZ角速度是否回零。 */
    debug_gyro_raw_x = gyro[0];
    debug_gyro_raw_y = gyro[1];
    debug_gyro_raw_z = gyro[2];
    debug_accel_raw_x = accel[0];
    debug_accel_raw_y = accel[1];
    debug_accel_raw_z = accel[2];
    debug_raw_update_count++;
}

void debug_record_angles(float pitch, float roll, float yaw)
{
    /* 这里记录的是扣除零点后的相对姿态角。 */
    debug_pitch_deg = pitch;
    debug_roll_deg = roll;
    debug_yaw_deg = yaw;
}
