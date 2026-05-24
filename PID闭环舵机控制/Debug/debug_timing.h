#ifndef DEBUG_TIMING_H
#define DEBUG_TIMING_H

#include <stdint.h>

extern volatile uint32_t debug_mpu_read_cycles;
extern volatile uint32_t debug_mpu_read_us;
extern volatile uint32_t debug_oled_refresh_cycles;
extern volatile uint32_t debug_oled_refresh_us;
extern volatile uint32_t debug_total_update_cycles;
extern volatile uint32_t debug_total_update_us;
extern volatile uint32_t debug_update_count;
extern volatile uint32_t debug_last_read_ok;
extern volatile int16_t debug_gyro_raw_x;
extern volatile int16_t debug_gyro_raw_y;
extern volatile int16_t debug_gyro_raw_z;
extern volatile int16_t debug_accel_raw_x;
extern volatile int16_t debug_accel_raw_y;
extern volatile int16_t debug_accel_raw_z;
extern volatile uint32_t debug_raw_update_count;
extern volatile float debug_pitch_deg;
extern volatile float debug_roll_deg;
extern volatile float debug_yaw_deg;
extern volatile float debug_roll_feedback_deg;
extern volatile float debug_roll_error_deg;
extern volatile float debug_pid_output;
extern volatile int16_t debug_servo001_target;

/* 初始化全部调试变量，避免调试器里看到随机值。 */
void debug_timing_init(void);

/* 读取当前毫秒计数。
 * 虽然名字保留cycles，但当前实现实际返回毫秒tick。 */
uint32_t debug_timing_get_cycles(void);

/* 计算两个时间戳之间的差值。 */
uint32_t debug_timing_elapsed_cycles(uint32_t start, uint32_t end);

/* 把当前的毫秒tick差值换算成微秒显示值，便于观察数量级。 */
uint32_t debug_timing_cycles_to_us(uint32_t cycles);

/* 记录一次MPU读取耗时和读取是否成功。 */
void debug_timing_record_mpu_read(uint32_t cycles, uint32_t ok);

/* 记录一次OLED刷新耗时。当前主循环关闭OLED刷新时通常记0。 */
void debug_timing_record_oled_refresh(uint32_t cycles);

/* 记录一次完整控制循环耗时。 */
void debug_timing_record_total_update(uint32_t cycles);

/* 保存原始陀螺仪/加速度计数据，便于观察预热阶段是否收敛。 */
void debug_record_mpu_raw(const short gyro[3], const short accel[3]);

/* 保存当前姿态角，方便在Watch窗口直接看Pitch/Roll/Yaw。 */
void debug_record_angles(float pitch, float roll, float yaw);

#endif
