#include "stm32f10x.h"
#include "oled_ssd1306.h"
#include "mpu6050_dmp.h"
#include "mpu_port_i2c.h"
#include "debug_timing.h"
#include "delay.h"
#include "bus_servo.h"
#include "pid.h"
#include "bsp_tim2.h"

/* 001号舵机参数：
 * 该舵机当前用于Roll闭环控制，1500为机械中位。
 * MIN/MAX 为程序允许输出的限幅，避免控制量超出舵机运动范围。 */
#define SERVO001_CENTER             1500
#define SERVO001_MIN                500
#define SERVO001_MAX                2500
#define SERVO001_MOVE_TIME_MS       1U
#define SERVO001_SEND_THRESHOLD     2

/* 000号舵机参数：
 * 该舵机当前用于Yaw闭环控制，同样以1500作为安装后的初始中位。 */
#define SERVO000_CENTER             1500
#define SERVO000_MIN                500
#define SERVO000_MAX                2500
#define SERVO000_MOVE_TIME_MS       1U
#define SERVO000_SEND_THRESHOLD     2

/* 姿态目标与死区：
 * 当前目标都是回到0度，也就是恢复到上电稳定后的相对零姿态。
 * 死区用于滤掉零点附近的小抖动，避免舵机反复微小动作。 */
#define ROLL_TARGET_DEG             0.0f
#define ROLL_DEADBAND_DEG           1.0f
#define YAW_TARGET_DEG              0.0f
#define YAW_DEADBAND_DEG            1.0f

/* PID离散计算使用的周期，单位为秒。
 * 它决定积分项和微分项的计算尺度，调参时需要和实际控制节拍一起考虑。 */
#define PID_DT_S                    0.003f

/* Roll轴PID参数：
 * 输出量最终会直接叠加到001号舵机中心值1500附近。 */
#define ROLL_PID_KP                 13.5f
#define ROLL_PID_KI                 32.0f
#define ROLL_PID_KD                 0.01f
#define ROLL_PID_I_LIMIT            800.0f
#define ROLL_PID_OUT_LIMIT_POS      ((float)(SERVO001_MAX - SERVO001_CENTER))
#define ROLL_PID_OUT_LIMIT_NEG      ((float)(SERVO001_CENTER - SERVO001_MIN))

/* Yaw轴PID参数：
 * 输出量最终会直接叠加到000号舵机中心值1500附近。 */
#define YAW_PID_KP                  12.0f
#define YAW_PID_KI                  32.0f
#define YAW_PID_KD                  0.01f
#define YAW_PID_I_LIMIT             800.0f
#define YAW_PID_OUT_LIMIT_POS       ((float)(SERVO000_MAX - SERVO000_CENTER))
#define YAW_PID_OUT_LIMIT_NEG       ((float)(SERVO000_CENTER - SERVO000_MIN))

int main(void)
{
    mpu6050_angles_t angles;
    /* 预热阶段相关变量 */
    uint32_t raw_start_count;
    uint32_t warmup_count = 0U;

    /* 开机稳定后的姿态零点，用于把DMP输出转换成相对姿态 */
    float pitch_zero_offset = 0.0f;
    float roll_zero_offset = 0.0f;
    float yaw_zero_offset = 0.0f;

    /* 两个控制轴当前的反馈角度 */
    float roll_feedback_deg;
    float yaw_feedback_deg;

    /* 两个舵机最近一次发送值与本次待发送目标值 */
    int16_t servo000_last_sent = SERVO000_CENTER;
    int16_t servo000_target;
    int32_t servo000_target_raw;
    int16_t servo001_last_sent = SERVO001_CENTER;
    int16_t servo001_target;
    int32_t servo001_target_raw;

    /* 调试计时变量：记录单次循环的起止时刻 */
    uint32_t total_start;
    uint32_t read_start;
    uint32_t read_end;

    /* 两个轴各自维护一套独立PID结构体 */
    pid_t yaw_pid;
    pid_t roll_pid;

    /* 基础外设初始化顺序：
     * 1. 先初始化系统时钟和毫秒计时
     * 2. 再初始化调试记录、舵机串口、控制节拍
     * 3. 最后初始化显示和IMU接口 */
    SystemInit();
    delay_init();
    debug_timing_init();
    bus_servo_init(BUS_SERVO_BAUDRATE_DEFAULT);
    bsp_tim2_init(5U);
    oled_init();
    mpu6050_dmp_i2c_init();

    oled_show_string(1, 1, "MPU6050 DMP");
    oled_show_string(2, 1, "OLED:I2C1");
    oled_show_string(3, 1, "MPU :I2C2");
    oled_show_string(4, 1, "Init...");

    /* 先确认IMU在线，避免后续控制阶段一直读失败 */
    if (mpu6050_dmp_probe() == 0U) {
        oled_clear();
        oled_show_string(1, 1, "MPU6050 ERROR");
        oled_show_string(2, 1, "Check I2C2");
        oled_show_string(3, 1, "PB10/PB11");
        while (1) {
            mpu_delay_ms(200UL);
        }
    }

    if (mpu6050_dmp_init() == 0U) {
        oled_clear();
        oled_show_string(1, 1, "DMP INIT FAIL");
        oled_show_string(2, 1, "Keep MPU still");
        while (1) {
            mpu_delay_ms(200UL);
        }
    }

    oled_clear();
    oled_show_string(1, 1, "DMP WARMING");
    oled_show_string(2, 1, "Discard FIFO");
    oled_show_string(3, 1, "Wait GXYZ=0");
    oled_show_string(4, 1, "CNT:");

    /*
     * DMP预热阶段：
     * 1. 持续读FIFO，避免旧数据堆积
     * 2. 等待三轴角速度原始值收敛到0附近
     * 3. 预热期间不参与正式控制
     */
    raw_start_count = debug_raw_update_count;
    while (1) {
        warmup_count++;
        (void)mpu6050_dmp_read(&angles);
        oled_show_num(4, 5, warmup_count, 8U);

        if ((debug_raw_update_count != raw_start_count) &&
            (debug_gyro_raw_x == 0) &&
            (debug_gyro_raw_y == 0) &&
            (debug_gyro_raw_z == 0)) {
            break;
        }

        mpu_delay_ms(10UL);
    }

    /* 预热结束后再取一帧有效姿态，作为启动零点 */
    while (mpu6050_dmp_read(&angles) == 0U) {
        mpu_delay_ms(10UL);
    }
    pitch_zero_offset = angles.pitch;
    roll_zero_offset = angles.roll;
    yaw_zero_offset = angles.yaw;

    oled_clear();
    oled_show_string(1, 1, "MPU6050 READY");
    oled_show_string(2, 1, "ROLL+YAW PID");
    oled_show_string(3, 1, "S001+S000");
    oled_show_string(4, 1, "OLED LOOP OFF");

    /* 俯仰轴PID参数初始化，参数全部来自本文件顶部宏定义 */
    pid_init(&roll_pid);
    pid_set_params(&roll_pid,
                   ROLL_PID_KP,
                   ROLL_PID_KI,
                   ROLL_PID_KD,
                   PID_DT_S,
                   ROLL_PID_I_LIMIT,
                   ROLL_PID_OUT_LIMIT_NEG,
                   ROLL_PID_OUT_LIMIT_POS);

    /* 偏航轴PID参数初始化，单独维护一套参数，便于独立调试 */
    pid_init(&yaw_pid);
    pid_set_params(&yaw_pid,
                   YAW_PID_KP,
                   YAW_PID_KI,
                   YAW_PID_KD,
                   PID_DT_S,
                   YAW_PID_I_LIMIT,
                   YAW_PID_OUT_LIMIT_NEG,
                   YAW_PID_OUT_LIMIT_POS);

    /* 上电先把两个舵机拉回中心位，避免直接从未知位置开始闭环 */
    bus_servo_move(BUS_SERVO_ID_000, (uint16_t)SERVO000_CENTER, 100U);
    bus_servo_move(BUS_SERVO_ID_001, (uint16_t)SERVO001_CENTER, 100U);

    while (1) {
        /* 主循环不再靠延时控制周期，而是等待TIM2给出5ms节拍 */
        while (bsp_tim2_get_update_flag() == 0U) {
        }
        bsp_tim2_clear_update_flag();

        /* total_start/read_start/read_end 用于粗略观察每个控制周期中的
         * 读取耗时和总耗时，方便后续继续排查“读姿态变慢”这类问题。 */
        total_start = debug_timing_get_cycles();
        read_start = total_start;

        if (mpu6050_dmp_read(&angles) != 0U) {
            read_end = debug_timing_get_cycles();
            debug_timing_record_mpu_read(debug_timing_elapsed_cycles(read_start, read_end), 1U);

            /* 扣除零点后，得到当前相对姿态角 */
            angles.pitch -= pitch_zero_offset;
            angles.roll -= roll_zero_offset;
            angles.yaw -= yaw_zero_offset;
            debug_record_angles(angles.pitch, angles.roll, angles.yaw);

            /* 当前控制策略：
             * 001号舵机使用 Roll 作为反馈量；
             * 000号舵机使用 Yaw 作为反馈量。 */
            roll_feedback_deg = angles.roll;
            yaw_feedback_deg = angles.yaw;

            /*
             * 反馈死区：
             * 小范围抖动不参与控制，降低舵机在零点附近的细碎动作。
             */
            if ((roll_feedback_deg < ROLL_DEADBAND_DEG) && (roll_feedback_deg > -ROLL_DEADBAND_DEG)) {
                roll_feedback_deg = 0.0f;
            }
            if ((yaw_feedback_deg < YAW_DEADBAND_DEG) && (yaw_feedback_deg > -YAW_DEADBAND_DEG)) {
                yaw_feedback_deg = 0.0f;
            }
            debug_roll_feedback_deg = roll_feedback_deg;

            /* 俯仰轴PID输出，输出量直接映射到舵机中心值附近的位置补偿 */
            debug_roll_error_deg = ROLL_TARGET_DEG - roll_feedback_deg;
            debug_pid_output = pid_calc(&roll_pid, ROLL_TARGET_DEG, roll_feedback_deg);
            servo001_target_raw = (int32_t)((float)SERVO001_CENTER + debug_pid_output);
            if (servo001_target_raw < (int32_t)SERVO001_MIN) {
                servo001_target_raw = SERVO001_MIN;
            } else if (servo001_target_raw > (int32_t)SERVO001_MAX) {
                servo001_target_raw = SERVO001_MAX;
            }
            servo001_target = (int16_t)servo001_target_raw;
            debug_servo001_target = servo001_target;

            /* 偏航轴PID输出，同样把控制量叠加到舵机中心值上 */
            servo000_target_raw = (int32_t)((float)SERVO000_CENTER + pid_calc(&yaw_pid, YAW_TARGET_DEG, yaw_feedback_deg));
            if (servo000_target_raw < (int32_t)SERVO000_MIN) {
                servo000_target_raw = SERVO000_MIN;
            } else if (servo000_target_raw > (int32_t)SERVO000_MAX) {
                servo000_target_raw = SERVO000_MAX;
            }
            servo000_target = (int16_t)servo000_target_raw;

            /*
             * 发送阈值：
             * 只有新目标和上次发送值差异超过阈值时才发串口命令，
             * 避免高频重复发送几乎相同的位置值。
             */
            if (((servo000_target - servo000_last_sent) >= SERVO000_SEND_THRESHOLD) ||
                ((servo000_last_sent - servo000_target) >= SERVO000_SEND_THRESHOLD)) {
                bus_servo_move(BUS_SERVO_ID_000, (uint16_t)servo000_target, SERVO000_MOVE_TIME_MS);
                servo000_last_sent = servo000_target;
            }

            if (((servo001_target - servo001_last_sent) >= SERVO001_SEND_THRESHOLD) ||
                ((servo001_last_sent - servo001_target) >= SERVO001_SEND_THRESHOLD)) {
                bus_servo_move(BUS_SERVO_ID_001, (uint16_t)servo001_target, SERVO001_MOVE_TIME_MS);
                servo001_last_sent = servo001_target;
            }

            /* 当前版本关闭主循环OLED刷新，因此这里记录为0 */
            debug_timing_record_oled_refresh(0U);
            debug_timing_record_total_update(debug_timing_elapsed_cycles(total_start, read_end));
        } else {
            /* 读取失败时只记录耗时和失败标志，不更新控制量 */
            read_end = debug_timing_get_cycles();
            debug_timing_record_mpu_read(debug_timing_elapsed_cycles(read_start, read_end), 0U);
        }
    }
}
