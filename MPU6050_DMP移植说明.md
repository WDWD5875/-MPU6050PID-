# MPU6050 DMP 姿态显示说明

本文档说明当前工程中 MPU6050、DMP、OLED 显示、PID 算法、定时器节拍和总线舵机控制相关代码的结构、运行原理、使用方式，以及后续扩展时需要注意的地方。

当前工程目标：

- 使用 STM32F103C8T6。
- OLED 使用硬件 I2C1。
- MPU6050 使用硬件 I2C2。
- 使用 MPU6050 内部 DMP 输出四元数。
- 在 STM32 中把四元数换算为 `Pitch / Roll / Yaw`。
- OLED 用于初始化阶段和预热阶段的状态提示。
- 主循环使用 TIM2 轮询节拍驱动姿态读取和双舵机控制。
- 使用 PID 算法分别控制 `Roll` 对应的 `001` 号舵机和 `Yaw` 对应的 `000` 号舵机。
- 调试变量用于观察当前姿态角、原始陀螺仪值和控制状态。

## 1. 硬件连接

OLED：

```text
I2C: I2C1
SCL: PB8
SDA: PB9
OLED 8bit 地址: 0x78
OLED 7bit 地址: 0x3C
```

MPU6050：

```text
I2C: I2C2
SCL: PB10
SDA: PB11
MPU6050 7bit 地址: 0x68
AD0: 接低电平
I2C 频率: 100 kHz
```

MPU6050 I2C 频率定义在：

```text
Drivers/MPU6050/mpu_port_i2c.h
```

当前设置为：

```c
#define MPU_I2C_CLOCK_HZ 100000U
```

100 kHz 比 400 kHz 更保守，适合当前测试阶段和普通模块接线。

## 2. 文件结构

### 2.1 主程序

```text
User/main.c
```

主程序负责：

- 初始化系统、延时、调试计时和 USART1 总线舵机通信。
- 初始化 TIM2 轮询节拍。
- 初始化 OLED 和 MPU6050。
- 检测 MPU6050 并初始化 DMP。
- 等待 DMP 启动稳定。
- 记录 `Pitch / Roll / Yaw` 零点。
- 初始化 `Roll` 和 `Yaw` 两套 PID 控制器。
- 在主循环中等待 TIM2 节拍，读取姿态并控制两个舵机。

### 2.2 OLED 驱动

```text
Drivers/oled_port_i2c.c
Drivers/oled_port_i2c.h
Drivers/oled_ssd1306.c
Drivers/oled_ssd1306.h
Drivers/oled_font.h
```

OLED 驱动使用硬件 I2C1。应用层主要使用：

```c
oled_init();
oled_clear();
oled_show_string(line, column, string);
oled_show_num(line, column, number, length);
```

当前 OLED 是阻塞式刷新，每写一个字符都会通过 I2C1 发送字模数据。

### 2.3 MPU6050 I2C2 端口层

```text
Drivers/MPU6050/mpu_port_i2c.c
Drivers/MPU6050/mpu_port_i2c.h
```

该层负责 MPU6050 的硬件 I2C2 通信。

主要接口：

```c
void mpu_port_i2c_init(void);
int i2cWrite(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *data);
int i2cRead(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf);
void mpu_delay_ms(unsigned long ms);
void mpu_get_ms(unsigned long *time);
```

说明：

- `i2cWrite()` 和 `i2cRead()` 供 DMP 库调用。
- `addr` 使用 7bit 地址，例如 MPU6050 是 `0x68`。
- 该文件只负责 I2C 字节读写，不解析 FIFO，也不计算角度。
- 所有 I2C 等待都带超时，避免一直卡死在硬件状态等待中。

### 2.4 DMP 官方库文件

```text
Drivers/MPU6050/DMP/inv_mpu.c
Drivers/MPU6050/DMP/inv_mpu.h
Drivers/MPU6050/DMP/inv_mpu_dmp_motion_driver.c
Drivers/MPU6050/DMP/inv_mpu_dmp_motion_driver.h
Drivers/MPU6050/DMP/dmpKey.h
Drivers/MPU6050/DMP/dmpmap.h
```

这些文件负责：

- 初始化 MPU6050。
- 加载 DMP 固件。
- 配置 DMP 输出。
- 从 FIFO 中读取 DMP 数据包。
- 解析 FIFO 中的 `gyro / accel / quat`。

应用代码一般不直接调用这些文件里的底层函数，而是通过 `mpu6050_dmp.c` 中的封装接口访问。

### 2.5 MPU6050 DMP 应用封装

```text
Drivers/MPU6050/mpu6050_dmp.c
Drivers/MPU6050/mpu6050_dmp.h
```

该层给主程序提供简洁接口：

```c
void mpu6050_dmp_i2c_init(void);
uint8_t mpu6050_dmp_probe(void);
uint8_t mpu6050_dmp_init(void);
uint8_t mpu6050_dmp_read(mpu6050_angles_t *angles);
```

姿态结构：

```c
typedef struct {
    float pitch;
    float roll;
    float yaw;
} mpu6050_angles_t;
```

`mpu6050_dmp_read()` 的内部流程：

```text
dmp_read_fifo()
    读取 FIFO packet
    解析 gyro / accel / quat
    输出四元数 quat[4]

STM32 端：
    quat[4] -> Pitch / Roll / Yaw
```

注意：

- MPU6050 是 6 轴 IMU，没有磁力计。
- `Pitch / Roll` 可由重力方向长期修正。
- `Yaw` 没有绝对航向参考，只适合做相对偏航角。

### 2.6 Debug 调试模块

```text
Debug/debug_timing.c
Debug/debug_timing.h
```

该模块负责：

- 初始化调试变量。
- 记录姿态读取耗时。
- 记录 OLED 刷新耗时。
- 记录一次完整更新耗时。
- 暴露 gyro / accel 调试变量。
- 暴露当前相对姿态角和控制相关调试变量。

可在调试器中观察：

```c
debug_mpu_read_cycles
debug_mpu_read_us
debug_oled_refresh_cycles
debug_oled_refresh_us
debug_total_update_cycles
debug_total_update_us
debug_update_count
debug_last_read_ok

debug_gyro_raw_x
debug_gyro_raw_y
debug_gyro_raw_z
debug_accel_raw_x
debug_accel_raw_y
debug_accel_raw_z
debug_raw_update_count
debug_pitch_deg
debug_roll_deg
debug_yaw_deg
debug_roll_feedback_deg
debug_roll_error_deg
debug_pid_output
debug_servo001_target
```

其中 `debug_gyro_raw_x / debug_gyro_raw_y / debug_gyro_raw_z` 用于观察三轴角速度在启动阶段的收敛情况。

### 2.7 PID 算法模块

```text
Algorithm/pid.c
Algorithm/pid.h
```

该模块负责：

- 定义 `pid_t` 结构体。
- 初始化 PID 控制器内部状态。
- 写入 PID 参数和限幅配置。
- 根据目标值与反馈值计算一次离散 PID 输出。

`pid_t` 结构体中包含：

- `kp / ki / kd`：控制参数。
- `dt_s`：控制周期，单位秒。
- `target / feedback / error`：本次控制输入与误差。
- `prev_error`：上一次误差，用于微分项。
- `integral`：积分累计值。
- `output`：本次控制输出。
- `integral_limit`：积分限幅。
- `output_limit_pos / output_limit_neg`：输出限幅。

### 2.8 TIM2 节拍模块

```text
Bsp/bsp_tim2.c
Bsp/bsp_tim2.h
```

该模块负责：

- 初始化 TIM2 自动重装载定时器。
- 生成固定周期的更新事件标志位。
- 提供主循环轮询的节拍接口。

当前控制节拍使用：

```c
bsp_tim2_init(5U);
```

表示每 `5 ms` 触发一次主循环控制时刻。

### 2.9 USART1 与总线舵机模块

```text
Bsp/bsp_usart1.c
Bsp/bsp_usart1.h
Drivers/bus_servo.c
Drivers/bus_servo.h
```

该部分负责：

- 把 `USART1` 配置为仅发送模式。
- 使用 `PA9` 输出总线舵机协议数据。
- 将舵机位置和时间参数组装成 ASCII 指令帧。
- 给上层提供单舵机控制和双舵机组合控制接口。

当前单舵机命令格式示例：

```text
#001P1800T0010!
```

含义为：

- `001`：舵机编号。
- `P1800`：目标位置为 `1800`。
- `T0010`：运动时间为 `10 ms`。
- `!`：命令结束符。

当前双舵机组合接口 `bus_servo_move_pair()` 也已保留，后续如果你想做两个轴尽量同步的动作，可以直接复用。

### 2.10 调试变量模块

除了姿态和耗时统计，当前调试模块还承担两个作用：

- 暴露 `Pitch / Roll / Yaw` 相对姿态角，方便在 Watch 中直接看角度。
- 暴露 `debug_roll_feedback_deg / debug_roll_error_deg / debug_pid_output / debug_servo001_target`，方便单独观察 001 轴当前闭环状态。

如果后续你也想把 `000` 轴的误差、输出、目标位置也做成 Watch 变量，可以按相同方式继续往 `debug_timing` 中扩展。

## 3. 当前运行流程

当前 `main.c` 的整体流程：

```text
SystemInit()
delay_init()
debug_timing_init()
bus_servo_init()
bsp_tim2_init()
oled_init()
mpu6050_dmp_i2c_init()
mpu6050_dmp_probe()
mpu6050_dmp_init()
DMP WARMING
记录 P/R/Y 零点
初始化 Roll PID
初始化 Yaw PID
进入 5ms 控制循环
```

## 4. DMP WARMING 逻辑

DMP 刚启动时，三轴陀螺仪都可能有短时间零漂。实际观察中，`debug_gyro_raw_x / debug_gyro_raw_y / debug_gyro_raw_z` 在上电初期可能先有非零值，过一段时间后逐步收敛到 `0`。

如果这段时间直接进入正式控制，DMP 会把启动阶段的陀螺仪零漂带入姿态解算，尤其会反映在偏航角积分上，导致稳定后仍有一定偏移。

当前代码在 DMP 初始化完成后进入预热阶段：

```c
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
```

预热阶段作用：

- 持续读取 DMP FIFO。
- 丢弃这段时间读出的姿态结果。
- OLED 第 4 行显示等待循环次数。
- 直到 `debug_gyro_raw_x / debug_gyro_raw_y / debug_gyro_raw_z` 都为 `0` 后才进入正式显示。

## 5. P/R/Y 零点处理

预热结束后，程序再读取一帧有效姿态，把此时的角度作为相对零点：

```c
pitch_zero_offset = angles.pitch;
roll_zero_offset = angles.roll;
yaw_zero_offset = angles.yaw;
```

后续每次显示前都扣除零点：

```c
angles.pitch -= pitch_zero_offset;
angles.roll  -= roll_zero_offset;
angles.yaw   -= yaw_zero_offset;
```

因此 OLED 显示的是相对启动稳定后的姿态变化。

这对后续舵机控制也更合适，因为控制量通常应基于“相对初始姿态”的变化，而不是 DMP 内部的上电绝对值。

## 6. 当前双轴控制循环

当前正常运行阶段逻辑：

```text
等待 TIM2 5ms 更新标志
清除 TIM2 更新标志
记录 total_start
调用 mpu6050_dmp_read()
记录姿态读取耗时
扣除 P/R/Y 零点
Roll 死区处理
Yaw 死区处理
Roll PID -> 001舵机目标值
Yaw PID  -> 000舵机目标值
目标值限幅
超过发送阈值时发送总线舵机命令
记录总耗时
重复
```

补充说明：

- `001` 号舵机当前使用 `Roll` 作为反馈量。
- `000` 号舵机当前使用 `Yaw` 作为反馈量。
- 两个舵机都以 `1500` 作为程序中的中心值。
- 舵机位置上下限、发送阈值、PID 参数都集中写在 `User/main.c` 顶部宏定义区域，后续调试时优先改这里。

该流程是裸机轮询式控制循环，优点是结构清晰、节拍固定、调试方便；缺点是主循环被控制节拍严格约束，不适合同时塞入大量阻塞任务。

## 8. 代码规范

当前代码规范建议：

- OLED 和 MPU6050 驱动分离。
- OLED 固定使用 I2C1。
- MPU6050 固定使用 I2C2。
- 舵机通信和定时器节拍放在 `Bsp` 目录。
- PID 算法统一放在 `Algorithm` 目录。
- 应用层通过 `mpu6050_dmp_*` 接口读取姿态。
- 主程序只组织流程，不直接展开复杂 PID 公式。
- 调试变量统一放在 `Debug` 目录相关文件中。
- 新增文件尽量使用清晰的英文标识符。
- 注释说明应围绕当前工程和当前代码职责，优先说明“为什么这样做”和“变量的控制意义”。
- 高频控制逻辑中避免直接调用阻塞时间长的 OLED 刷新函数。

## 9. 后续扩展总线舵机建议

当前版本已经加入总线舵机控制，但后续如果继续扩展功能，仍建议把控制、显示、通信分层组织。

推荐任务节奏：

```text
姿态读取任务: 5 ms 或 10 ms
舵机控制任务: 5 ms 或 10 ms
OLED 显示任务: 100 ms 或 200 ms
调试输出任务: 低频，可选
```

