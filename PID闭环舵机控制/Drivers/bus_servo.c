#include "bus_servo.h"

#include "bsp_usart1.h"

/* 对数值做上限保护，防止写入协议字段时超过预期位数。 */
static uint16_t bus_servo_limit_u16(uint16_t value, uint16_t max_value)
{
    return (value > max_value) ? max_value : value;
}

/* 把0~999范围内的数值转换成3位ASCII数字。
 * 用于舵机ID字段，例如000、001。 */
static void bus_servo_write_3d(char *buf, uint16_t value)
{
    value %= 1000U;

    buf[0] = (char)('0' + ((value / 100U) % 10U));
    buf[1] = (char)('0' + ((value / 10U) % 10U));
    buf[2] = (char)('0' + (value % 10U));
}

/* 把数值转换成4位ASCII数字。
 * 用于位置P字段和时间T字段。 */
static void bus_servo_write_4d(char *buf, uint16_t value)
{
    value = bus_servo_limit_u16(value, 9999U);

    buf[0] = (char)('0' + ((value / 1000U) % 10U));
    buf[1] = (char)('0' + ((value / 100U) % 10U));
    buf[2] = (char)('0' + ((value / 10U) % 10U));
    buf[3] = (char)('0' + (value % 10U));
}

void bus_servo_init(uint32_t baudrate)
{
    /* 总线舵机协议当前直接复用USART1发送驱动。 */
    bsp_usart1_init(baudrate);
}

void bus_servo_move(uint8_t id, uint16_t position, uint16_t time_ms)
{
    char frame[16];

    /* 单舵机协议格式：
     * # + 3位ID + P + 4位位置 + T + 4位时间 + !
     * 例如：#001P1800T0010! */
    frame[0] = '#';
    bus_servo_write_3d(&frame[1], id);
    frame[4] = 'P';
    bus_servo_write_4d(&frame[5], position);
    frame[9] = 'T';
    bus_servo_write_4d(&frame[10], time_ms);
    frame[14] = '!';
    frame[15] = '\0';

    bsp_usart1_send_string(frame);
}

void bus_servo_move_pair(uint16_t position_000, uint16_t position_001, uint16_t time_ms)
{
    char frame[36];

    /* 双舵机组合帧前半段为分组头，后面依次拼接两个单舵机命令。 */
    frame[0] = '{';
    frame[1] = 'G';
    frame[2] = '0';
    frame[3] = '0';
    frame[4] = '0';
    frame[5] = '0';

    frame[6] = '#';
    bus_servo_write_3d(&frame[7], BUS_SERVO_ID_000);
    frame[10] = 'P';
    bus_servo_write_4d(&frame[11], position_000);
    frame[15] = 'T';
    bus_servo_write_4d(&frame[16], time_ms);
    frame[20] = '!';

    frame[21] = '#';
    bus_servo_write_3d(&frame[22], BUS_SERVO_ID_001);
    frame[25] = 'P';
    bus_servo_write_4d(&frame[26], position_001);
    frame[30] = 'T';
    bus_servo_write_4d(&frame[31], time_ms);
    frame[35] = '!';

    /* 组合帧主体先一次性发出，最后再补右花括号结束。 */
    bsp_usart1_send_buffer((const uint8_t *)frame, sizeof(frame));
    bsp_usart1_send_byte((uint8_t)'}');
}
