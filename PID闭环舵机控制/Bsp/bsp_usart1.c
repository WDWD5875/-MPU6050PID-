#include "bsp_usart1.h"

void bsp_usart1_init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;

    /* 打开GPIOA和USART1时钟，PA9作为总线舵机发送引脚。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* 这里只配置TX，不配置RX。
     * 当前硬件实际是一根线控制，但软件侧只做发送路径。 */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* 串口工作在最常见的8N1格式，模式仅开启发送。 */
    USART_StructInit(&usart);
    usart.USART_BaudRate = baudrate;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx;
    USART_Init(USART1, &usart);
    USART_Cmd(USART1, ENABLE);
}

void bsp_usart1_send_byte(uint8_t byte)
{
    /* 等待发送数据寄存器空，再写入下一个字节。 */
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
    }

    USART_SendData(USART1, byte);
}

void bsp_usart1_send_buffer(const uint8_t *buffer, uint16_t length)
{
    uint16_t i;

    /* 空指针或零长度都直接返回，避免无意义发送。 */
    if ((buffer == 0) || (length == 0U)) {
        return;
    }

    /* 逐字节发送，底层仍然复用send_byte中的TXE等待。 */
    for (i = 0U; i < length; i++) {
        bsp_usart1_send_byte(buffer[i]);
    }

    /* 最后等待整个帧完全发完，避免上层太快开始下一次控制。 */
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {
    }
}

void bsp_usart1_send_string(const char *string)
{
    if (string == 0) {
        return;
    }

    /* 逐个字符发送，直到遇到字符串结束符。 */
    while (*string != '\0') {
        bsp_usart1_send_byte((uint8_t)*string);
        string++;
    }

    /* 等待最后一个停止位发出。 */
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET) {
    }
}
