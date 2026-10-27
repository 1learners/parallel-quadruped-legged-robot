#include "pc_communication.h"

// 声明你使用的串口句柄（例如 USART4，请根据实际修改）
extern UART_HandleTypeDef huart4;

static uint8_t vofa_buf[36];

// 原有的文本发送函数（保留）
//void PC_Communication(UART_HandleTypeDef* huart, const char* format, ...)
//{
//    static char buffer[256];
//    va_list args;
//    va_start(args, format);
//    vsnprintf(buffer, sizeof(buffer), format, args);
//    va_end(args);
//    HAL_UART_Transmit_DMA(huart, (uint8_t*)buffer, strlen(buffer));
//}

//void curve_Display(float a, float b, float c, float d)
//{
//    PC_Communication(&huart1, "d: %.2f, %.2f, %.2f, %.2f\r\n", a, b, c, d);
//}

// 新增：发送八个电机角度到 VOFA+ (JustFloat 协议)
/**
  * @brief  向 VOFA+ 发送8个浮点数（JustFloat协议）
  */
void SendEightAnglesToVofa(float a1, float a2, float a3, float a4,
                           float a5, float a6, float a7, float a8)
{
    float data[8] = { a1, a2, a3, a4, a5, a6, a7, a8 };
    static const uint8_t tail[4] = { 0x00, 0x00, 0x80, 0x7F };

    memcpy(vofa_buf, data, 32);
    memcpy(vofa_buf + 32, tail, 4);
    HAL_UART_Transmit_DMA(&huart4, vofa_buf, 36);
}
