#ifndef __PCCOM_H
#define __PCCOM_H

#include "stm32f4xx_hal.h"   // 根据你的 MCU 系列调整
#include "dma.h"
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

// 可选：保留原有的文本打印函数（若不需要可注释）
//void PC_Communication(UART_HandleTypeDef* huart, const char* format, ...);
//void curve_Display(float a, float b, float c, float d);

// 新增：发送两个电机角度到 VOFA+ (JustFloat 协议)
void SendEightAnglesToVofa(float a1, float a2, float a3, float a4,
                           float a5, float a6, float a7, float a8);

#ifdef __cplusplus
}
#endif

#endif
