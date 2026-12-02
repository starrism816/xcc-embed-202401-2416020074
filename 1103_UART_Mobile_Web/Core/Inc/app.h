#ifndef __APP_H
#define __APP_H

#include "stm32f4xx_hal.h"

void App_Task(void);
void App_RxStart(UART_HandleTypeDef *huart);
void App_SendEnv(void);            /* 用 dht11.raw + 软件时钟组装并发送 ENV（含序号） */
void App_SendErr(uint8_t code);
void App_SendTimeResult(uint8_t ok);
void App_SendProbeAck(void);       /* 0xFF 探测应答 ACK,INVALID */

extern volatile uint32_t uart_bytes, uart_frames, uart_errors, uart_overflows;
extern volatile uint8_t g_hour, g_min, g_sec;
extern volatile uint8_t g_year, g_month, g_day, g_week;
extern volatile uint8_t key_flag[3];

#endif
