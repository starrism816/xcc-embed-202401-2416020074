#ifndef __DHT11_H
#define __DHT11_H

#include "stm32f4xx_hal.h"

typedef struct {
    uint8_t  status;      /* 0=正常 1=超时/脉冲不足 2=脉宽越界 3=校验不符 */
    uint8_t  raw[5];      /* 湿度整数/小数 温度整数 符号+温度小数 校验 */
    uint32_t successes;
    uint32_t failures;
    uint8_t  valid;       /* 至少成功过一次 */
} DHT11_HandleTypeDef;

extern DHT11_HandleTypeDef dht11;

void DHT11_Init(void);
void DHT11_Task(void);
void DHT11_EdgeIRQ(void);   /* 在 EXTI15_10 回调中调用 */

#endif
