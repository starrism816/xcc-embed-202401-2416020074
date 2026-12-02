/*==============================================================================
 * DHT11 驱动 V2 —— PC13 单总线，阻塞式读取 + DWT 精确 us 计时
 * ---------------------------------------------------------------------------
 * 【为什么换成阻塞式】
 * V1 用双边沿中断 + DWT 测脉宽，释放总线瞬间的伪上升沿会被误记成一个脉冲，
 * 导致 40 位数据整体错位、校验必失败 -> 一直是 DHT ERR。
 * V2 用标准阻塞时序：拉低 18ms -> 释放 -> 等响应 -> 逐位读，稳定可靠。
 * 中断本身很快（串口/定时器），不影响主循环；DWT 是硬件计数器，中断期间
 * 仍在计数，所以 us 延时不会被中断打乱。
 *
 * 屏幕会显示 "DHT11 V2"，下载后若看到 V2 即证明新程序已生效。
 * status 码：0=正常 1=无响应 2=响应高超时 3=数据起点超时
 *            4=数据位变高超时 5=数据位变低超时 6=校验失败
 *============================================================================*/
#include "dht11.h"
#include "main.h"
#include <string.h>

DHT11_HandleTypeDef dht11;

/* ---- DWT 周期计数器（Cortex-M4，168MHz -> 1us = 168 周期） ---- */
#define DWT_CYCCNT   (*(volatile uint32_t *)0xE0001004u)
#define DEMCR        (*(volatile uint32_t *)0xE000EDFCu)
#define DWT_CTRL     (*(volatile uint32_t *)0xE0001000u)
#define CYCLES_PER_US (168u)

static void DWT_Init(void)
{
    DEMCR |= (1u << 24);        /* DEMCR.TRCENA=1 */
    DWT_CYCCNT = 0u;
    DWT_CTRL |= 1u;             /* CYCCNTENA=1 */
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT_CYCCNT;
    uint32_t cycles = us * CYCLES_PER_US;
    while ((uint32_t)(DWT_CYCCNT - start) < cycles) { }
}

/* 等引脚变成 level，最多 timeout_us；返回 1=成功 0=超时 */
static uint8_t wait_level(uint8_t level, uint32_t timeout_us)
{
    uint32_t start = DWT_CYCCNT;
    uint32_t limit = timeout_us * CYCLES_PER_US;
    while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) != level) {
        if ((uint32_t)(DWT_CYCCNT - start) > limit) return 0u;
    }
    return 1u;
}

/* PC13：推挽输出低 / 释放为输入（外部 4.7k 上拉拉高） */
static void dq_output_low(void)
{
    GPIO_InitTypeDef g;
    g.Pin   = GPIO_PIN_13;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOC, &g);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
}
static void dq_release(void)
{
    GPIO_InitTypeDef g;
    g.Pin   = GPIO_PIN_13;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_NOPULL;      /* 由外部上拉电阻拉高 */
    HAL_GPIO_Init(GPIOC, &g);
}

static volatile uint32_t last_read_ms = 0u;

void DHT11_Init(void)
{
    memset(&dht11, 0, sizeof(dht11));
    dht11.status = 1u;
    DWT_Init();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    dq_release();
    last_read_ms = HAL_GetTick();   /* 上电后先等 2.1s 再读 */
}

/* 保留接口：V2 不用中断，函数留空即可（app.c 的回调仍会调用它） */
void DHT11_EdgeIRQ(void)
{
    /* no-op */
}

/* 单次完整读取：0=成功，>0=失败阶段码 */
static uint8_t dht11_read_once(void)
{
    uint8_t bytes[5] = {0u, 0u, 0u, 0u, 0u};
    uint8_t i;

    /* 1) 主机拉低 >=18ms */
    dq_output_low();
    HAL_Delay(20u);

    /* 2) 释放，等 20~40us 让从机接管 */
    dq_release();
    delay_us(30u);

    /* 3) 等从机响应：低 80us -> 高 80us -> 数据起始低 50us */
    if (!wait_level(GPIO_PIN_RESET, 120u)) return 1u;  /* 无响应低 */
    if (!wait_level(GPIO_PIN_SET,   120u)) return 2u;  /* 无响应高 */
    if (!wait_level(GPIO_PIN_RESET, 120u)) return 3u;  /* 无数据起始低 */

    /* 4) 逐位读 40 位：每位 = 50us 低 + (26~28us=0 / 70us=1) 高 */
    for (i = 0u; i < 40u; i++) {
        if (!wait_level(GPIO_PIN_SET, 120u)) return 4u;   /* 等数据位高 */
        delay_us(40u);                                    /* 40us 处采样 */
        if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET) {
            bytes[i / 8u] |= (uint8_t)(1u << (7u - (i % 8u)));
        }
        if (i < 40u) {
            if (!wait_level(GPIO_PIN_RESET, 120u)) return 5u; /* 等回落 */
        }
    }

    /* 5) 校验和 */
    if ((uint8_t)(bytes[0] + bytes[1] + bytes[2] + bytes[3]) != bytes[4]) {
        return 6u;
    }

    memcpy(dht11.raw, bytes, 5u);
    return 0u;
}

/* 主循环调用：每 2.1s 采一次（阻塞约 5ms，不影响串口中断接收） */
void DHT11_Task(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t r;

    if ((uint32_t)(now - last_read_ms) < 2100u) return;
    last_read_ms = now;

    r = dht11_read_once();
    if (r == 0u) {
        dht11.status = 0u;
        dht11.successes++;
        dht11.valid = 1u;
    } else {
        dht11.status = r;
        dht11.failures++;
    }
}
