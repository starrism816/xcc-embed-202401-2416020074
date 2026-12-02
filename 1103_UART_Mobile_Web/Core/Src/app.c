/*==============================================================================
 * app.c —— 协议层（时序图版）
 *   串口回调只存字节+续订；主循环 App_Task 组包/校验/校时；
 *   采集成功后 App_SendEnv 上报；0xFF 探测回 ACK,INVALID。
 *============================================================================*/
#include "app.h"
#include "main.h"
#include "usart.h"
#include "tim.h"
#include "dht11.h"
#include <string.h>
#include <stdio.h>

#define RX_Q_SIZE 128u
static volatile uint8_t  rx_q[RX_Q_SIZE];
static volatile uint16_t rx_w = 0u, rx_r = 0u;
static          uint8_t  rx_byte;

volatile uint32_t uart_bytes = 0u, uart_frames = 0u;
volatile uint32_t uart_errors = 0u, uart_overflows = 0u;

volatile uint8_t g_hour = 0u, g_min = 0u, g_sec = 0u;
volatile uint8_t g_year = 26u, g_month = 12u, g_day = 1u, g_week = 2u;

static uint8_t pkt[7];
static uint8_t pkt_pos = 0u;
static uint16_t env_seq = 0u;

volatile uint8_t key_flag[3] = {0u, 0u, 0u};

/*---------------- 串口回调 ----------------*/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uint16_t next = (uint16_t)((rx_w + 1u) % RX_Q_SIZE);
        if (next == rx_r) uart_overflows++;
        else { rx_q[rx_w] = rx_byte; rx_w = next; uart_bytes++; }
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);   /* 必须续订 */
    }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uart_errors++;
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}
void App_RxStart(UART_HandleTypeDef *huart)
{
    HAL_UART_Receive_IT(huart, &rx_byte, 1);
}

/*---------------- TIM6/TIM7 回调 ----------------*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        g_sec++;
        if (g_sec >= 60u) { g_sec = 0u; g_min++; }
        if (g_min >= 60u) { g_min = 0u; g_hour++; }
        if (g_hour >= 24u) g_hour = 0u;
    } else if (htim->Instance == TIM7) {
        Seg_Scan_OneDigit();      /* 定义在 main.c（上个数码管实验函数） */
    }
}

/*---------------- GPIO 回调 ----------------*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_13) DHT11_EdgeIRQ();
    else if (GPIO_Pin == GPIO_PIN_0) key_flag[0] = 1u;
    else if (GPIO_Pin == GPIO_PIN_1) key_flag[1] = 1u;
    else if (GPIO_Pin == GPIO_PIN_2) key_flag[2] = 1u;
}

/*---------------- 文本发送 ----------------*/
static void send_text(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 50);
}

void App_SendEnv(void)
{
    char buf[96];
    uint8_t rh_i = dht11.raw[0], rh_d = dht11.raw[1];
    uint8_t t_i  = dht11.raw[2];
    uint8_t sign = (uint8_t)((dht11.raw[3] & 0x80u) ? 1u : 0u);
    uint8_t t_d  = (uint8_t)(dht11.raw[3] & 0x7Fu);
    int n = snprintf(buf, sizeof(buf),
        "ENV,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\r\n",
        (unsigned)env_seq++,
        (unsigned)g_year, (unsigned)g_month, (unsigned)g_day, (unsigned)g_week,
        (unsigned)g_hour, (unsigned)g_min, (unsigned)g_sec,
        (unsigned)rh_i, (unsigned)rh_d, (unsigned)sign, (unsigned)t_i,
        (unsigned)t_d, (unsigned)dht11.status);
    if (n > 0) send_text(buf);
}

void App_SendErr(uint8_t code)
{
    char buf[24];
    int n = snprintf(buf, sizeof(buf), "ERR,%u\r\n", (unsigned)code);
    if (n > 0) send_text(buf);
}

void App_SendProbeAck(void)
{
    send_text("ACK,INVALID\r\n");
}

void App_SendTimeResult(uint8_t ok)
{
    char buf[96];
    int n = snprintf(buf, sizeof(buf),
        "TIME,%u,%u,%u,%u,%u,%u,%u,%s\r\n",
        (unsigned)g_year, (unsigned)g_month, (unsigned)g_day, (unsigned)g_week,
        (unsigned)g_hour, (unsigned)g_min, (unsigned)g_sec,
        ok ? "OK" : "FAIL");
    if (n > 0) send_text(buf);
}

/*---------------- 7 字节校验 ----------------*/
static uint8_t is_leap(uint8_t y)
{
    return ((y % 4u == 0u) && (y % 100u != 0u)) || (y % 400u == 0u);
}
static uint8_t check_packet(const uint8_t *p)
{
    static const uint8_t mdays[13] = {
        0u,31u,28u,31u,30u,31u,30u,31u,31u,30u,31u,30u,31u};
    uint8_t dim;
    if (p[0] > 99u) return 0u;
    if (p[1] < 1u || p[1] > 12u) return 0u;            /* 先查月 */
    dim = mdays[p[1]];
    if ((p[1] == 2u) && is_leap(p[0])) dim = 29u;
    if (p[2] < 1u || p[2] > dim) return 0u;
    if (p[3] < 1u || p[3] > 7u) return 0u;             /* 先查星期 */
    if (p[4] > 23u) return 0u;
    if (p[5] > 59u) return 0u;
    if (p[6] > 59u) return 0u;
    return 1u;
}

/*---------------- 主循环任务 ----------------*/
void App_Task(void)
{
    uint8_t b;
    if (rx_r == rx_w) return;                          /* 一次处理一个字节 */
    b = rx_q[rx_r];
    rx_r = (uint16_t)((rx_r + 1u) % RX_Q_SIZE);

    if (b == 0xFFu) {                                  /* 探测：复位边界+回ACK */
        pkt_pos = 0u;
        App_SendProbeAck();
        return;
    }

    pkt[pkt_pos++] = b;
    if (pkt_pos > 7u) pkt_pos = 7u;

    if (pkt_pos >= 7u) {
        uint8_t ok;
        pkt_pos = 0u;
        ok = check_packet(pkt);
        if (ok) {
            HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);            /* 短临界区 */
            g_year=pkt[0]; g_month=pkt[1]; g_day=pkt[2]; g_week=pkt[3];
            g_hour=pkt[4]; g_min=pkt[5]; g_sec=pkt[6];
            HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
            uart_frames++;
        }
        App_SendTimeResult(ok);
    }
}
