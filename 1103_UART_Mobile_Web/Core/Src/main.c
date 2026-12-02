/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "fsmc.h"
#include "tim.h"
#include "usart.h"
#include "dht11.h"
#include "app.h"
#include <stdio.h>
#include <string.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t lab_hclk;        /* 断点看是否为 168000000 */
volatile uint16_t lab_id;          /* 期望 0x9341 */
volatile uint8_t  lab_id_raw[4];   /* 第四关 0xD3 的四次原始读取值 */
volatile uint8_t  lab_mad_orig;    /* 0x0B 读回的原 MADCTL */
volatile uint8_t  lab_mad_new;     /* 写 0x48 后 0x0B 读回的 MADCTL */
/* 软件时钟与显示缓存 */
static uint8_t last_sec = 0xFFu;
static uint8_t last_status = 0xFFu;
static uint8_t last_day = 0xFFu, last_month = 0xFFu;
static uint32_t last_successes = 0u;
static uint32_t last_failures = 0u;
static uint8_t seg_pos = 0;
/* 数码管段码：0-9 与空白 */
static const uint8_t seg_tab[11] = {0xC0,0xF9,0xA4,0xB0,0x99,0x92,0x82,0xF8,0x80,0x90,0xFF};
static const uint8_t seg_bit[6]  = {0xFE,0xFD,0xFB,0xF7,0xEF,0xDF};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Seg_Scan_OneDigit(void);
void LCD_Clear_White(void);
static void keys_task(void);
static void refresh_display(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#define PORT16(addr)        (*(volatile uint16_t *)(addr))

/* NE3 = 数码管，NE4 = LCD（地址来自 FSMC Bank 基址） */
#define SEG_BASE            0x68000000u
#define LCD_BASE            0x6C000000u

/* 16 位非复用 SRAM 下 FSMC_A0 接 HADDR[1]，所以 FSMC_A6 接 HADDR[7] = bit7 = 0x80。
 * A6 就是 LCD 的 RS：A6=0 → 命令口；A6=1 → 数据口。
 * 作者命令口用 0x6C00007E（bit7 也是 0），与本处 0x6C000000 等效。 */
#define LCD_CMD_ADDR        (LCD_BASE)            /* RS=0 */
#define LCD_DATA_ADDR       (LCD_BASE + 0x80u)    /* RS=1 */

/*---------------------------- 第一关：总线写 --------------------------------*/
static inline void seg_write(uint16_t word)
{
    PORT16(SEG_BASE) = word;          /* 一次半字写更新数码管锁存器 */
}
static inline void cmd(uint8_t c)
{
    PORT16(LCD_CMD_ADDR) = (uint16_t)c;   /* RS=0，写命令 */
}
static inline void data(uint16_t d)
{
    PORT16(LCD_DATA_ADDR) = d;            /* RS=1，写参数或 RGB565 像素 */
}
static inline uint8_t read8(void)
{
    return (uint8_t)(PORT16(LCD_DATA_ADDR) & 0x00FFu);  /* 同一数据口读半字取低 8 位 */
}

/*-------------------- 第二关：六位数码管扫描与滚动 --------------------------*/
/* 段码 0~9，索引 10 = 0xFF 表示空白（共阳/低电平点亮） */
static const uint8_t seg_code[11] = {
    0xC0, 0xF9, 0xA4, 0xB0, 0x99, 0x92, 0x82, 0xF8, 0x80, 0x90, 0xFF
};
/* 位选从左至右，低电平有效 */
static const uint8_t dig_sel[6] = { 0xFE, 0xFD, 0xFB, 0xF7, 0xEF, 0xDF };

static void scan_frame(const uint8_t digit[6])
{
    for (uint8_t i = 0; i < 6; i++) {
        uint8_t d = digit[i];
        if (d > 10u) d = 10u;                 /* 防止越界 */
        seg_write((uint16_t)(((uint16_t)dig_sel[i] << 8) | seg_code[d]));
        HAL_Delay(1);                         /* 每位保持约 1 ms */
    }
}

/* 5 个前导空白 + 1~8 + 5 个尾随空白，共 18 个元素；窗口宽 6 */
static void rolling_demo(void)
{
    const uint8_t seq[18] = {
        10,10,10,10,10, 1,2,3,4,5,6,7,8, 10,10,10,10,10
    };
    uint8_t k = 0;

    for (;;) {
        uint32_t t0 = HAL_GetTick();
        /* 每个窗口必须持续扫描约 250 ms，而不是 HAL_Delay(250) */
        while ((uint32_t)(HAL_GetTick() - t0) < 250u) {
            scan_frame(&seq[k]);
        }
        k++;
        if ((uint8_t)(k + 5u) > 17u) k = 0;   /* 保证 k+5 < 18 */
    }
}

/*---------------- 第三关：读 ID 与 MADCTL 写入/读回 -------------------------*/
static void lcd_id_and_madctl_test(void)
{
    uint8_t r0, r1, r2, r3;

    cmd(0xD3);
    r0 = read8();     /* 第一次丢弃 */
    r1 = read8();     /* 期望 0x00 */
    r2 = read8();     /* 期望 0x93 */
    r3 = read8();     /* 期望 0x41 */
    lab_id_raw[0] = r0;
    lab_id_raw[1] = r1;
    lab_id_raw[2] = r2;
    lab_id_raw[3] = r3;
    lab_id = (uint16_t)(((uint16_t)r2 << 8) | r3);   /* 期望 0x9341 */

    cmd(0x0B);
    (void)read8();                 /* 丢弃第一次 */
    lab_mad_orig = read8();        /* 原 MADCTL */

    cmd(0x36);
    data(0x48);
    cmd(0x0B);
    (void)read8();                 /* 丢弃第一次 */
    lab_mad_new = read8();         /* 应为 (值 & 0xFC) == 0x48 */

    cmd(0x28);                     /* 临时关显示 */
    cmd(0x36);
    data((uint16_t)(lab_mad_orig & 0xFCu));   /* 写回原有效位 */
    /* 之后 panel_init() 会发 0x11/0x29 重新开显示 */
}

/*---------------- 第四关：面板初始化 / 窗口 / 填充 --------------------------*/
static void cmd_params(uint8_t c, const uint8_t *p, uint8_t n)
{
    cmd(c);
    while (n-- > 0u) {
        data(*p++);                /* 每个 8 位参数单独一次 data() 写 */
    }
}

static void panel_init(void)
{
    static const uint8_t pCF[] = {0x00,0xC1,0x30};
    static const uint8_t pED[] = {0x64,0x03,0x12,0x81};
    static const uint8_t pE8[] = {0x85,0x10,0x7A};
    static const uint8_t pCB[] = {0x39,0x2C,0x00,0x34,0x02};
    static const uint8_t pF7[] = {0x20};
    static const uint8_t pEA[] = {0x00,0x00};
    static const uint8_t pC0[] = {0x1B};
    static const uint8_t pC1[] = {0x01};
    static const uint8_t pC5[] = {0x30,0x30};
    static const uint8_t pC7[] = {0xB7};
    static const uint8_t p36[] = {0x68};
    static const uint8_t p3A[] = {0x55};
    static const uint8_t pB1[] = {0x00,0x1A};
    static const uint8_t pB6[] = {0x0A,0xA2};
    static const uint8_t pF2[] = {0x00};
    static const uint8_t p26[] = {0x01};
    static const uint8_t pE0[] = {0x0F,0x2A,0x28,0x08,0x0E,0x08,0x54,
                                 0xA9,0x43,0x0A,0x0F,0x00,0x00,0x00,0x00};
    static const uint8_t pE1[] = {0x00,0x15,0x17,0x07,0x11,0x06,0x2B,
                                 0x56,0x3C,0x05,0x10,0x0F,0x3F,0x3F,0x0F};

    HAL_Delay(50);                /* 复位释放后等待 >= 50 ms */

    cmd_params(0xCF, pCF, (uint8_t)sizeof(pCF));
    cmd_params(0xED, pED, (uint8_t)sizeof(pED));
    cmd_params(0xE8, pE8, (uint8_t)sizeof(pE8));
    cmd_params(0xCB, pCB, (uint8_t)sizeof(pCB));
    cmd_params(0xF7, pF7, (uint8_t)sizeof(pF7));
    cmd_params(0xEA, pEA, (uint8_t)sizeof(pEA));
    cmd_params(0xC0, pC0, (uint8_t)sizeof(pC0));
    cmd_params(0xC1, pC1, (uint8_t)sizeof(pC1));
    cmd_params(0xC5, pC5, (uint8_t)sizeof(pC5));
    cmd_params(0xC7, pC7, (uint8_t)sizeof(pC7));
    cmd_params(0x36, p36, (uint8_t)sizeof(p36));   /* 0x68 横屏 */
    cmd_params(0x3A, p3A, (uint8_t)sizeof(p3A));   /* 0x55 RGB565 */
    cmd_params(0xB1, pB1, (uint8_t)sizeof(pB1));
    cmd_params(0xB6, pB6, (uint8_t)sizeof(pB6));
    cmd_params(0xF2, pF2, (uint8_t)sizeof(pF2));
    cmd_params(0x26, p26, (uint8_t)sizeof(p26));
    cmd_params(0xE0, pE0, (uint8_t)sizeof(pE0));
    cmd_params(0xE1, pE1, (uint8_t)sizeof(pE1));

    cmd(0x11);
    HAL_Delay(120);
    cmd(0x29);
}

/* 两端坐标都包含在窗口内 */
static void window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    cmd(0x2A);
    data((uint16_t)(x0 >> 8));  data((uint16_t)(x0 & 0xFFu));
    data((uint16_t)(x1 >> 8));  data((uint16_t)(x1 & 0xFFu));
    cmd(0x2B);
    data((uint16_t)(y0 >> 8));  data((uint16_t)(y0 & 0xFFu));
    data((uint16_t)(y1 >> 8));  data((uint16_t)(y1 & 0xFFu));
    cmd(0x2C);
}

static void fill(uint16_t color)
{
    window(0, 0, 319, 239);
    for (uint32_t i = 0u; i < 76800u; i++) {   /* 320*240，必须用 32 位计数 */
        data(color);
    }
}

/*---------------- 第五关：自制 5x7 字模，放大为 12x14 -----------------------*/
/* 每行从左至右对应 bit4~bit0 */
static const uint8_t gH[7]    = {0x11,0x11,0x11,0x1F,0x11,0x11,0x11};
static const uint8_t gI[7]    = {0x1F,0x04,0x04,0x04,0x04,0x04,0x1F};
static const uint8_t gBang[7] = {0x04,0x04,0x04,0x04,0x04,0x00,0x04};
/* 可选的左右不对称 F，用于验证位序没有镜像：
 * static const uint8_t gF[7] = {0x1F,0x10,0x10,0x1F,0x10,0x10,0x10}; */

static void glyph(uint16_t x, uint16_t y, const uint8_t rows[7])
{
    window(x, y, (uint16_t)(x + 11u), (uint16_t)(y + 13u));
    for (uint16_t py = 0; py < 14u; py++) {
        uint8_t row = (uint8_t)(py / 2u);
        for (uint16_t px = 0; px < 12u; px++) {
            uint8_t col = (uint8_t)(px / 2u);
            uint16_t color = 0x0000u;              /* 黑 */
            if ((col < 5u) && (((rows[row] >> (4u - col)) & 1u) != 0u)) {
                color = 0xFFFFu;                   /* 白 */
            }
            data(color);                           /* 每点放大 2x2，共 14 行 x 12 列 */
        }
    }
}

/*-------------------- 文本显示：5x7 ASCII，任意缩放与配色 ------------------*/
/* 5x7 ASCII 字库（行式，bit4=最左列），ASCII 0x20~0x7E */
static const uint8_t font5x7[95][7] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x04,0x04,0x04,0x04,0x04,0x00,0x04}, /* '!' */
    {0x0A,0x0A,0x0A,0x00,0x00,0x00,0x00}, /* '"' */
    {0x0A,0x0A,0x1F,0x0A,0x1F,0x0A,0x0A}, /* '#' */
    {0x04,0x0F,0x14,0x0E,0x05,0x1E,0x04}, /* '$' */
    {0x18,0x19,0x02,0x04,0x08,0x13,0x03}, /* '%' */
    {0x0C,0x12,0x14,0x08,0x15,0x12,0x0D}, /* '&' */
    {0x0C,0x04,0x08,0x00,0x00,0x00,0x00}, /* ''' */
    {0x02,0x04,0x08,0x08,0x08,0x04,0x02}, /* '(' */
    {0x08,0x04,0x02,0x02,0x02,0x04,0x08}, /* ')' */
    {0x00,0x0A,0x04,0x1F,0x04,0x0A,0x00}, /* '\*' */
    {0x00,0x04,0x04,0x1F,0x04,0x04,0x00}, /* '+' */
    {0x00,0x00,0x00,0x00,0x0C,0x04,0x08}, /* ',' */
    {0x00,0x00,0x00,0x1F,0x00,0x00,0x00}, /* '-' */
    {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C}, /* '.' */
    {0x00,0x01,0x02,0x04,0x08,0x10,0x00}, /* '\/' */
    {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, /* '0' */
    {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}, /* '1' */
    {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}, /* '2' */
    {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E}, /* '3' */
    {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, /* '4' */
    {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}, /* '5' */
    {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}, /* '6' */
    {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}, /* '7' */
    {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, /* '8' */
    {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}, /* '9' */
    {0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00}, /* ':' */
    {0x00,0x0C,0x0C,0x00,0x0C,0x04,0x08}, /* ';' */
    {0x01,0x02,0x04,0x08,0x04,0x02,0x01}, /* '<' */
    {0x00,0x00,0x1F,0x00,0x1F,0x00,0x00}, /* '=' */
    {0x10,0x08,0x04,0x02,0x04,0x08,0x10}, /* '>' */
    {0x0E,0x11,0x01,0x02,0x04,0x00,0x04}, /* '?' */
    {0x0E,0x11,0x01,0x0D,0x15,0x15,0x0E}, /* '@' */
    {0x0E,0x11,0x11,0x11,0x1F,0x11,0x11}, /* 'A' */
    {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}, /* 'B' */
    {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}, /* 'C' */
    {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}, /* 'D' */
    {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}, /* 'E' */
    {0x1F,0x10,0x10,0x1C,0x10,0x10,0x10}, /* 'F' */
    {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}, /* 'G' */
    {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}, /* 'H' */
    {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}, /* 'I' */
    {0x07,0x02,0x02,0x02,0x02,0x12,0x0C}, /* 'J' */
    {0x11,0x12,0x14,0x18,0x14,0x12,0x11}, /* 'K' */
    {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}, /* 'L' */
    {0x11,0x1B,0x15,0x11,0x11,0x11,0x11}, /* 'M' */
    {0x11,0x11,0x19,0x15,0x13,0x11,0x11}, /* 'N' */
    {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}, /* 'O' */
    {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}, /* 'P' */
    {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}, /* 'Q' */
    {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}, /* 'R' */
    {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}, /* 'S' */
    {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}, /* 'T' */
    {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}, /* 'U' */
    {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}, /* 'V' */
    {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}, /* 'W' */
    {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}, /* 'X' */
    {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}, /* 'Y' */
    {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}, /* 'Z' */
    {0x0E,0x08,0x08,0x08,0x08,0x08,0x0E}, /* '[' */
    {0x00,0x10,0x08,0x04,0x02,0x01,0x00}, /* '\' */
    {0x0E,0x02,0x02,0x02,0x02,0x02,0x0E}, /* ']' */
    {0x04,0x0A,0x11,0x00,0x00,0x00,0x00}, /* '^' */
    {0x00,0x00,0x00,0x00,0x00,0x00,0x1F}, /* '_' */
    {0x08,0x04,0x02,0x00,0x00,0x00,0x00}, /* '`' */
    {0x00,0x00,0x0E,0x01,0x0F,0x11,0x0F}, /* 'a' */
    {0x10,0x10,0x16,0x19,0x11,0x11,0x1E}, /* 'b' */
    {0x00,0x00,0x0E,0x10,0x10,0x11,0x0E}, /* 'c' */
    {0x01,0x01,0x0D,0x13,0x11,0x11,0x0F}, /* 'd' */
    {0x00,0x00,0x0E,0x11,0x1F,0x10,0x0E}, /* 'e' */
    {0x06,0x09,0x08,0x1C,0x08,0x08,0x08}, /* 'f' */
    {0x00,0x0F,0x11,0x11,0x0F,0x01,0x0E}, /* 'g' */
    {0x10,0x10,0x16,0x19,0x11,0x11,0x11}, /* 'h' */
    {0x04,0x00,0x0C,0x04,0x04,0x04,0x0E}, /* 'i' */
    {0x02,0x00,0x06,0x02,0x02,0x12,0x0C}, /* 'j' */
    {0x10,0x10,0x12,0x14,0x18,0x14,0x12}, /* 'k' */
    {0x0C,0x04,0x04,0x04,0x04,0x04,0x0E}, /* 'l' */
    {0x00,0x00,0x1A,0x15,0x15,0x11,0x11}, /* 'm' */
    {0x00,0x00,0x16,0x19,0x11,0x11,0x11}, /* 'n' */
    {0x00,0x00,0x0E,0x11,0x11,0x11,0x0E}, /* 'o' */
    {0x00,0x00,0x1E,0x11,0x1E,0x10,0x10}, /* 'p' */
    {0x00,0x00,0x0D,0x13,0x0F,0x01,0x01}, /* 'q' */
    {0x00,0x00,0x16,0x19,0x10,0x10,0x10}, /* 'r' */
    {0x00,0x00,0x0E,0x10,0x0E,0x01,0x1E}, /* 's' */
    {0x08,0x08,0x1C,0x08,0x08,0x09,0x06}, /* 't' */
    {0x00,0x00,0x11,0x11,0x11,0x13,0x0D}, /* 'u' */
    {0x00,0x00,0x11,0x11,0x11,0x0A,0x04}, /* 'v' */
    {0x00,0x00,0x11,0x11,0x15,0x15,0x0A}, /* 'w' */
    {0x00,0x00,0x11,0x0A,0x04,0x0A,0x11}, /* 'x' */
    {0x00,0x00,0x11,0x11,0x0F,0x01,0x0E}, /* 'y' */
    {0x00,0x00,0x1F,0x02,0x04,0x08,0x1F}, /* 'z' */
    {0x02,0x04,0x04,0x08,0x04,0x04,0x02}, /* '{' */
    {0x04,0x04,0x04,0x04,0x04,0x04,0x04}, /* '|' */
    {0x08,0x04,0x04,0x02,0x04,0x04,0x08}, /* '}' */
    {0x00,0x04,0x02,0x1F,0x02,0x04,0x00}, /* '~' */
};
#define C_BLACK   0x0000u
#define C_WHITE   0xFFFFu
#define C_RED     0xF800u
#define C_GREEN   0x07E0u
#define C_BLUE    0x001Fu

/* 矩形填充：终点不含（与讲义 LCD_Fill 语义一致） */
static void lcd_rect(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    if (x1 <= x0 || y1 <= y0) return;
    window(x0, y0, (uint16_t)(x1 - 1u), (uint16_t)(y1 - 1u));
    uint32_t n = (uint32_t)(x1 - x0) * (uint32_t)(y1 - y0);
    while (n--) data(color);
}

/* 单字符：一次开窗口，按行输出 sc x sc 放大的点 */
static void lcd_char(uint16_t x, uint16_t y, char ch, uint8_t sc,
                     uint16_t fg, uint16_t bg)
{
    uint8_t idx = (uint8_t)ch;
    if (idx < 0x20u || idx > 0x7Eu) idx = 0x20u;
    const uint8_t *rows = font5x7[idx - 0x20u];
    uint8_t w = (uint8_t)(5u * sc);       /* 字宽 */
    uint8_t h = (uint8_t)(7u * sc);       /* 字高 */
    uint8_t adv = (uint8_t)(6u * sc);     /* 字距：右侧留 sc 列背景 */
    window(x, y, (uint16_t)(x + adv - 1u), (uint16_t)(y + h - 1u));
    for (uint8_t ry = 0; ry < 7u; ry++) {
        for (uint8_t rep = 0; rep < sc; rep++) {
            for (uint8_t rx = 0; rx < 5u; rx++) {
                uint16_t c = ((rows[ry] >> (4u - rx)) & 1u) ? fg : bg;
                for (uint8_t k = 0; k < sc; k++) data(c);
            }
            for (uint8_t k = 0; k < sc; k++) data(bg);
        }
    }
    (void)w;
}

/* 字符串：先刷背景再逐字输出 */
static void lcd_str(uint16_t x, uint16_t y, const char *str, uint8_t sc,
                    uint16_t fg, uint16_t bg)
{
    uint16_t cx = x;
    lcd_rect(x, y, (uint16_t)(x + 6u * sc * (uint16_t)strlen(str)),
             (uint16_t)(y + 7u * sc), bg);
    while (*str) {
        lcd_char(cx, y, *str++, sc, fg, bg);
        cx = (uint16_t)(cx + 6u * sc);
    }
}

/* 居中字符串 */
static void lcd_str_center(uint16_t y, const char *str, uint8_t sc,
                           uint16_t fg, uint16_t bg)
{
    uint16_t w = (uint16_t)(6u * sc * strlen(str));
    lcd_str((uint16_t)((320u - w) / 2u), y, str, sc, fg, bg);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FSMC_Init();
  /* USER CODE BEGIN 2 */
 lab_hclk = HAL_RCC_GetHCLKFreq();   /* Watch 中应为 168000000 */

    HAL_Delay(150);
    panel_init();                       /* LCD 初始化（沿用已验证驱动） */
    LCD_Clear_White();                  /* 白底 */

    MX_USART1_UART_Init();              /* ★关键：初始化 USART1(PA9/PA10 115200)；之前漏掉导致串口无数据 */
    MX_TIM6_Init();                     /* 1Hz 软件时钟 */
    MX_TIM7_Init();                     /* 1kHz 数码管扫描 */
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_TIM_Base_Start_IT(&htim7);

    DHT11_Init();                       /* PC13 DHT11（含 2.1s 上电等待状态机） */
    App_RxStart(&huart1);               /* ★首次显式启动串口接收 */

    /* 开机招呼帧：网关窗口应立刻打印 [收] HELLO,V2，作为串口已通的判据 */
    {
        const char *hello = "HELLO,V2\r\n";
        HAL_UART_Transmit(&huart1, (uint8_t *)hello, (uint16_t)strlen(hello), 100u);
    }

    lcd_str_center(24, "DHT11 Monitor V3", 2, C_BLUE, C_WHITE);
    lcd_str(16, 120, "TEMP:--.-C  ", 3, C_WHITE, C_BLUE);
    lcd_str(16, 144, "HUMI:--.-%  ", 3, C_WHITE, C_BLUE);
    lcd_str(16, 208, "DHT WAIT    ", 2, C_WHITE, C_BLUE);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    App_Task();                 /* 取一字节：0xFF重同步/组包/校验/回TIME确认 */

    DHT11_Task();               /* 推进采集状态机（非阻塞） */
    if (dht11.successes != last_successes) {   /* 仅新样本到达时上报一次 */
        last_successes = dht11.successes;
        App_SendEnv();          /* 采集成功：上报 ENV（含采集序号） */
    }
    if (dht11.failures != last_failures) {       /* 采集失败上报一次，带阶段码便于定位 */
        last_failures = dht11.failures;
        App_SendErr(dht11.status);
    }

    keys_task();                /* 按键调时/分/秒 */
    refresh_display();          /* LCD 时间/温湿度刷新 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}


/* USER CODE BEGIN 4 */
/* 数码管扫一位：由 TIM7 每 1ms 调用 */
void Seg_Scan_OneDigit(void)
{
    uint8_t d = (uint8_t)((g_hour/10u)%10u);   /* 默认显示时的十位 */
    seg_write((uint16_t)(((uint16_t)seg_bit[seg_pos] << 8) | seg_tab[d]));
    seg_pos++;
    if (seg_pos >= 6u) seg_pos = 0u;
}

void LCD_Clear_White(void)
{
    /* 复用上关已验证的 fill：0xFFFF=白 */
    fill(0xFFFFu);
}

static void keys_task(void)
{
    if (key_flag[0]) { key_flag[0]=0u; g_hour=(g_hour+1u)%24u; }
    if (key_flag[1]) { key_flag[1]=0u; g_min=(g_min+1u)%60u; }
    if (key_flag[2]) { key_flag[2]=0u; g_sec=0u; }
}

/* LCD 显示：时间/日期/温湿度。函数名按已驱动实际可用的文本函数调整。
   这里用最简方式——只更新状态色块，避免依赖未确认的字库函数签名。 */
static void refresh_display(void)
{
    char buf[48];

    /* 只在变化时重绘对应行，不整屏刷新 */
    if (g_sec != last_sec) {
        last_sec = g_sec;
        snprintf(buf, sizeof(buf), "%02d:%02d:%02d",
                 (unsigned)g_hour, (unsigned)g_min, (unsigned)g_sec);
        lcd_str(80, 64, buf, 4, C_RED, C_GREEN);          /* 32 像素高 */
    }

    if (dht11.status != last_status || g_day != last_day || g_month != last_month) {
        last_status = dht11.status;
        last_day = g_day; last_month = g_month;
        static const char *wd[] = {"", "MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN"};
        snprintf(buf, sizeof(buf), "20%02d-%02d-%02d %s",
                 (unsigned)g_year, (unsigned)g_month, (unsigned)g_day,
                 (g_week >= 1u && g_week <= 7u) ? wd[g_week] : "---");
        lcd_str_center(100, buf, 2, C_BLUE, C_WHITE);     /* 14 像素高 */

        if (dht11.valid) {
            snprintf(buf, sizeof(buf), "TEMP:%3d.%dC",
                     (unsigned)dht11.raw[2], (unsigned)(dht11.raw[3] & 0x0Fu));
            lcd_str(16, 120, buf, 3, C_WHITE, C_BLUE);
            snprintf(buf, sizeof(buf), "HUMI:%3d.%d%%",
                     (unsigned)dht11.raw[0], (unsigned)dht11.raw[1]);
            lcd_str(16, 144, buf, 3, C_WHITE, C_BLUE);
        }
        if (dht11.status == 0u) {
            lcd_str(16, 208, "DHT OK      ", 2, C_WHITE, C_BLUE);
        } else {
            snprintf(buf, sizeof(buf), "DHT ERR E%u  ", (unsigned)dht11.status);
            lcd_str(16, 208, buf, 2, C_WHITE, C_BLUE);
        }
    }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
