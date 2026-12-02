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
#include "tim.h"
#include "gpio.h"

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
/* TIM6 的 1ms 节拍：中断里写、主循环里读，必须 volatile */
volatile uint32_t app_ms = 0;

/* 按键候选事件：EXTI 回调置 1，主循环用短临界区取走并清零 */
volatile uint8_t key_event = 0;

/* 按键状态机（主循环维护）：
 *   0 = 空闲，等待下降沿事件
 *   1 = 收到下降沿，正在确认“连续 20ms 低”
 *   2 = 已确认按下（模式已切换一次），等待“连续 20ms 高”确认释放
 * 状态 2 期间不再响应任何事件 -> 按住只切换一次。 */
static uint8_t  key_state = 0;
static uint32_t key_t0 = 0;          /* 当前状态的时间基准（app_ms） */

/* 灯效状态 */
volatile uint8_t  pwm_mode  = 0;     /* 0=常亮(默认) 1=闪烁 2=呼吸 */
volatile uint16_t ccr1_val  = 800;   /* 当前写入 TIM10_CCR1 的值，供 Watch 观察 */
static uint32_t last_blink_ms  = 0;
static uint32_t last_breath_ms = 0;
static int8_t   breath_dir     = 1;  /* +1 变亮 / -1 变暗 */

/* 呼吸速度版本切换：0=基础 2s；1=验证 4s。
 * 注意：只改这里的上层参数，不改 TIM6 的 1ms 节拍、不改 TIM10 的 10kHz PWM。 */
#define BREATH_4S_VERSION  0
#if (BREATH_4S_VERSION != 0)
  #define BREATH_INTERVAL_MS   10u   /* 4s 版：每 10ms 更新 */
  #define BREATH_STEP           4u   /* 步长仍为 4 */
#else
  #define BREATH_INTERVAL_MS    5u   /* 2s 版：每 5ms 更新 */
  #define BREATH_STEP           4u   /* 每次增减 4 */
#endif
#define CCR_MAX  800u

/* 任务1 固定占空比测试：调试时在 Watch 里把 fixed_test 改 1，
 * 再把 fixed_ccr1 依次设为 0 / 200 / 400 / 800；测完把 fixed_test 改回 0。 */
volatile uint8_t  fixed_test = 0;
volatile uint16_t fixed_ccr1 = 0;

/* TIM6 / TIM10 句柄（CubeMX 在 main.c 上方定义） */
extern TIM_HandleTypeDef htim6;
extern TIM_HandleTypeDef htim10;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_0)        /* PE0 -> EXTI0 */
    {
        key_event = 1u;                /* 只表示“有候选事件”，不记录次数 */
    }
}

/**
 * @brief  TIM6 周期回调：每 1ms 一次，只做应用计数 +1。
 * @note   用 htim->Instance 判断来源，避免和其它定时器回调冲突。
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        app_ms++;
    }
}

/**
 * @brief  切换模式时重置亮度/方向/计时基准，使效果稳定可重复。
 */
static void mode_apply(uint8_t mode)
{
    last_blink_ms  = app_ms;
    last_breath_ms = app_ms;

    switch (mode)
    {
    case 0u:                           /* 常亮 */
        ccr1_val = CCR_MAX;            /* 800 -> 低电平 100% -> 最亮 */
        breath_dir = 1;
        break;
    case 1u:                           /* 闪烁：从灭开始，500ms 后置亮 */
        ccr1_val = 0u;
        break;
    case 2u:                           /* 呼吸：从暗开始变亮 */
        ccr1_val = 0u;
        breath_dir = 1;
        last_breath_ms = app_ms;
        break;
    default:
        mode = 0u;
        ccr1_val = CCR_MAX;
        break;
    }
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, ccr1_val);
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
  MX_TIM6_Init();
  MX_TIM10_Init();
  /* USER CODE BEGIN 2 */
/* 启动 TIM6 的 1ms 更新中断（应用节拍） */
    HAL_TIM_Base_Start_IT(&htim6);

    /* 启动 TIM10_CH1 的 PWM 输出；普通 PWM 不需要开 TIM10 中断 */
    HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);

    /* 上电默认常亮模式 */
    mode_apply(0u);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		 /* ---- A. 取走候选事件：短临界区，避免“读标志”和“清标志”之间丢事件 ----
       注意 volatile 只保证不被优化掉，不保证多步操作原子，所以要关中断。 */
    uint8_t ev = 0u;
    __disable_irq();
    if (key_event != 0u)
    {
        ev = 1u;
        key_event = 0u;
    }
    __enable_irq();

    /* ---- B. 按键确认：以 1ms 节拍采样 PE0 电平
         PE0 上拉：未按下=高(SET)，按下=低(RESET)。
         20ms 低确认一次按下；20ms 高确认释放；按住期间状态 2 不响应。 */
    uint8_t  pin = (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_SET) ? 1u : 0u;
    uint32_t now = app_ms;

    switch (key_state)
    {
    case 0u:                                  /* 空闲：等下降沿候选事件 */
        if ((ev != 0u) && (pin == 0u))
        {
            key_t0 = now;
            key_state = 1u;
        }
        break;

    case 1u:                                  /* 按下确认中：连续 20ms 低 */
        if (pin == 0u)
        {
            if ((uint32_t)(now - key_t0) >= 20u)
            {
                pwm_mode = (uint8_t)((pwm_mode + 1u) % 3u);  /* 0->1->2->0 */
                mode_apply(pwm_mode);                          /* 切换一次 */
                key_t0 = now;
                key_state = 2u;                                /* 加锁：等松手 */
            }
        }
        else
        {
            key_state = 0u;                    /* 未稳就松开，按抖动丢弃 */
        }
        break;

    case 2u:                                  /* 已按下：连续 20ms 高才解锁 */
        if (pin == 1u)
        {
            if ((uint32_t)(now - key_t0) >= 20u)
            {
                key_state = 0u;                /* 确认释放，允许下一次按下 */
            }
        }
        else
        {
            key_t0 = now;                      /* 仍按住：刷新计时窗口 */
        }
        break;

    default:
        key_state = 0u;
        break;
    }

    /* ---- C. 灯效调度：主循环按时间条件改 CCR1，绝不用长阻塞延时 ---- */
    if (fixed_test != 0u)
    {
        /* 任务1：固定占空比调试。此时暂停三模式灯效，避免数值被覆盖。 */
        ccr1_val = fixed_ccr1;
        __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, ccr1_val);
    }
    else
    {
        switch (pwm_mode)
        {
        case 0u:                              /* 常亮：保持 800，无需反复写 */
            break;

        case 1u:                              /* 闪烁：每 500ms 在 0/800 切换
                                                 翻转间隔 500ms，完整周期约 1s */
            if ((uint32_t)(now - last_blink_ms) >= 500u)
            {
                last_blink_ms = now;
                ccr1_val = (ccr1_val == 0u) ? CCR_MAX : 0u;
                __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, ccr1_val);
            }
            break;

        case 2u:                              /* 呼吸：每 5ms(或10ms)增减 4 */
            if ((uint32_t)(now - last_breath_ms) >= BREATH_INTERVAL_MS)
            {
                last_breath_ms = now;
                if (breath_dir > 0)
                {
                    if (ccr1_val <= (CCR_MAX - BREATH_STEP)) ccr1_val += BREATH_STEP;
                    else { ccr1_val = CCR_MAX; breath_dir = -1; }
                }
                else
                {
                    if (ccr1_val >= BREATH_STEP) ccr1_val -= BREATH_STEP;
                    else { ccr1_val = 0u; breath_dir = 1; }
                }
                __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, ccr1_val);
            }
            break;

        default:
            pwm_mode = 0u;
            break;
        }
    }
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
