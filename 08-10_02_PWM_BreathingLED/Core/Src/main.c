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
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim10;

/* USER CODE BEGIN PV */
/* ---- configuration (per lab sheet) ---- */
#define CCR_ON          800   /* solid ON : duty 100% (LED low-active, brighter as CCR grows) */
#define CCR_OFF         0     /* OFF */
#define BREATH_MAX      800
#define BREATH_STEP     4     /* CCR step per update */
#define BREATH_INT_MS   5     /* update interval: 5ms -> ~2s cycle, 10ms -> ~4s cycle */
#define FIXED_DUTY_TEST 0     /* 1 = run fixed duty test 0/200/400/800 at boot (task 1) */

/* ---- shared with interrupts ---- */
volatile uint32_t app_ms = 0;    /* 1ms application tick, updated in TIM6 callback */
volatile uint8_t  key_event = 0; /* candidate key event, set in EXTI callback */

/* ---- main-loop only ---- */
uint8_t  mode = 0;               /* 0=solid, 1=blink, 2=breathe */
uint8_t  key_st = 0;             /* debounce state: 0 idle,1 confirming low,2 held,3 confirming release */
uint32_t key_t0 = 0;             /* debounce timer base */
uint32_t eff_t0 = 0;             /* effect timer base */
uint8_t  blink_on = 1;           /* blink phase */
uint16_t breath = 0;             /* current CCR in breathe mode */
int8_t   breath_dir = 1;         /* +1 brighter, -1 darker */
uint32_t last_ms = 0;            /* last processed app_ms */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* EXTI0 (K1 on PE0): record candidate event only, no delay, no effect here */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == KEY1_Pin)
  {
    key_event = 1;
  }
}

/* TIM6 update: 1ms application tick */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    app_ms++;
  }
}

static void set_ccr(uint16_t v)
{
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, v);
}

#if FIXED_DUTY_TEST
/* Task 1: fixed duty 0/200/400/800, each held 2s (blocks effects) */
static void fixed_duty_test(void)
{
  const uint16_t duty[4] = {0, 200, 400, 800};
  uint8_t i;
  for (i = 0; i < 4; i++)
  {
    set_ccr(duty[i]);
    HAL_Delay(2000);
  }
}
#endif

static void switch_mode(uint8_t m)
{
  mode = m;
  eff_t0 = app_ms;        /* reset timing base */
  blink_on = 1;
  breath = 0;
  breath_dir = 1;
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
  /* PWM output polarity: Low (per lab sheet; LED L7 on PF6 is active-low) */
  TIM10->CCER |= TIM_CCER_CC1P;
  __HAL_TIM_ENABLE_OCxPRELOAD(&htim10, TIM_CHANNEL_1);   /* CCR1 preload enable */
  set_ccr(CCR_ON);                                       /* boot default: mode 0 solid ON */
  HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
  HAL_TIM_Base_Start_IT(&htim6);                         /* TIM6 1ms tick interrupt */
#if FIXED_DUTY_TEST
  fixed_duty_test();
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    while (app_ms != last_ms)          /* serve each 1ms tick, never block */
    {
      last_ms++;

      /* ---- key debounce state machine (sampled at 1ms) ---- */
      {
        uint8_t pin = (HAL_GPIO_ReadPin(KEY1_GPIO_Port, KEY1_Pin) == GPIO_PIN_RESET) ? 0 : 1; /* 0=pressed */
        if (key_event)                     /* take candidate event (short critical section) */
        {
          __disable_irq();
          key_event = 0;
          __enable_irq();
          if (key_st == 0) { key_st = 1; key_t0 = last_ms; }   /* start 20ms low confirm */
        }
        switch (key_st)
        {
          case 1:  /* waiting for 20ms continuous low */
            if (pin) { key_st = 0; }
            else if (last_ms - key_t0 >= 20)
            {
              switch_mode((mode + 1) % 3);   /* confirmed press: cycle mode once */
              key_st = 2;
            }
            break;
          case 2:  /* held: wait for release edge */
            if (!pin) break;
            key_st = 3; key_t0 = last_ms;
            break;
          case 3:  /* waiting for 20ms continuous high */
            if (!pin) { key_st = 2; }
            else if (last_ms - key_t0 >= 20) { key_st = 0; }    /* allow next press */
            break;
          default:
            key_st = 0;
            break;
        }
      }

      /* ---- LED effects: time-based CCR updates ---- */
      if (mode == 0)
      {
        set_ccr(CCR_ON);
      }
      else if (mode == 1)              /* blink: toggle every 500ms, period ~1s */
      {
        if (last_ms - eff_t0 >= 500)
        {
          eff_t0 = last_ms;
          blink_on = !blink_on;
          set_ccr(blink_on ? CCR_ON : CCR_OFF);
        }
      }
      else                             /* breathe: update every 5ms(2s)/10ms(4s), step 4 */
      {
        if (last_ms - eff_t0 >= BREATH_INT_MS)
        {
          eff_t0 = last_ms;
          breath += breath_dir * BREATH_STEP;
          if (breath >= BREATH_MAX) { breath = BREATH_MAX; breath_dir = -1; }
          if (breath == 0 && breath_dir < 0) { breath = 0; breath_dir = 1; }
          set_ccr(breath);
        }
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
  RCC_OscInitStruct.PLL.PLLQ = 7;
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

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 83;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 999;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM10 Initialization Function
  * @param None
  * @retval None
  */
void MX_TIM10_Init(void)
{

  /* USER CODE BEGIN TIM10_Init 0 */

  /* USER CODE END TIM10_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM10_Init 1 */

  /* USER CODE END TIM10_Init 1 */
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 20;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 799;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim10, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM10_Init 2 */

  /* USER CODE END TIM10_Init 2 */
  HAL_TIM_MspPostInit(&htim10);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /*Configure GPIO pin : KEY1_Pin */
  GPIO_InitStruct.Pin = KEY1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(KEY1_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
