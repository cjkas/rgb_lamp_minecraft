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
#include <stdio.h>
#include "ws2812.h"
#include "ws2812_demos.h"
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
TIM_HandleTypeDef htim3;
DMA_HandleTypeDef hdma_tim3_ch1_trig;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
ws2812_handleTypeDef ws2812; // The WS2812 panel handler
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

int _write(int fd, char *ptr, int len) {
    HAL_StatusTypeDef hstatus;

    if (fd == 1 || fd == 2) {
        hstatus = HAL_UART_Transmit(&huart1, (uint8_t*) ptr, len, HAL_MAX_DELAY);
        if (hstatus == HAL_OK)
            return len;
        else
            return -1;
    }
    return -1;
}

// Done sending first half of the DMA buffer - this can now safely be updated
void HAL_TIM_PWM_PulseFinishedHalfCpltCallback(TIM_HandleTypeDef *htim) {

    if (htim->Instance == TIM3) {
        ws2812_update_buffer(&ws2812, &ws2812.dma_buffer[0]);
    }

}

// Done sending the second half of the DMA buffer - this can now be safely updated
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim) {

    if (htim->Instance == TIM3) {
        ws2812_update_buffer(&ws2812, &ws2812.dma_buffer[BUFFER_SIZE]);
    }

}
// Touch handling: the EXTI interrupt only sets touch_pending; the main loop
// does all the work. Both are volatile globals so the debugger's Live
// Expressions can watch them.
volatile uint8_t touch_pending = 0; // 1 = a touch is waiting to be handled
volatile uint8_t lamp_on = 0;       // 1 = LED rail on and animating
static uint32_t next_ping = 0;      // next IP5306 keep-alive press (uwTick)

// IP5306 KEY (active low). Separate presses closer together than this could
// be merged by the IP5306 into a double press (= off). 1500 ms is known to
// work on this board; 1100 ms is being tested.
#define IP5306_KEY_GAP_MS 900
static uint32_t last_key_release = 0;
static uint8_t key_used = 0;

static void ip5306_key_pulse(uint32_t ms) {
    printf("[DEBUG-ip53] %lu KEY %lu ms\n", uwTick, ms);
    HAL_GPIO_WritePin(BOOST_GPIO_Port, BOOST_Pin, GPIO_PIN_RESET);
    HAL_Delay(ms);
    HAL_GPIO_WritePin(BOOST_GPIO_Port, BOOST_Pin, GPIO_PIN_SET);
    last_key_release = uwTick;
    key_used = 1;
}

// Wait until IP5306_KEY_GAP_MS has passed since the previous press
static void ip5306_wait_gap(void) {
    uint32_t since = uwTick - last_key_release;
    if (key_used && since < IP5306_KEY_GAP_MS) {
        HAL_Delay(IP5306_KEY_GAP_MS - since);
    }
}

// Short press: turns the boost on, or keeps it on (resets the 32 s light-load timer)
static void ip5306_single_press(uint32_t ms) {
    ip5306_wait_gap();
    ip5306_key_pulse(ms);
}

// Double press: turns the boost off
static void ip5306_double_press(void) {
    ip5306_wait_gap();
    ip5306_key_pulse(200);
    HAL_Delay(50);
    ip5306_key_pulse(200);
}

static void lamp_turn_on(void) {
	printf("lamp_turn_on begin\n");
    ip5306_single_press(333);  // boost on, before any load is attached
    HAL_Delay(300);            // let 5V settle before connecting the LEDs
    HAL_GPIO_WritePin(MOSFET_5V_GPIO_Port, MOSFET_5V_Pin, GPIO_PIN_RESET); // LED rail on
    lamp_on = 1;
    // Second short press as soon as it can't merge with the first: the IP5306
    // sometimes ignores the first press, and this one then turns the boost on.
    // If the first worked, it does no harm. Timed from the first press itself.
    next_ping = last_key_release + IP5306_KEY_GAP_MS;
    ws2812_demos_tick(&ws2812, 1);
	printf("lamp_turn_on end\n");
}

static void lamp_turn_off(void) {
    // Send an all-black frame first: WS2812s keep their last colour while
    // powered, and the IP5306 keeps 5V up while charging.
    zeroLedValues(&ws2812);
    HAL_Delay(5); // 8 LEDs * 30us + reset latch - DMA streams it in background
    HAL_GPIO_WritePin(MOSFET_5V_GPIO_Port, MOSFET_5V_Pin, GPIO_PIN_SET);  // LED rail off
    ip5306_double_press();                                                // boost off
    lamp_on = 0;
    HAL_Delay(200); // let the IP5306 settle before sleeping
}

// Enter STOP mode unless a touch is already waiting. Interrupts are masked
// around the check so a touch can't slip in between the check and the WFI;
// a pending interrupt still wakes WFI while masked, and its handler runs
// once interrupts are re-enabled.
static void lamp_sleep(void) {
    HAL_SuspendTick();
    __disable_irq();
    if (!touch_pending) {
        HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_SLEEPENTRY_WFI);
        SystemClock_Config(); // STOP falls back to HSI 8 MHz: restore the 20 MHz PLL
        // uwTick doesn't run in STOP, so the time since the last KEY press is
        // unknown (usually long). Don't delay the turn-on press; the early
        // retry press in lamp_turn_on() covers a press the IP5306 ignores.
        key_used = 0;
    }
    HAL_ResumeTick();
    __enable_irq();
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
  // HAL_DBGMCU_EnableDBGStopMode(); // [DEBUG-ttp1] keep SWD alive in STOP - REMOVE after debugging (raises sleep current)

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

//  printf("WS2812 Demo\n");

  ws2812_init(&ws2812, &htim3, TIM_CHANNEL_1, 8);
  zeroLedValues(&ws2812);
  ws2812_demos_set(&ws2812, 1);

  // Start in the same state as "off": IP5306 KEY released, LED rail switched off
  HAL_GPIO_WritePin(BOOST_GPIO_Port, BOOST_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(MOSFET_5V_GPIO_Port, MOSFET_5V_Pin, GPIO_PIN_SET);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t now = 0, next_tick = 1000, loop_count = 0;
  while (1)
  {
	  if (touch_pending) { // a touch arrived (possibly during a sequence below)
	      touch_pending = 0;
	      if (lamp_on) {
			  printf("lamp off\n");
	          lamp_turn_off();
	      } else {
	    	  printf("lamp on\n");
	          lamp_turn_on();
	      }
	  }

	  if (!lamp_on) {
		  printf("lamp sleep\n");
	      lamp_sleep(); // returns after any TTP223 edge wakes the chip
	      continue;
	  }

	  // Lamp on: keep the IP5306 awake and run the animation
	  if (uwTick >= next_ping) {
	      ip5306_single_press(200);
//	      printf("ping\n");
	      next_ping = uwTick + 20000;
	  }
	  now = uwTick;

	  if (!(now % 10)) { // Just call every 10th loop
	      ws2812_demos_tick(&ws2812, 0);
	  }

	  if (now >= next_tick) {
//	      printf("Tick %lu (count = %lu dma = %lu dat = %lu)\n", now / 1000, loop_count, ws2812.dma_cbs, ws2812.dat_cbs);
	      loop_count = 0;
	      next_tick = now + 1000;
	  }

	  ++loop_count;



    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL5;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = LED_CNT;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel4_5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_5_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(EMBEDDED_LED_GPIO_Port, EMBEDDED_LED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, BOOST_Pin|MOSFET_5V_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : EMBEDDED_LED_Pin BOOST_Pin MOSFET_5V_Pin */
  GPIO_InitStruct.Pin = EMBEDDED_LED_Pin|BOOST_Pin|MOSFET_5V_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : TSWITCH_Pin */
  GPIO_InitStruct.Pin = TSWITCH_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(TSWITCH_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    // Only record the touch (rising edge = finger down); the main loop acts on it.
    // No clock or mode changes here, so it can't race the main loop.
    if (GPIO_Pin == TSWITCH_Pin
            && HAL_GPIO_ReadPin(TSWITCH_GPIO_Port, TSWITCH_Pin) == GPIO_PIN_SET) {
        touch_pending = 1;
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
