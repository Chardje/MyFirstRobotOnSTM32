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
#include <cstring>
#include <cstdlib>
#include "AFMotor.h"
#include "esp8266.h"
//#include "hw_130.h"
//#include "motion_controller.h"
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

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;

/* USER CODE BEGIN PV */
AF_DCMotor motor4(4);
AF_DCMotor motor2(2);
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM6_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
extern "C" int _write(int file, char *ptr, int len) {
  
    HAL_UART_Transmit(&huart2, (uint8_t*)ptr, len, HAL_MAX_DELAY);
    return len;
}

void DWT_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

// Затримка в мікросекундах
void delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - start) < ticks);
}

// Вимірювання відстані в сантиметрах
float HC_SR04_Read(void) {
    uint32_t start, duration;

    // Надсилаємо TRIG імпульс 10 мкс
    HAL_GPIO_WritePin(GPIO_TRIG_GPIO_Port, GPIO_TRIG_Pin, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(GPIO_TRIG_GPIO_Port, GPIO_TRIG_Pin, GPIO_PIN_RESET);

    // Чекаємо початку ECHO (HIGH)
    start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(GPIO_ECHO_GPIO_Port, GPIO_ECHO_Pin) == GPIO_PIN_RESET) {
        if ((DWT->CYCCNT - start) > 30000 * (SystemCoreClock / 1000000))
            return -1; // таймаут — датчик не відповідає
    }

    // Міряємо тривалість HIGH
    start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(GPIO_ECHO_GPIO_Port, GPIO_ECHO_Pin) == GPIO_PIN_SET) {
        if ((DWT->CYCCNT - start) > 30000 * (SystemCoreClock / 1000000))
            return -1; // таймаут — об'єкт занадто далеко
    }

    duration = (DWT->CYCCNT - start) / (SystemCoreClock / 1000000); // мкс
    return duration / 58.3f; // відстань у сантиметрах
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
extern "C" int main(void)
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
  MX_DMA_Init();
   MX_USART2_UART_Init();
   MX_USART3_UART_Init();   
   MX_TIM2_Init();
   MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
   HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
   HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  /* USER CODE END 2 */
    ESP_Init(&huart3);
    HAL_Delay(3000);
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  // DWT_Init();
  //printf("Hello STM32 debug!\r\n");
  //HAL_GPIO_WritePin(SR_ENABLE_GPIO_Port, SR_ENABLE_Pin, GPIO_PIN_RESET);
  //motor4.run(FORWARD);
   ESP_SendCommand("AT\r\n");
    if (ESP_WaitResponse("OK", 3000)) {
        printf("ESP живий!\r\n");
    } else {
        printf("ESP не відповідає!\r\n");
    }

    // ── Режим точки доступу ───────────────────
    ESP_SendCommand("AT+CWMODE=2\r\n");
    if (ESP_WaitResponse("OK", 2000)) {
        printf("AP режим OK\r\n");
    }

    // ── Налаштування WiFi мережі ──────────────
    ESP_SendCommand("AT+CWSAP=\"MyRobot\",\"12345678\",6,3\r\n");
    if (ESP_WaitResponse("OK", 3000)) {
        printf("WiFi мережа створена!\r\n");
    }

    // ── Запуск сервера ────────────────────────
    ESP_SendCommand("AT+CIPMUX=1\r\n");
    ESP_WaitResponse("OK", 1000);

    ESP_SendCommand("AT+CIPSERVER=1,80\r\n");
    if (ESP_WaitResponse("OK", 1000)) {
        printf("Сервер запущено на 192.168.4.1:80\r\n");
    }

  
  while (1)
  {
    if (esp_ready) {
        esp_ready = 0;
        printf("ESP buf: %s\r\n", esp_buf);
        // Перевіряємо чи це HTTP GET запит
        if (strstr((char*)esp_buf, "GET") != NULL) {
            
            // Витягуємо номер з'єднання (0,1,2...)
            // ESP шле: +IPD,0,len:GET /...
            char* ipd = strstr((char*)esp_buf, "+IPD,");
            char conn_id = '0';  // дефолт
            if (ipd != NULL) {
              conn_id = ipd[5];  // символ після "+IPD,"
            }
            
            // HTML відповідь
            const char* html = 
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: text/html\r\n"
            "Connection: close\r\n\r\n"
            "<style>body{display:flex;justify-content:center;align-items:center;min-height:100vh;margin:0;background:#1a3a1a}"
            "d{display:grid;grid-template-columns:repeat(3,auto);gap:8px}"
            "c{font-size:2rem;background:yellow;border-radius:10px;padding:8px 16px;cursor:pointer;user-select:none}"
            "e{visibility:hidden}</style>"
            "<d>"
            "<e></e><c onmousedown=\"f(1)\" onmouseup=\"f(0)\" ontouchstart=\"f(1)\" ontouchend=\"f(0)\">/\\</c><e></e>"
            "<c onmousedown=\"f(5)\" onmouseup=\"f(4)\" ontouchstart=\"f(5)\" ontouchend=\"f(4)\">&lt;</c><e>S</e><c onmousedown=\"f(7)\" onmouseup=\"f(6)\" ontouchstart=\"f(7)\" ontouchend=\"f(6)\">&gt;</c>"
            "<e></e><c onmousedown=\"f(3)\" onmouseup=\"f(2)\" ontouchstart=\"f(3)\" ontouchend=\"f(2)\">\\/</c><e></e>"
            "</d>"
            "<script>f=b=>fetch(`http://192.168.4.1/api?btn=${b}`)</script>";
            
            // Надсилаємо через AT+CIPSEND
            char cmd[128];
            sprintf(cmd, "AT+CIPSEND=%c,%d\r\n", conn_id, strlen(html));
            ESP_SendCommand(cmd);
            HAL_Delay(100);  // чекаємо ">"
            
            // Надсилаємо HTML
            HAL_UART_Transmit(&huart3, (uint8_t*)html, strlen(html), 2000);
            HAL_Delay(100);
            
            // Закриваємо з'єднання
            sprintf(cmd, "AT+CIPCLOSE=%c\r\n", conn_id);
            ESP_SendCommand(cmd);
            
            // Перевіряємо команду руху
            char* pos = strstr((char*)esp_buf, "GET /api?btn=");
            if (pos != NULL) {
                int btn = atoi(pos + 13); // +13 = довжина "GET /api?btn="
                switch (btn) {
                    case 0: printf("Стоп!\r\n");             break;
                    case 1: printf("Вперед натиснуто!\r\n"); break;
                    case 2: printf("Назад відпущено!\r\n");  break;
                    case 3: printf("Назад натиснуто!\r\n");  break;
                    case 4: printf("Ліво відпущено!\r\n");   break;
                    case 5: printf("Ліво натиснуто!\r\n");   break;
                    case 6: printf("Право відпущено!\r\n");  break;
                    case 7: printf("Право натиснуто!\r\n");  break;
                }
            }
        }
    }
	  /*/float distance = HC_SR04_Read();
	  HAL_Delay(100);

	  // Обмежуємо відстань від 0 до 50 см
	  if (distance < 0) distance = 0;
	  if (distance > 400) distance =400;

	  // Перетворюємо відстань в швидкість (0-255)
	  uint8_t speed = (uint8_t)(distance * 255.0f / 400.0f);
	  printf("Hello Nucleo! speed=%d\r\n", speed);

	  motor4.setSpeed(speed);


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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 249;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 255;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 50;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 0;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 65535;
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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}
/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD2_Pin|SR_LATCH_Pin|SR_CLOCK_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIO_TRIG_GPIO_Port, GPIO_TRIG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, SR_ENABLE_Pin|SR_DATA_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : TIM17_CH1_Pin */
  GPIO_InitStruct.Pin = TIM17_CH1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM17;
  HAL_GPIO_Init(TIM17_CH1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin SR_LATCH_Pin SR_CLOCK_Pin */
  GPIO_InitStruct.Pin = LD2_Pin|SR_LATCH_Pin|SR_CLOCK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : GPIO_ECHO_Pin */
  GPIO_InitStruct.Pin = GPIO_ECHO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIO_ECHO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : GPIO_TRIG_Pin */
  GPIO_InitStruct.Pin = GPIO_TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIO_TRIG_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SR_ENABLE_Pin SR_DATA_Pin */
  GPIO_InitStruct.Pin = SR_ENABLE_Pin|SR_DATA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
