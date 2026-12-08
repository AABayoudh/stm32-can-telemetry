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
#include <stdlib.h>   // rand()
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ID_ENGINE   0x100   // RPM + coolant temperature
#define ID_MOTION   0x200   // Speed + fuel level
#define ID_ELEC     0x300   // Battery voltage + outside temperature

#define ID_DHT_REQUEST  0x050   // Received from the F746: "please read the DHT11"
#define ID_DHT_RESP     0x400   // Sent to the F746: humidity, temperature, status

#define DHT_SELF_TEST   0       // 1 = the F407 requests a read itself every 5 s (no F746 needed)
                                // 0 = real operation (only the F746's request triggers a read)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

TIM_HandleTypeDef htim6;

/* USER CODE BEGIN PV */

uint32_t TxMailbox;          // Filled by HAL: which of the 3 hardware mailboxes was used
uint32_t txOkCount = 0;      // Number of frames sent AND acknowledged (used by the green LED)

// ---- Simulated sensor values ----
uint16_t rpm        = 800;   // Engine speed (rpm)
uint8_t  coolant    = 85;    // Coolant temperature (°C)
uint16_t speed      = 0;     // Vehicle speed (km/h)
uint8_t  fuel       = 70;    // Fuel level (%)
uint16_t battery_dV = 126;   // Battery voltage in 0.1 V units (126 = 12.6 V)
int8_t   outsideT   = 22;    // Outside temperature (°C, can be negative)


volatile uint8_t dhtRequested = 0;   // Set by the CAN interrupt, cleared by the main loop
uint32_t requestCount = 0;           // Number of requests received (Live Expressions)
uint32_t lastCycleTick = 0;          // Time of the last periodic cycle
uint32_t lastDhtTick = 0;            // Time of the last real sensor read
uint32_t lastSelfTestTick = 0;       // Only used by the self test
uint8_t  dhtHum = 0;                 // Last humidity (%)
uint8_t  dhtTemp = 0;                // Last temperature (°C)
uint8_t  dhtStatus = 0xFF;           // 0xFF = never read; 0 OK; 1 no answer; 2 checksum
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM6_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Builds the header for the given ID and queues the frame in a free mailbox.
// Returns HAL_OK if the frame was queued, otherwise HAL_ERROR.
static HAL_StatusTypeDef CAN_SendFrame(uint32_t id, uint8_t *data, uint8_t dlc)
{
    CAN_TxHeaderTypeDef header;
    header.StdId = id;                 // 11-bit identifier of this frame
    header.ExtId = 0;                  // Unused with standard IDs
    header.IDE   = CAN_ID_STD;         // Standard (11-bit) ID
    header.RTR   = CAN_RTR_DATA;       // Data frame
    header.DLC   = dlc;                // Number of data bytes
    header.TransmitGlobalTime = DISABLE;

    return HAL_CAN_AddTxMessage(&hcan1, &header, data, &TxMailbox);
}

// Measures how long (in µs) the DHT11 line stays at "level".
// Returns 0xFFFF if it takes longer than timeout_us (sensor missing or too slow).
static uint32_t DHT_PulseWidth(GPIO_PinState level, uint32_t timeout_us)
{
    __HAL_TIM_SET_COUNTER(&htim6, 0);                         // Restart the 1 µs counter
    while (HAL_GPIO_ReadPin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin) == level)
    {
        if (__HAL_TIM_GET_COUNTER(&htim6) > timeout_us) return 0xFFFF;
    }
    return __HAL_TIM_GET_COUNTER(&htim6);                     // Duration of the pulse
}

// Reads the 40 data bits. Returns 0 if OK, 1 on timeout.
static uint8_t DHT11_ReadBits(uint8_t b[5])
{
    // Sensor answer: the line goes LOW for ~80 µs, then HIGH for ~80 µs
    if (DHT_PulseWidth(GPIO_PIN_SET,   100) == 0xFFFF) return 1;  // Wait for the sensor to pull low
    if (DHT_PulseWidth(GPIO_PIN_RESET, 120) == 0xFFFF) return 1;  // Low phase (~80 µs)
    if (DHT_PulseWidth(GPIO_PIN_SET,   120) == 0xFFFF) return 1;  // High phase (~80 µs)

    // 40 bits: each one = ~50 µs LOW, then HIGH for ~27 µs (bit 0) or ~70 µs (bit 1)
    for (int i = 0; i < 40; i++)
    {
        if (DHT_PulseWidth(GPIO_PIN_RESET, 100) == 0xFFFF) return 1;  // The 50 µs low separator
        uint32_t w = DHT_PulseWidth(GPIO_PIN_SET, 120);               // Width of the high pulse
        if (w == 0xFFFF) return 1;

        b[i / 8] <<= 1;                  // Make room for the new bit (MSB first)
        if (w > 40) b[i / 8] |= 1;       // Longer than 40 µs = bit 1, otherwise bit 0
    }
    return 0;
}

// Full read: returns 0 OK, 1 no answer, 2 checksum error
static uint8_t DHT11_Read(uint8_t *hum, uint8_t *temp)
{
    uint8_t b[5] = {0};   // 5 bytes: hum int, hum dec, temp int, temp dec, checksum

    // Start signal: the MCU pulls the line LOW for at least 18 ms
    HAL_GPIO_WritePin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin, GPIO_PIN_RESET);
    HAL_Delay(20);                       // Uses SysTick, so interrupts must still be enabled here

    // The next ~5 ms are timing-critical: block the interrupts so nothing disturbs the measure
    __disable_irq();
    HAL_GPIO_WritePin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin, GPIO_PIN_SET);  // Release the line
    uint8_t st = DHT11_ReadBits(b);
    __enable_irq();

    if (st != 0) return 1;                                   // No answer or timeout
    if ((uint8_t)(b[0] + b[1] + b[2] + b[3]) != b[4]) return 2;  // Checksum = sum of the 4 data bytes

    *hum  = b[0];     // The DHT11 has no decimals: b[1] and b[3] are always 0
    *temp = b[2];
    return 0;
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
  MX_CAN1_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */

  // Start the 1 MHz timer used for microsecond measures
  HAL_TIM_Base_Start(&htim6);

  // ---- Reception filter: accept ONLY the request ID 0x050 ----
  CAN_FilterTypeDef canFilter;
  canFilter.FilterBank  = 0;
  canFilter.FilterMode  = CAN_FILTERMODE_IDLIST;     // List of exact IDs
  canFilter.FilterScale = CAN_FILTERSCALE_16BIT;     // 4 slots of 11-bit IDs per bank

  // 0x050 << 5 = 0x0A00. We have only one ID, so we repeat it in the 4 slots
  // (a slot left at 0 would accept the ID 0x000)
  canFilter.FilterIdHigh     = ID_DHT_REQUEST << 5;
  canFilter.FilterIdLow      = ID_DHT_REQUEST << 5;
  canFilter.FilterMaskIdHigh = ID_DHT_REQUEST << 5;  // In list mode this is a 3rd ID, not a mask
  canFilter.FilterMaskIdLow  = ID_DHT_REQUEST << 5;
  canFilter.FilterFIFOAssignment = CAN_RX_FIFO0;
  canFilter.FilterActivation     = ENABLE;
  canFilter.SlaveStartFilterBank = 14;
  if (HAL_CAN_ConfigFilter(&hcan1, &canFilter) != HAL_OK)
  {
      HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  // Start the CAN peripheral (after the filter is configured)
  if (HAL_CAN_Start(&hcan1) != HAL_OK)
  {
      HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  // Two interrupts at once: "a TX mailbox finished" and "a message is pending in FIFO 0"
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
  {
      HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_SET);
      Error_Handler();
  }

  HAL_GPIO_WritePin(LED_BLUE_GPIO_Port, LED_BLUE_Pin, GPIO_PIN_SET);   // Blue = CAN started

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  if ((HAL_GetTick() - lastCycleTick) >= 1000)
	  {
	      lastCycleTick = HAL_GetTick();

	      rpm        = 800 + (rand() % 5200);
	      coolant    = 80  + (rand() % 21);
	      speed      = rand() % 181;
	      fuel       = rand() % 101;
	      battery_dV = 118 + (rand() % 20);
	      outsideT   = (int8_t)((rand() % 51) - 10);

	      uint8_t data[3];
	      uint8_t error = 0;

	      data[0] = rpm >> 8;  data[1] = rpm & 0xFF;  data[2] = coolant;
	      if (CAN_SendFrame(ID_ENGINE, data, 3) != HAL_OK) error = 1;
	      HAL_Delay(5);

	      data[0] = speed >> 8;  data[1] = speed & 0xFF;  data[2] = fuel;
	      if (CAN_SendFrame(ID_MOTION, data, 3) != HAL_OK) error = 1;
	      HAL_Delay(5);

	      data[0] = battery_dV >> 8;  data[1] = battery_dV & 0xFF;  data[2] = (uint8_t)outsideT;
	      if (CAN_SendFrame(ID_ELEC, data, 3) != HAL_OK) error = 1;

	      HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, error ? GPIO_PIN_SET : GPIO_PIN_RESET);
	  }

	  #if DHT_SELF_TEST
	  // ===== Test only: the F407 plays the F746's role and requests a read every 5 s =====
	  if ((HAL_GetTick() - lastSelfTestTick) >= 5000)
	  {
	      lastSelfTestTick = HAL_GetTick();
	      requestCount++;
	      dhtRequested = 1;
	  }
	  #endif

	  // ===== B) On-demand DHT11 read (triggered by the request frame) =====
	  if (dhtRequested)
	  {
	      dhtRequested = 0;

	      // The DHT11 needs at least 1 s between two reads: otherwise we reuse the last values
	      if (dhtStatus == 0xFF || (HAL_GetTick() - lastDhtTick) >= 1100)
	      {
	          dhtStatus = DHT11_Read(&dhtHum, &dhtTemp);
	          lastDhtTick = HAL_GetTick();
	      }

	      // Response frame 0x400: humidity, temperature, status (0 if the read failed)
	      uint8_t resp[3];
	      resp[0] = (dhtStatus == 0) ? dhtHum  : 0;
	      resp[1] = (dhtStatus == 0) ? dhtTemp : 0;
	      resp[2] = dhtStatus;
	      if (CAN_SendFrame(ID_DHT_RESP, resp, 3) != HAL_OK)
	          HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_SET);   // No free mailbox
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
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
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
  * @brief CAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 6;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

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
  htim6.Init.Prescaler = 83;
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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DHT11_DATA_GPIO_Port, DHT11_DATA_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, LED_GREEN_Pin|LED_ORANGE_Pin|LED_RED_Pin|LED_BLUE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : DHT11_DATA_Pin */
  GPIO_InitStruct.Pin = DHT11_DATA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(DHT11_DATA_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LED_GREEN_Pin LED_ORANGE_Pin LED_RED_Pin LED_BLUE_Pin */
  GPIO_InitStruct.Pin = LED_GREEN_Pin|LED_ORANGE_Pin|LED_RED_Pin|LED_BLUE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// All three mailbox callbacks do the same thing, so they share one function.
static void TxFrameAcknowledged(void)
{
    txOkCount++;
    // 3 frames per cycle: toggling on every frame would look irregular,
    // so the green LED toggles once per 3 acknowledged frames = once per cycle.
    if (txOkCount % 3 == 0)
    {
        HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
    }
}

// Called by HAL when a frame was transmitted AND acknowledged (mailboxes 0, 1, 2)
void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) { TxFrameAcknowledged(); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) { TxFrameAcknowledged(); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) { TxFrameAcknowledged(); }

// Called if a transmission was aborted -> red LED ON (mailboxes 0, 1, 2)
void HAL_CAN_TxMailbox0AbortCallback(CAN_HandleTypeDef *hcan) { HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_SET); }
void HAL_CAN_TxMailbox1AbortCallback(CAN_HandleTypeDef *hcan) { HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_SET); }
void HAL_CAN_TxMailbox2AbortCallback(CAN_HandleTypeDef *hcan) { HAL_GPIO_WritePin(LED_RED_GPIO_Port, LED_RED_Pin, GPIO_PIN_SET); }

// Called when a frame that passed the filter is in FIFO 0 (only ID 0x050 can get here)
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t d[8];

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, d) != HAL_OK) return;

        if (rxHeader.StdId == ID_DHT_REQUEST && rxHeader.DLC >= 1 && d[0] == 0x01)
        {
            requestCount++;
            dhtRequested = 1;                                        // The main loop does the read
            HAL_GPIO_TogglePin(LED_ORANGE_GPIO_Port, LED_ORANGE_Pin); // Orange toggles = request received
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
