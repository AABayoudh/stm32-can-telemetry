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
#include "lwip.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>        // snprintf()
#include <string.h>
#include "lwip/udp.h"     // UDP raw API
#include "lwip/pbuf.h"    // packet buffers
#include "lwip/ip_addr.h" // IP address macros
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

// Latest decoded values of every sensor, filled by the CAN interrupt
// and read by the main loop. The CAN database is the one defined in Part 4.
typedef struct
{
    uint16_t rpm;            // From 0x100, bytes 0-1 (big-endian)
    uint8_t  coolant;        // From 0x100, byte 2 (°C)
    uint16_t speed;          // From 0x200, bytes 0-1 (km/h)
    uint8_t  fuel;           // From 0x200, byte 2 (%)
    uint16_t battery_dV;     // From 0x300, bytes 0-1 (0.1 V units)
    int8_t   outsideT;       // From 0x300, byte 2 (°C, signed)
    uint32_t cnt[3];         // Frames received per ID (0 = engine, 1 = motion, 2 = elec)
    uint32_t lastTick[3];    // HAL_GetTick() of the last frame per ID (to detect lost frames)
} SensorData_t;


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define ETH_TEST_ONLY   0      // 1 = test Ethernet alone (no CAN, sends "Hello"); 0 = real operation

#define ID_ENGINE       0x100  // Must match the transmitter
#define ID_MOTION       0x200
#define ID_ELEC         0x300

#define IDX_ENGINE      0      // Index of each ID in cnt[] and lastTick[]
#define IDX_MOTION      1
#define IDX_ELEC        2

#define DEST_IP0        192    // Raspberry Pi address: 192.168.50.1
#define DEST_IP1        168
#define DEST_IP2        50
#define DEST_IP3        1
#define UDP_PORT        5005   // The Python script will listen on this port
#define SEND_PERIOD_MS  1000   // One UDP packet per second
#define SENSOR_TIMEOUT_MS 2000 // A sensor frame older than this counts as "lost"

#define ID_DHT_REQUEST  0x050   // Sent to the F407: "read the DHT11" (must match the F407)
#define ID_DHT_RESP     0x400   // Received from the F407: humidity, temperature, status
#define UDP_CMD_PORT    5006    // The F746 listens here for commands coming from the Pi

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;

/* USER CODE BEGIN PV */

SensorData_t sensors;            // Global, so it starts at zero
uint32_t canBadCount = 0;        // Frames that were too short or could not be read

struct udp_pcb *udpPcb;          // LwIP UDP "socket"
ip_addr_t destIp;                // Raspberry's address
uint32_t lastSendTick = 0;       // Time of the last UDP send
uint32_t txPacketCount = 0;      // Number of UDP packets handed to LwIP
err_t    lastUdpErr = ERR_OK;    // Last LwIP return code (watch it in Live Expressions)

struct udp_pcb *udpCmdPcb;          // Second UDP "socket", used only to LISTEN for commands
volatile uint8_t dhtCmdPending = 0; // Set when the command "DHT" arrives, cleared once the CAN request is sent
uint32_t cmdCount = 0;              // UDP commands received (Live Expressions)
uint32_t canReqSentCount = 0;       // CAN request frames successfully queued
uint32_t canReqFailCount = 0;       // CAN request frames that could not be queued

// Last DHT11 response, written by the CAN interrupt, read by the main loop
volatile uint8_t dhtNew = 0;        // 1 = a new response arrived and is not yet forwarded
volatile uint8_t dhtHum = 0;        // Humidity (%)
volatile uint8_t dhtTemp = 0;       // Temperature (°C)
volatile uint8_t dhtStatus = 0xFF;  // 0 OK, 1 no answer from the sensor, 2 checksum error, 0xFF never received
uint32_t dhtRespCount = 0;          // Responses received (Live Expressions)

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// Copies a text message into a LwIP packet buffer and sends it to the Raspberry.
// Note: ERR_OK means "handed to the network driver", not "received by the Pi" (UDP has no ACK).
static err_t UDP_Send(const char *msg, uint16_t len)
{
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM); // Allocate a buffer of len bytes
    if (p == NULL) return ERR_MEM;                              // Out of memory

    pbuf_take(p, msg, len);                                     // Copy the message into the buffer
    err_t e = udp_sendto(udpPcb, p, &destIp, UDP_PORT);         // Send to Pi:5005
    pbuf_free(p);                                               // The buffer is no longer needed
    return e;
}

// Builds the header and queues one CAN frame in a free mailbox (same function as on the F407)
static HAL_StatusTypeDef CAN_SendFrame(uint32_t id, uint8_t *data, uint8_t dlc)
{
    CAN_TxHeaderTypeDef header;
    uint32_t mailbox;                  // Filled by HAL, not used afterwards
    header.StdId = id;                 // 11-bit identifier
    header.ExtId = 0;
    header.IDE   = CAN_ID_STD;         // Standard ID
    header.RTR   = CAN_RTR_DATA;       // Data frame
    header.DLC   = dlc;                // Number of bytes
    header.TransmitGlobalTime = DISABLE;
    return HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox);
}

// Called by LwIP each time a UDP packet arrives on port 5006.
// It runs in the main loop (inside MX_LWIP_Process), not in an interrupt.
static void UDP_CmdReceived(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                            const ip_addr_t *addr, u16_t port)
{
    if (p != NULL)
    {
        // The payload is NOT null-terminated, so we compare exactly 3 bytes with memcmp
        if (p->len >= 3 && memcmp(p->payload, "DHT", 3) == 0)
        {
            cmdCount++;
            dhtCmdPending = 1;   // The main loop sends the CAN request
        }
        pbuf_free(p);            // We own the buffer: we must free it, otherwise LwIP leaks memory
    }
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
  MX_LWIP_Init();
  /* USER CODE BEGIN 2 */

  // ================= UDP setup (after MX_LWIP_Init) =================
  udpPcb = udp_new();                                  // Create a UDP "socket"
  IP4_ADDR(&destIp, DEST_IP0, DEST_IP1, DEST_IP2, DEST_IP3); // Destination = Raspberry
  if (udpPcb == NULL) Error_Handler();                 // Not enough memory

  // ---- Second UDP "socket": listens for commands from the Pi ----
  udpCmdPcb = udp_new();
  if (udpCmdPcb == NULL) Error_Handler();
  if (udp_bind(udpCmdPcb, IP_ADDR_ANY, UDP_CMD_PORT) != ERR_OK) Error_Handler(); // Listen on port 5006
  udp_recv(udpCmdPcb, UDP_CmdReceived, NULL);   // Call UDP_CmdReceived for each incoming packet

  #if (ETH_TEST_ONLY == 0)
  // ================= CAN setup (skipped in Ethernet test mode) =================
  // With no transceiver or bus, HAL_CAN_Start could time out, so we skip it in the test.

  CAN_FilterTypeDef canFilter;

  // LIST mode: instead of "ID + mask", we list the exact IDs we accept.
  // 16-bit scale: one filter bank holds FOUR 11-bit IDs.
  canFilter.FilterBank  = 0;
  canFilter.FilterMode  = CAN_FILTERMODE_IDLIST;
  canFilter.FilterScale = CAN_FILTERSCALE_16BIT;

  // In 16-bit scale the 11-bit ID sits in bits 15..5, so each ID is shifted left by 5.
  // Bits 4 (RTR) and 3 (IDE) stay 0: only standard DATA frames match.
  canFilter.FilterIdHigh     = ID_ENGINE << 5;   // ID #1: 0x100
  canFilter.FilterIdLow      = ID_MOTION << 5;   // ID #2: 0x200
  canFilter.FilterMaskIdHigh = ID_ELEC   << 5;   // ID #3: 0x300 (in list mode this field holds an ID, not a mask)
  canFilter.FilterMaskIdLow  = ID_DHT_RESP << 5;   // Slot 4: 0x400 -> 0x8000 (new)

  canFilter.FilterFIFOAssignment = CAN_RX_FIFO0; // Accepted frames go to FIFO 0
  canFilter.FilterActivation     = ENABLE;
  canFilter.SlaveStartFilterBank = 14;           // Harmless on this chip

  if (HAL_CAN_ConfigFilter(&hcan1, &canFilter) != HAL_OK) Error_Handler();
  if (HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
  if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) Error_Handler();
  #endif

  // Startup indicator: LED on for 1 s = initialization OK
  // (we can't use HAL_Delay-based blocking for long, but 1 s at startup is fine)
  HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_SET);
  HAL_Delay(1000);
  HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  MX_LWIP_Process();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  // Non-blocking 1 s timer: compare with the system tick instead of delaying
	    if ((HAL_GetTick() - lastSendTick) >= SEND_PERIOD_MS)
	    {
	        lastSendTick = HAL_GetTick();

	        char buf[200];   // Message buffer
	        int  len;        // Message length

	  #if ETH_TEST_ONLY
	        // ---- TEST MODE: a plain text message, nothing to do with CAN ----
	        len = snprintf(buf, sizeof(buf), "Hello from F7 #%lu\n", (unsigned long)txPacketCount);
	  #else
	        // ---- Take a consistent snapshot (the CAN interrupt could change data mid-copy) ----
	        SensorData_t s;
	        __disable_irq();
	        s = sensors;
	        __enable_irq();

	        // can_ok = 1 only if all 3 frames have been received AND are recent
	        uint32_t now = HAL_GetTick();
	        uint8_t canOk = 1;
	        for (int i = 0; i < 3; i++)
	        {
	            if (s.cnt[i] == 0 || (now - s.lastTick[i]) > SENSOR_TIMEOUT_MS) canOk = 0;
	        }

	        // ---- Build one JSON line. Battery is printed as X.Y without using floats ----
	        len = snprintf(buf, sizeof(buf),
	            "{\"rpm\":%u,\"coolant\":%u,\"speed\":%u,\"fuel\":%u,"
	            "\"battery\":%u.%u,\"outside\":%d,\"can_ok\":%u,"
	            "\"frames\":[%lu,%lu,%lu]}\n",
	            (unsigned)s.rpm, (unsigned)s.coolant, (unsigned)s.speed, (unsigned)s.fuel,
	            (unsigned)(s.battery_dV / 10), (unsigned)(s.battery_dV % 10),
	            (int)s.outsideT, (unsigned)canOk,
	            (unsigned long)s.cnt[0], (unsigned long)s.cnt[1], (unsigned long)s.cnt[2]);
	  #endif

	        lastUdpErr = UDP_Send(buf, (uint16_t)len);   // Send to the Raspberry
	        txPacketCount++;

	        if (lastUdpErr == ERR_OK)
	            HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);  // LED toggles = packet handed to the network
	    }

	    // ... existing "if ((HAL_GetTick() - lastSendTick) >= SEND_PERIOD_MS) { ... }" stays above ...

	#if (ETH_TEST_ONLY == 0)
	    // ===== B) A "DHT" command arrived by UDP: send the CAN request to the F407 =====
	    if (dhtCmdPending)
	    {
	        dhtCmdPending = 0;
	        uint8_t req[1] = { 0x01 };                 // 0x01 = "read the DHT11"
	        if (CAN_SendFrame(ID_DHT_REQUEST, req, 1) == HAL_OK)
	            canReqSentCount++;
	        else
	            canReqFailCount++;                     // No free mailbox: the F407 isn't acknowledging
	    }
	#endif

	    // ===== C) A DHT11 response arrived by CAN: forward it to the Pi =====
	    if (dhtNew)
	    {
	        // Consistent snapshot: the CAN interrupt writes these variables
	        uint8_t h, t, st;
	        __disable_irq();
	        h = dhtHum;  t = dhtTemp;  st = dhtStatus;
	        dhtNew = 0;
	        __enable_irq();

	        char buf2[100];
	        int len2 = snprintf(buf2, sizeof(buf2),
	            "{\"dht\":{\"humidity\":%u,\"temperature\":%u,\"status\":%u}}\n",
	            (unsigned)h, (unsigned)t, (unsigned)st);
	        UDP_Send(buf2, (uint16_t)len2);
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
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 432;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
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
  hcan1.Init.TimeSeg1 = CAN_BS1_15TQ;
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
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOI_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_GREEN_Pin */
  GPIO_InitStruct.Pin = LED_GREEN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GREEN_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

// Called automatically when a frame that passed the filter is in FIFO 0
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rxHeader;   // ID, DLC... of the received frame
    uint8_t d[8];                   // Payload

    // Read ALL pending frames (the 3 frames arrive a few ms apart)
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, d) != HAL_OK)
        {
            canBadCount++;          // Read failed
            return;
        }

        if (rxHeader.DLC < 3)       // All our frames have 3 data bytes
        {
            canBadCount++;
            continue;
        }

        switch (rxHeader.StdId)
        {
            case ID_ENGINE:
                sensors.rpm     = ((uint16_t)d[0] << 8) | d[1];   // Big-endian, same as the transmitter
                sensors.coolant = d[2];
                sensors.cnt[IDX_ENGINE]++;
                sensors.lastTick[IDX_ENGINE] = HAL_GetTick();
                break;

            case ID_MOTION:
                sensors.speed   = ((uint16_t)d[0] << 8) | d[1];
                sensors.fuel    = d[2];
                sensors.cnt[IDX_MOTION]++;
                sensors.lastTick[IDX_MOTION] = HAL_GetTick();
                break;

            case ID_ELEC:
                sensors.battery_dV = ((uint16_t)d[0] << 8) | d[1];
                sensors.outsideT   = (int8_t)d[2];                // Back to a signed value
                sensors.cnt[IDX_ELEC]++;
                sensors.lastTick[IDX_ELEC] = HAL_GetTick();
                break;

            case ID_DHT_RESP:                  // Response from the F407
                            dhtHum    = d[0];              // Byte 0: humidity (%)
                            dhtTemp   = d[1];              // Byte 1: temperature (°C)
                            dhtStatus = d[2];              // Byte 2: 0 OK / 1 no answer / 2 checksum
                            dhtRespCount++;
                            dhtNew = 1;                    // The main loop forwards it by UDP
                            break;

            default:
                canBadCount++;      // Should never happen because of the filter
                break;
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
	  HAL_GPIO_TogglePin(LED_GREEN_GPIO_Port, LED_GREEN_Pin);
	       // HAL_Delay() can't be used here, because interrupts are disabled and SysTick stops.
	       // This busy-wait gives a fast blink of roughly 0.1 s.
	       for (volatile uint32_t i = 0; i < 2000000; i++);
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
