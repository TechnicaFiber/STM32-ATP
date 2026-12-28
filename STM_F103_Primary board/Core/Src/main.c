/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Hybrid Main Host for STM32F103
  *                   - Reads Local PT100 Sensor 1 via SPI1 (PA5/PA6/PA7, PB0 CS)
  *                   - Receives Remote PT100 Sensor 2 from Node via CAN (0x200)
  *                   - Serves FRCM Binary Protocol (0xAA 0x55) & Serial Telemetry
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can_driver.h"
#include "binary_protocol.h"
#include "pin_scanner.h"
#include "max31865.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan1;
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

uint8_t rxByte1;
uint8_t rxByte2;
uint8_t rxByte3;

volatile uint32_t g_debugRxCount1 = 0;
volatile uint32_t g_debugRxCount2 = 0;
volatile uint32_t g_debugRxCount3 = 0;

// Local Sensor on Main Board (SPI1: PA5/PA6/PA7, PB0 CS)
static MAX31865_t s_localSensor = { &hspi1, GPIOB, GPIO_PIN_0, MAX31865_WIRE_2WIRE };
volatile float liveTempC1 = -999.0f;
volatile float liveResR1  = 0.0f;

// Auto-discovery Port Registry: maps any connected sensors sequentially to ATP Ports 1..17
#define MAX_SENSOR_SLOTS (1U + CAN_MAX_NODES * 2U)
static uint8_t s_slotToPort[MAX_SENSOR_SLOTS]; // 0 = not discovered yet, 1..17 = ATP Port ID
static uint8_t s_portToSlot[MAX_SENSOR_SLOTS]; // 0xFF = unassigned, 0 = Main SPI1, 1..16 = CAN slots
static uint8_t s_discoveredCount = 0;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);

float GetSensorTemperature(uint8_t sensorId);
static uint8_t IsSensorTempValid(float t);
static float ReadPhysicalSlotTemp(uint8_t slot, uint8_t *pIsOnline);
static void UpdateSensorRegistry(void);

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock to 72 MHz using external 8 MHz HSE crystal */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_CAN1_Init();
  MX_SPI1_Init();

  /* Initialize Local PT100 Sensor (MAX31865 on SPI1) */
  MAX31865_Init(&s_localSensor);

  /* Initialize and start CAN1 receiver (Filter Bank 0, IDs 0x200 @ 250 kbps) */
  CAN_Driver_Init();

  /* Initialize Binary Protocol engine on all UART ports (huart1, huart2, huart3) */
  BinaryProtocol_Init(&huart1, &huart2, &huart3, GetSensorTemperature);

  /* Initialize auto-discovery sensor registry */
  for (uint8_t i = 0; i < MAX_SENSOR_SLOTS; i++)
  {
      s_slotToPort[i] = 0;
      s_portToSlot[i] = 0xFF;
  }
  s_discoveredCount = 0;

  /* Startup LED confirmation (200 ms flash on PC13) */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
  HAL_Delay(200);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /* Hardware Pin Health Diagnostic Scan on boot */
  PinScanner_Run(&huart1, &huart2, &huart3);

  /* Clear any transient glitches from pin scan, then arm UART RX interrupts */
  __HAL_UART_FLUSH_DRREGISTER(&huart1);
  __HAL_UART_FLUSH_DRREGISTER(&huart2);
  __HAL_UART_FLUSH_DRREGISTER(&huart3);
  HAL_UART_Receive_IT(&huart1, &rxByte1, 1);
  HAL_UART_Receive_IT(&huart2, &rxByte2, 1);
  HAL_UART_Receive_IT(&huart3, &rxByte3, 1);

  uint32_t lastLocalRead = 0;
  uint32_t lastStreamMsg = 0;

  /* Infinite loop */
  while (1)
  {
    uint32_t currentTick = HAL_GetTick();

    // 1. Read Local Sensor (Sensor 1) via SPI1 every 250 ms
    if ((currentTick - lastLocalRead) >= 250)
    {
        lastLocalRead = currentTick;
        float localT = MAX31865_ReadTemperature(&s_localSensor);
        liveTempC1 = localT;
        liveResR1  = s_localSensor.rtdResistance;
    }

    // 2. Drain all incoming CAN telemetry frames from Node Boards (IDs 0x200..0x207)
    CAN_Driver_ProcessRx();

    // 3. Auto-discover any newly connected local or CAN sensors into sequential ATP Ports 1..N
    UpdateSensorRegistry();

    // 4. Process Binary Protocol (0xAA 0x55, Checksum-16) - Immediate response to FRCM ATP
    BinaryProtocol_Process();

    // 5. Periodic Telemetry Stream (every 250 ms)
    if ((currentTick - lastStreamMsg) >= 250)
    {
        lastStreamMsg = currentTick;
        char uartDiagMsg[512];
        int pos = 0;

        if (s_discoveredCount == 0)
        {
            pos += snprintf(uartDiagMsg + pos, sizeof(uartDiagMsg) - pos,
                            "[Scanning Sensors...] Ports=0");
        }
        else
        {
            for (uint8_t p = 0; p < s_discoveredCount; p++)
            {
                uint8_t slot = s_portToSlot[p];
                uint8_t isOnline = 0;
                float temp = ReadPhysicalSlotTemp(slot, &isOnline);

                if (p > 0)
                {
                    pos += snprintf(uartDiagMsg + pos, sizeof(uartDiagMsg) - pos, " | ");
                }

                if (slot == 0)
                {
                    pos += snprintf(uartDiagMsg + pos, sizeof(uartDiagMsg) - pos, "[P%u Main:", (unsigned int)(p + 1));
                }
                else
                {
                    uint8_t nodeIdx = (uint8_t)((slot - 1U) / 2U);
                    char ch = ((slot - 1U) % 2U == 0U) ? 'A' : 'B';
                    pos += snprintf(uartDiagMsg + pos, sizeof(uartDiagMsg) - pos,
                                    "[P%u N%u-%c:", (unsigned int)(p + 1), (unsigned int)(nodeIdx + 1), ch);
                }

                if (!isOnline)
                {
                    pos += snprintf(uartDiagMsg + pos, sizeof(uartDiagMsg) - pos, " OFFLINE]");
                }
                else if (!IsSensorTempValid(temp))
                {
                    pos += snprintf(uartDiagMsg + pos, sizeof(uartDiagMsg) - pos, " FAULT]");
                }
                else
                {
                    pos += snprintf(uartDiagMsg + pos, sizeof(uartDiagMsg) - pos, " %.2fC]", temp);
                }

                if (pos >= (int)sizeof(uartDiagMsg) - 96) break;
            }
        }

        snprintf(uartDiagMsg + pos, sizeof(uartDiagMsg) - pos,
                 " | Ports=%u | RX: U2=%lu Pkt=%lu | CAN=0x%lx\r\n",
                 (unsigned int)s_discoveredCount,
                 (unsigned long)g_debugRxCount2,
                 (unsigned long)g_debugValidPackets,
                 (unsigned long)hcan1.Instance->ESR);

        // Stream to all UART ports whenever ATP binary protocol is not active
        if (!BinaryProtocol_IsActive())
        {
            HAL_UART_Transmit(&huart1, (uint8_t*)uartDiagMsg, (uint16_t)strlen(uartDiagMsg), 50);
            HAL_UART_Transmit(&huart2, (uint8_t*)uartDiagMsg, (uint16_t)strlen(uartDiagMsg), 50);
            HAL_UART_Transmit(&huart3, (uint8_t*)uartDiagMsg, (uint16_t)strlen(uartDiagMsg), 50);
        }
    }

    // 5. Unconditional UART Auto-recovery Watchdog (clears hardware flags and re-arms)
    if (huart1.RxState != HAL_UART_STATE_BUSY_RX)
    {
        volatile uint32_t sr = huart1.Instance->SR; volatile uint32_t dr = huart1.Instance->DR; (void)sr; (void)dr;
        __HAL_UART_CLEAR_OREFLAG(&huart1); __HAL_UART_CLEAR_FEFLAG(&huart1);
        __HAL_UART_CLEAR_NEFLAG(&huart1); __HAL_UART_CLEAR_PEFLAG(&huart1);
        huart1.ErrorCode = HAL_UART_ERROR_NONE; huart1.RxState = HAL_UART_STATE_READY;
        HAL_UART_Receive_IT(&huart1, &rxByte1, 1);
    }
    if (huart2.RxState != HAL_UART_STATE_BUSY_RX)
    {
        volatile uint32_t sr = huart2.Instance->SR; volatile uint32_t dr = huart2.Instance->DR; (void)sr; (void)dr;
        __HAL_UART_CLEAR_OREFLAG(&huart2); __HAL_UART_CLEAR_FEFLAG(&huart2);
        __HAL_UART_CLEAR_NEFLAG(&huart2); __HAL_UART_CLEAR_PEFLAG(&huart2);
        huart2.ErrorCode = HAL_UART_ERROR_NONE; huart2.RxState = HAL_UART_STATE_READY;
        HAL_UART_Receive_IT(&huart2, &rxByte2, 1);
    }
    if (huart3.RxState != HAL_UART_STATE_BUSY_RX)
    {
        volatile uint32_t sr = huart3.Instance->SR; volatile uint32_t dr = huart3.Instance->DR; (void)sr; (void)dr;
        __HAL_UART_CLEAR_OREFLAG(&huart3); __HAL_UART_CLEAR_FEFLAG(&huart3);
        __HAL_UART_CLEAR_NEFLAG(&huart3); __HAL_UART_CLEAR_PEFLAG(&huart3);
        huart3.ErrorCode = HAL_UART_ERROR_NONE; huart3.RxState = HAL_UART_STATE_READY;
        HAL_UART_Receive_IT(&huart3, &rxByte3, 1);
    }

    HAL_Delay(5); // Highly responsive 200 Hz processing loop
  }
}

/**
  * @brief System Clock Configuration (72 MHz from 8 MHz HSE)
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9; // 8 MHz * 9 = 72 MHz
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2; // 36 MHz
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1; // 72 MHz

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN1 Initialization Function (PB8 RX / PB9 TX @ 250 kbps)
  */
static void MX_CAN1_Init(void)
{
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 9;                       // 36 MHz APB1 / 9 = 4 MHz CAN clock
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_13TQ;             // 13 + 1 = 14 TQ
  hcan1.Init.TimeSeg2 = CAN_BS2_2TQ;              // 2 TQ -> Total 16 TQ -> 4 MHz / 16 = 250 kbps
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
}

/**
  * @brief SPI1 Initialization Function (PA5 SCK, PA6 MISO, PA7 MOSI)
  */
static void MX_SPI1_Init(void)
{
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;          // SPI Mode 1 / 3 for MAX31865
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32; // 72 MHz / 32 = 2.25 MHz
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART1 Initialization Function (PA9 TX, PA10 RX @ 115200 baud)
  */
static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function (PA2 TX, PA3 RX @ 115200 baud - Primary PC Host)
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART3 Initialization Function (PB10 TX, PB11 RX @ 115200 baud - Auxiliary)
  */
static void MX_USART3_UART_Init(void)
{
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function (PC13 onboard LED & PB0 Chip Select)
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure GPIO pin Output Level: PC13 HIGH (LED off initially) */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

  /* Configure GPIO pin : PC13 (LED) */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* Configure GPIO pin Output Level: PB0 HIGH (CS inactive initially) */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0, GPIO_PIN_SET);

  /* Configure GPIO pin : PB0 (Local Sensor CS) */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */
static uint8_t IsSensorTempValid(float t)
{
    return (t > -180.0f && t < 500.0f) ? 1U : 0U;
}

static float ReadPhysicalSlotTemp(uint8_t slot, uint8_t *pIsOnline)
{
    if (slot == 0)
    {
        if (pIsOnline) *pIsOnline = 1U;
        return liveTempC1;
    }

    if (slot < MAX_SENSOR_SLOTS)
    {
        uint8_t nodeIdx  = (uint8_t)((slot - 1U) / 2U);
        uint8_t isSecond = (uint8_t)((slot - 1U) % 2U);
        uint8_t online   = CAN_Driver_IsNodeOnline(nodeIdx);

        if (pIsOnline) *pIsOnline = online;
        if (!online) return -999.0f;

        const CAN_NodeTelemetry_t *node = CAN_Driver_GetNode(nodeIdx);
        return isSecond ? node->tempB : node->tempA;
    }

    if (pIsOnline) *pIsOnline = 0U;
    return -999.0f;
}

static void UpdateSensorRegistry(void)
{
    for (uint8_t slot = 0; slot < MAX_SENSOR_SLOTS; slot++)
    {
        if (s_slotToPort[slot] == 0U && s_discoveredCount < MAX_SENSOR_SLOTS)
        {
            uint8_t online = 0;
            float t = ReadPhysicalSlotTemp(slot, &online);
            if (online && IsSensorTempValid(t))
            {
                s_portToSlot[s_discoveredCount] = slot;
                s_discoveredCount++;
                s_slotToPort[slot] = s_discoveredCount; // 1-based ATP Port
            }
        }
    }
}

// Temperature query callback for the binary protocol engine:
// Dynamically serves whichever sensors are discovered into Ports 1..s_discoveredCount
float GetSensorTemperature(uint8_t sensorId)
{
    if (sensorId == 0 || sensorId > s_discoveredCount)
    {
        return -999.0f;
    }

    uint8_t slot = s_portToSlot[sensorId - 1U];
    uint8_t isOnline = 0;
    float t = ReadPhysicalSlotTemp(slot, &isOnline);

    if (!isOnline || !IsSensorTempValid(t))
    {
        return -999.0f; // Offline / fault sentinel (-99.00 C in ATP)
    }

    return t;
}

// UART RX Interrupt: feeds incoming bytes directly into the binary protocol state machine
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        g_debugRxCount1++;
        // Do not feed floating PA10 noise into protocol
        HAL_UART_Receive_IT(&huart1, &rxByte1, 1);
    }
    else if (huart->Instance == USART2)
    {
        g_debugRxCount2++;
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13); // Flash PC13 LED on every byte from PC
        BinaryProtocol_FeedByte(rxByte2);
        HAL_UART_Receive_IT(&huart2, &rxByte2, 1);
    }
    else if (huart->Instance == USART3)
    {
        g_debugRxCount3++;
        // Do not feed floating PB11 noise into protocol
        HAL_UART_Receive_IT(&huart3, &rxByte3, 1);
    }
}

// Automatically re-arm UART if framing error (FE), noise error (NE), or overrun (ORE) occurs
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        volatile uint32_t sr = huart1.Instance->SR;
        volatile uint32_t dr = huart1.Instance->DR;
        (void)sr; (void)dr;
        __HAL_UART_CLEAR_OREFLAG(&huart1);
        __HAL_UART_CLEAR_FEFLAG(&huart1);
        __HAL_UART_CLEAR_NEFLAG(&huart1);
        __HAL_UART_CLEAR_PEFLAG(&huart1);
        huart1.ErrorCode = HAL_UART_ERROR_NONE;
        huart1.RxState = HAL_UART_STATE_READY;
        HAL_UART_Receive_IT(&huart1, &rxByte1, 1);
    }
    else if (huart->Instance == USART2)
    {
        volatile uint32_t sr = huart2.Instance->SR;
        volatile uint32_t dr = huart2.Instance->DR;
        (void)sr; (void)dr;
        __HAL_UART_CLEAR_OREFLAG(&huart2);
        __HAL_UART_CLEAR_FEFLAG(&huart2);
        __HAL_UART_CLEAR_NEFLAG(&huart2);
        __HAL_UART_CLEAR_PEFLAG(&huart2);
        huart2.ErrorCode = HAL_UART_ERROR_NONE;
        huart2.RxState = HAL_UART_STATE_READY;
        HAL_UART_Receive_IT(&huart2, &rxByte2, 1);
    }
    else if (huart->Instance == USART3)
    {
        volatile uint32_t sr = huart3.Instance->SR;
        volatile uint32_t dr = huart3.Instance->DR;
        (void)sr; (void)dr;
        __HAL_UART_CLEAR_OREFLAG(&huart3);
        __HAL_UART_CLEAR_FEFLAG(&huart3);
        __HAL_UART_CLEAR_NEFLAG(&huart3);
        __HAL_UART_CLEAR_PEFLAG(&huart3);
        huart3.ErrorCode = HAL_UART_ERROR_NONE;
        huart3.RxState = HAL_UART_STATE_READY;
        HAL_UART_Receive_IT(&huart3, &rxByte3, 1);
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  */
void Error_Handler(void)
{
  /* Active visual diagnostic: rapid 10 Hz LED blink */
  while (1)
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    for (volatile int i = 0; i < 200000; i++);
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif /* USE_FULL_ASSERT */
