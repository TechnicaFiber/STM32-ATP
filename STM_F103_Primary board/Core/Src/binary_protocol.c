#include "binary_protocol.h"
#include <string.h>
#include <stdlib.h>

static UART_HandleTypeDef *s_huart1 = NULL;
static UART_HandleTypeDef *s_huart2 = NULL;
static UART_HandleTypeDef *s_huart3 = NULL;
static Protocol_GetTemp_cb s_getTempCallback = NULL;

volatile uint32_t g_debugValidPackets = 0;

static uint8_t s_rxBuffer[256];
static volatile uint16_t s_rxIndex = 0;

static uint8_t s_periodicEnabled = 0;
static uint8_t s_periodicSensorIds[PROTOCOL_MAX_SENSORS];
static uint8_t s_periodicSensorCount = 0;
static uint32_t s_lastPeriodicTime = 0;
static volatile uint32_t s_lastBinaryTrafficTime = 0;
static volatile uint32_t s_lastByteTime = 0;

void BinaryProtocol_Init(UART_HandleTypeDef *huart1, 
                         UART_HandleTypeDef *huart2, 
                         UART_HandleTypeDef *huart3, 
                         Protocol_GetTemp_cb tempCallback)
{
    s_huart1 = huart1;
    s_huart2 = huart2;
    s_huart3 = huart3;
    s_getTempCallback = tempCallback;
    s_rxIndex = 0;
    s_periodicEnabled = 0;
    s_periodicSensorCount = 0;
    s_lastPeriodicTime = 0;
    s_lastBinaryTrafficTime = 0;
    s_lastByteTime = 0;
    g_debugValidPackets = 0;
}

uint8_t BinaryProtocol_IsActive(void)
{
    if (s_periodicEnabled) return 1;
    return ((HAL_GetTick() - s_lastBinaryTrafficTime) < 10000) ? 1 : 0;
}

void BinaryProtocol_FeedByte(uint8_t byte)
{
    s_lastBinaryTrafficTime = HAL_GetTick();
    s_lastByteTime = HAL_GetTick();

    if (s_rxIndex < sizeof(s_rxBuffer) - 1)
    {
        s_rxBuffer[s_rxIndex++] = byte;
    }
    else
    {
        s_rxIndex = 0; // Prevent buffer overrun
    }
}

uint16_t BinaryProtocol_CalculateChecksum(uint8_t *data, uint16_t length)
{
    uint16_t sum = 0;
    for (uint16_t i = 0; i < length; i++)
    {
        sum += data[i];
    }
    return sum;
}

void BinaryProtocol_SendTemperaturePacket(uint8_t messageType, uint8_t *sensorIds, uint8_t sensorCount)
{
    if (sensorCount > PROTOCOL_MAX_SENSORS || s_getTempCallback == NULL) return;

    uint8_t packet[96];
    uint16_t packetLength = 10 + (3 * sensorCount);
    uint16_t index = 0;

    // Header (0xAA 0x55)
    packet[index++] = PROTOCOL_START_BYTE_1;
    packet[index++] = PROTOCOL_START_BYTE_2;

    // Message Type
    packet[index++] = messageType;

    // Length (Big Endian)
    packet[index++] = (packetLength >> 8) & 0xFF;
    packet[index++] = packetLength & 0xFF;

    // Sensor Count
    packet[index++] = sensorCount;

    // Sensor Data Records (ID + Temp*100)
    for (uint8_t i = 0; i < sensorCount; i++)
    {
        uint8_t sensorId = sensorIds[i];
        float temperature = s_getTempCallback(sensorId);
        if (temperature < -100.0f) temperature = -99.0f; // Clamp fault code to -99.00°C
        if (temperature > 500.0f) temperature = 500.0f;
        int16_t rawTemperature = (int16_t)(temperature * 100.0f);

        packet[index++] = sensorId;
        packet[index++] = (rawTemperature >> 8) & 0xFF;
        packet[index++] = rawTemperature & 0xFF;
    }

    // Checksum-16
    uint16_t checksum = BinaryProtocol_CalculateChecksum(&packet[2], packetLength - 6);
    packet[index++] = (checksum >> 8) & 0xFF;
    packet[index++] = checksum & 0xFF;

    // Footer (0x55 0xAA)
    packet[index++] = PROTOCOL_END_BYTE_1;
    packet[index++] = PROTOCOL_END_BYTE_2;

    // Transmit over configured UART interfaces - Primary PC (huart2) FIRST
    if (s_huart2 != NULL)
    {
        uint32_t waitStart = HAL_GetTick();
        while (s_huart2->gState != HAL_UART_STATE_READY && (HAL_GetTick() - waitStart) < 50);
        HAL_UART_Transmit(s_huart2, packet, packetLength, 100);
    }
    if (s_huart3 != NULL)
    {
        uint32_t waitStart = HAL_GetTick();
        while (s_huart3->gState != HAL_UART_STATE_READY && (HAL_GetTick() - waitStart) < 50);
        HAL_UART_Transmit(s_huart3, packet, packetLength, 100);
    }
    if (s_huart1 != NULL)
    {
        uint32_t waitStart = HAL_GetTick();
        while (s_huart1->gState != HAL_UART_STATE_READY && (HAL_GetTick() - waitStart) < 50);
        HAL_UART_Transmit(s_huart1, packet, packetLength, 100);
    }
}

void BinaryProtocol_Process(void)
{
    // Inter-byte timeout: If an incomplete frame stalls for > 150ms, flush buffer
    if (s_rxIndex > 0 && (HAL_GetTick() - s_lastByteTime) > 150)
    {
        __disable_irq();
        s_rxIndex = 0;
        __enable_irq();
        return;
    }

    // 1. Align buffer header to Start Bytes 0xAA 0x55
    while (s_rxIndex >= 2 && (s_rxBuffer[0] != PROTOCOL_START_BYTE_1 || s_rxBuffer[1] != PROTOCOL_START_BYTE_2))
    {
        __disable_irq();
        memmove(s_rxBuffer, &s_rxBuffer[1], s_rxIndex - 1);
        s_rxIndex--;
        __enable_irq();
    }

    // Need at least 5 bytes to read declared packet length
    if (s_rxIndex >= 5)
    {
        // Read declared total packet length (Big Endian)
        uint16_t packetLength = ((uint16_t)s_rxBuffer[3] << 8) | s_rxBuffer[4];

        // Validate length range (A valid ATP command packet is between 10 and 64 bytes)
        if (packetLength < 10 || packetLength > 64)
        {
            __disable_irq();
            memmove(s_rxBuffer, &s_rxBuffer[1], s_rxIndex - 1);
            s_rxIndex--;
            __enable_irq();
        }
        else if (s_rxIndex >= packetLength)
        {
            // Verify End Bytes (0x55 0xAA)
            if (s_rxBuffer[packetLength - 2] != PROTOCOL_END_BYTE_1 || s_rxBuffer[packetLength - 1] != PROTOCOL_END_BYTE_2)
            {
                __disable_irq();
                memmove(s_rxBuffer, &s_rxBuffer[1], s_rxIndex - 1);
                s_rxIndex--;
                __enable_irq();
            }
            else
            {
                // Validate Checksum-16
                uint16_t receivedChecksum = ((uint16_t)s_rxBuffer[packetLength - 4] << 8) | s_rxBuffer[packetLength - 3];
                uint16_t calculatedChecksum = BinaryProtocol_CalculateChecksum(&s_rxBuffer[2], packetLength - 6);

                if (receivedChecksum == calculatedChecksum)
                {
                    // Update active traffic timestamp
                    s_lastBinaryTrafficTime = HAL_GetTick();
                    g_debugValidPackets++;

                    // Visual confirmation: Toggle onboard Blue Pill LED (PC13)
                    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

                    uint8_t messageType = s_rxBuffer[2];
                    uint8_t sensorCount = s_rxBuffer[5];

                    if (sensorCount <= PROTOCOL_MAX_SENSORS && (uint16_t)(10 + sensorCount) <= packetLength)
                    {
                        if (messageType == MSG_TEMP_REQUEST)
                        {
                            uint8_t sensorIds[PROTOCOL_MAX_SENSORS];
                            for (uint8_t i = 0; i < sensorCount; i++)
                            {
                                sensorIds[i] = s_rxBuffer[6 + i];
                            }
                            BinaryProtocol_SendTemperaturePacket(MSG_TEMP_RESPONSE, sensorIds, sensorCount);
                        }
                        else if (messageType == MSG_START_PERIODIC)
                        {
                            s_periodicSensorCount = sensorCount;
                            for (uint8_t i = 0; i < sensorCount; i++)
                            {
                                s_periodicSensorIds[i] = s_rxBuffer[6 + i];
                            }
                            s_periodicEnabled = 1;
                            s_lastPeriodicTime = HAL_GetTick();
                        }
                        else if (messageType == MSG_STOP_PERIODIC)
                        {
                            s_periodicEnabled = 0;
                        }
                    }

                    // Remove processed packet from buffer safely
                    __disable_irq();
                    if (s_rxIndex > packetLength)
                    {
                        memmove(s_rxBuffer, &s_rxBuffer[packetLength], s_rxIndex - packetLength);
                        s_rxIndex -= packetLength;
                    }
                    else
                    {
                        s_rxIndex = 0;
                    }
                    __enable_irq();
                }
                else
                {
                    __disable_irq();
                    memmove(s_rxBuffer, &s_rxBuffer[1], s_rxIndex - 1);
                    s_rxIndex--;
                    __enable_irq();
                }
            }
        }
    }

    // 2. Periodic Stream Engine (MSG_PERIODIC_DATA @ 10 Hz / 100 ms)
    if (s_periodicEnabled)
    {
        if ((HAL_GetTick() - s_lastPeriodicTime) >= PROTOCOL_INTERVAL_MS)
        {
            s_lastPeriodicTime = HAL_GetTick();
            BinaryProtocol_SendTemperaturePacket(MSG_PERIODIC_DATA, s_periodicSensorIds, s_periodicSensorCount);
        }
    }
}
