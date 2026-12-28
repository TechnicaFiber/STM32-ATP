#ifndef __BINARY_PROTOCOL_H
#define __BINARY_PROTOCOL_H

#include "main.h"

/* Protocol Framing Identifiers */
#define PROTOCOL_START_BYTE_1       0xAA
#define PROTOCOL_START_BYTE_2       0x55
#define PROTOCOL_END_BYTE_1         0x55
#define PROTOCOL_END_BYTE_2         0xAA

/* Message Type Command Codes */
#define MSG_TEMP_REQUEST            0x01
#define MSG_TEMP_RESPONSE           0x02
#define MSG_START_PERIODIC          0x03
#define MSG_PERIODIC_DATA           0x04
#define MSG_STOP_PERIODIC           0x05

/* Limits & Timing */
#define PROTOCOL_MAX_SENSORS        17    // 1 Local (Port 1) + up to 16 CAN sensors (Ports 2..17)
#define PROTOCOL_INTERVAL_MS        100   // 10 Hz streaming rate (100 ms)

/* Callback function signature to query temperature by sensor ID */
typedef float (*Protocol_GetTemp_cb)(uint8_t sensorId);

/**
  * @brief  Initializes the binary protocol engine.
  * @param  huart1 Pointer to UART1 handle (or NULL).
  * @param  huart2 Pointer to UART2 handle (or NULL).
  * @param  huart3 Pointer to UART3 handle (or NULL).
  * @param  tempCallback Pointer to function returning live float temperature for sensor ID.
  */
void BinaryProtocol_Init(UART_HandleTypeDef *huart1, 
                         UART_HandleTypeDef *huart2, 
                         UART_HandleTypeDef *huart3, 
                         Protocol_GetTemp_cb tempCallback);

extern volatile uint32_t g_debugValidPackets;

/**
  * @brief  Feeds a received byte from UART RX interrupt into the protocol buffer.
  * @param  byte Incoming byte.
  */
void BinaryProtocol_FeedByte(uint8_t byte);

/**
  * @brief  Main protocol processing engine.
  *         Must be called repeatedly in the main while(1) loop.
  *         Handles packet framing, checksum validation, command execution,
  *         and periodic streaming timer.
  */
void BinaryProtocol_Process(void);

/**
  * @brief  Checks if the binary protocol is actively communicating with PC host.
  * @retval 1 if active (packet received recently or streaming), 0 if idle.
  */
uint8_t BinaryProtocol_IsActive(void);

/**
  * @brief  Calculates 16-bit additive checksum for protocol verification.
  * @param  data Pointer to byte array.
  * @param  length Number of bytes.
  * @retval 16-bit checksum value.
  */
uint16_t BinaryProtocol_CalculateChecksum(uint8_t *data, uint16_t length);

/**
  * @brief  Sends a formatted binary temperature packet to connected UART(s).
  * @param  messageType MSG_TEMP_RESPONSE or MSG_PERIODIC_DATA.
  * @param  sensorIds Array of sensor IDs.
  * @param  sensorCount Number of sensor IDs.
  */
void BinaryProtocol_SendTemperaturePacket(uint8_t messageType, uint8_t *sensorIds, uint8_t sensorCount);

#endif /* __BINARY_PROTOCOL_H */
