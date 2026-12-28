#ifndef __CAN_DRIVER_H
#define __CAN_DRIVER_H

#include "main.h"

#define CAN_BASE_TELEMETRY_ID  0x200

// Jumper Pin Definitions for Node Hardware Addressing (3-bit -> 8 Nodes = 16 Sensors)
// PB1  = Address Bit 0 (Open = 0, GND = 1)
// PB10 = Address Bit 1 (Open = 0, GND = 1)
// PB11 = Address Bit 2 (Open = 0, GND = 1) [Optional for Nodes 5-8]
#define NODE_ADDR_BIT0_PIN   GPIO_PIN_1
#define NODE_ADDR_BIT0_PORT  GPIOB
#define NODE_ADDR_BIT1_PIN   GPIO_PIN_10
#define NODE_ADDR_BIT1_PORT  GPIOB
#define NODE_ADDR_BIT2_PIN   GPIO_PIN_11
#define NODE_ADDR_BIT2_PORT  GPIOB

/**
  * @brief  Initializes CAN Tx header structure, auto-detects Hardware Jumper Node ID, and starts CAN1.
  */
void CAN_Driver_Init(void);

/**
  * @brief  Returns the detected active CAN Telemetry ID (e.g. 0x200, 0x201, 0x202, 0x203).
  */
uint32_t CAN_Driver_GetNodeId(void);

/**
  * @brief  Returns the detected Node Number (1, 2, 3, or 4).
  */
uint8_t CAN_Driver_GetNodeNumber(void);

/**
  * @brief  Returns the logical Sensor 1 channel number for this node (Node 1 -> 1, Node 2 -> 3, etc.).
  */
uint8_t CAN_Driver_GetFirstSensorNum(void);

/**
  * @brief  Returns the logical Sensor 2 channel number for this node (Node 1 -> 2, Node 2 -> 4, etc.).
  */
uint8_t CAN_Driver_GetSecondSensorNum(void);

/**
  * @brief  Encodes dual-sensor temperatures and resistances into an 8-byte CAN frame and transmits it.
  * @param  t1 Temperature Sensor 1 in °C
  * @param  r1 Resistance Sensor 1 in Ohms
  * @param  t2 Temperature Sensor 2 in °C
  * @param  r2 Resistance Sensor 2 in Ohms
  * @retval HAL_StatusTypeDef HAL_OK on success, HAL_BUSY if mailboxes are full.
  */
HAL_StatusTypeDef CAN_Driver_SendTelemetry(float t1, float r1, float t2, float r2);

#endif /* __CAN_DRIVER_H */
