#ifndef __CAN_DRIVER_H
#define __CAN_DRIVER_H

#include "main.h"

#define CAN_BASE_TELEMETRY_ID   0x200U
#define CAN_MAX_NODES           8U      // Supports IDs 0x200..0x207 (up to 16 remote CAN sensors)
#define CAN_NODE_TIMEOUT_MS     2000U

typedef struct
{
    float    tempA;
    float    resA;
    float    tempB;
    float    resB;
    uint32_t lastRxTime;
    uint8_t  active;
} CAN_NodeTelemetry_t;

/**
  * @brief  Initializes CAN filter bank (accepts 0x200..0x207+) and starts CAN1 on STM32F103 Gateway.
  */
void CAN_Driver_Init(void);

/**
  * @brief  Drains CAN Rx FIFO0 and updates telemetry for all reporting CAN nodes (0x200..0x207).
  * @retval Number of valid telemetry frames processed during this call.
  */
int CAN_Driver_ProcessRx(void);

/**
  * @brief  Returns pointer to cached telemetry for node index (0 = 0x200 .. 7 = 0x207), or NULL.
  */
const CAN_NodeTelemetry_t* CAN_Driver_GetNode(uint8_t nodeIdx);

/**
  * @brief  Returns 1 if the given CAN node has reported within CAN_NODE_TIMEOUT_MS.
  */
uint8_t CAN_Driver_IsNodeOnline(uint8_t nodeIdx);

#endif /* __CAN_DRIVER_H */
