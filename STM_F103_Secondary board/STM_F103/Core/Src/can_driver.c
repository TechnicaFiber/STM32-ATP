#include "can_driver.h"

extern CAN_HandleTypeDef hcan;
#define hcan1 hcan

static CAN_TxHeaderTypeDef TxHeader;
static uint8_t s_can_started = 0;
static uint32_t s_activeCanId = CAN_BASE_TELEMETRY_ID;
static uint8_t s_nodeNumber = 1;

static void Detect_Hardware_NodeId(void)
{
    // Enable GPIOB peripheral clock
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Configure PB1 (Bit 0), PB10 (Bit 1), and PB11 (Bit 2) as Input with Pull-Up
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = NODE_ADDR_BIT0_PIN | NODE_ADDR_BIT1_PIN | NODE_ADDR_BIT2_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    // Brief settling delay for internal pull-ups (approx 40k ohm)
    for (volatile int i = 0; i < 2000; i++);

    // Active LOW jumper logic:
    // Pin OPEN (unconnected) -> Pulled HIGH to 3.3V by internal pull-up -> Bit = 0
    // Pin Grounded (jumper to GND) -> Reads LOW (0V) -> Bit = 1
    uint8_t bit0 = (HAL_GPIO_ReadPin(NODE_ADDR_BIT0_PORT, NODE_ADDR_BIT0_PIN) == GPIO_PIN_RESET) ? 1 : 0;
    uint8_t bit1 = (HAL_GPIO_ReadPin(NODE_ADDR_BIT1_PORT, NODE_ADDR_BIT1_PIN) == GPIO_PIN_RESET) ? 1 : 0;
    uint8_t bit2 = (HAL_GPIO_ReadPin(NODE_ADDR_BIT2_PORT, NODE_ADDR_BIT2_PIN) == GPIO_PIN_RESET) ? 1 : 0;

    uint8_t nodeIndex = (uint8_t)((bit2 << 2) | (bit1 << 1) | bit0); // 0..7 = Node 1..8 (0x200..0x207)
    s_nodeNumber = nodeIndex + 1;
    s_activeCanId = CAN_BASE_TELEMETRY_ID + nodeIndex;
}

uint32_t CAN_Driver_GetNodeId(void)
{
    return s_activeCanId;
}

uint8_t CAN_Driver_GetNodeNumber(void)
{
    return s_nodeNumber;
}

uint8_t CAN_Driver_GetFirstSensorNum(void)
{
    // Matches MainSTM_F103 ATP Port mapping: Port 1 = Main Local, Node 1 = Ports 2 & 3, Node 2 = Ports 4 & 5...
    return (uint8_t)((s_nodeNumber - 1) * 2 + 2);
}

uint8_t CAN_Driver_GetSecondSensorNum(void)
{
    return (uint8_t)((s_nodeNumber - 1) * 2 + 3);
}

void CAN_Driver_Init(void)
{
    // 1. Detect dynamic node address from jumpers
    Detect_Hardware_NodeId();

    // 2. Setup CAN Tx Header with dynamically determined StdId
    TxHeader.StdId = s_activeCanId;
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 8;
    TxHeader.TransmitGlobalTime = DISABLE;

    HAL_StatusTypeDef status = HAL_CAN_Start(&hcan1);
    if (status == HAL_OK)
    {
        s_can_started = 1;
    }
    else
    {
        s_can_started = 0;
    }
}

HAL_StatusTypeDef CAN_Driver_SendTelemetry(float t1, float r1, float t2, float r2)
{
    uint8_t TxData[8] = {0};
    uint32_t TxMailbox;

    // Auto-recover from Error or Bus-Off state (must cycle MCR.INRQ to exit Bus-Off)
    if (HAL_CAN_GetState(&hcan1) == HAL_CAN_STATE_ERROR ||
        (hcan1.Instance != NULL && (hcan1.Instance->ESR & CAN_ESR_BOFF)))
    {
        if (hcan1.Instance != NULL)
        {
            SET_BIT(hcan1.Instance->MCR, CAN_MCR_INRQ);
            uint32_t t0 = HAL_GetTick();
            while ((hcan1.Instance->MSR & CAN_MSR_INAK) == 0U && (HAL_GetTick() - t0) < 10U);
        }
        hcan1.State = HAL_CAN_STATE_READY;
        hcan1.ErrorCode = HAL_CAN_ERROR_NONE;
        HAL_CAN_Start(&hcan1);
        s_can_started = 1;
    }
    else if (!s_can_started)
    {
        if (HAL_CAN_Start(&hcan1) == HAL_OK)
        {
            s_can_started = 1;
        }
        else
        {
            return HAL_ERROR;
        }
    }

    // Encode Sensor A Temp (scaled x100, int16_t, -999.00 -> 0x8000 sentinel)
    int16_t t1_encoded = (t1 <= -500.0f) ? (int16_t)0x8000 : (int16_t)(t1 * 100.0f);
    // Encode Sensor A Resistance (scaled x10, uint16_t)
    uint16_t r1_encoded = (r1 > 0.0f) ? (uint16_t)(r1 * 10.0f) : 0;

    // Encode Sensor B Temp (scaled x100, int16_t, -999.00 -> 0x8000 sentinel)
    int16_t t2_encoded = (t2 <= -500.0f) ? (int16_t)0x8000 : (int16_t)(t2 * 100.0f);
    // Encode Sensor B Resistance (scaled x10, uint16_t)
    uint16_t r2_encoded = (r2 > 0.0f) ? (uint16_t)(r2 * 10.0f) : 0;

    TxData[0] = (uint8_t)(t1_encoded & 0xFF);
    TxData[1] = (uint8_t)((t1_encoded >> 8) & 0xFF);
    TxData[2] = (uint8_t)(r1_encoded & 0xFF);
    TxData[3] = (uint8_t)((r1_encoded >> 8) & 0xFF);

    TxData[4] = (uint8_t)(t2_encoded & 0xFF);
    TxData[5] = (uint8_t)((t2_encoded >> 8) & 0xFF);
    TxData[6] = (uint8_t)(r2_encoded & 0xFF);
    TxData[7] = (uint8_t)((r2_encoded >> 8) & 0xFF);

    // If all mailboxes are occupied, abort pending frames so fresh live telemetry can be sent
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0)
    {
        HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX0);
        HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX1);
        HAL_CAN_AbortTxRequest(&hcan1, CAN_TX_MAILBOX2);
        uint32_t t0 = HAL_GetTick();
        while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0 && (HAL_GetTick() - t0) < 2U);
    }

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0)
    {
        return HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox);
    }

    return HAL_BUSY;
}
