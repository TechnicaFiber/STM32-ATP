#include "can_driver.h"

extern CAN_HandleTypeDef hcan1;

static CAN_NodeTelemetry_t s_canNodes[CAN_MAX_NODES];

void CAN_Driver_Init(void)
{
    CAN_FilterTypeDef canFilter = {0};

    for (uint8_t i = 0; i < CAN_MAX_NODES; i++)
    {
        s_canNodes[i].tempA = -999.0f;
        s_canNodes[i].resA = 0.0f;
        s_canNodes[i].tempB = -999.0f;
        s_canNodes[i].resB = 0.0f;
        s_canNodes[i].lastRxTime = 0;
        s_canNodes[i].active = 0;
    }

    // Filter Bank 0: Mask mode accepting all standard telemetry frames (IDs 0x200..0x207) into FIFO0
    canFilter.FilterBank = 0;
    canFilter.FilterMode = CAN_FILTERMODE_IDMASK;
    canFilter.FilterScale = CAN_FILTERSCALE_32BIT;
    canFilter.FilterIdHigh = 0x0000;
    canFilter.FilterIdLow = 0x0000;
    canFilter.FilterMaskIdHigh = 0x0000;
    canFilter.FilterMaskIdLow = 0x0000;
    canFilter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    canFilter.FilterActivation = ENABLE;
    canFilter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &canFilter) != HAL_OK)
    {
        Error_Handler();
    }

    // Clear any pending overrun or FIFO flags
    if (hcan1.Instance != NULL)
    {
        SET_BIT(hcan1.Instance->RF0R, CAN_RF0R_FOVR0 | CAN_RF0R_FULL0);
    }

    if (HAL_CAN_Start(&hcan1) != HAL_OK)
    {
        // Fault-tolerant: will retry in CAN_Driver_ProcessRx
    }
}

int CAN_Driver_ProcessRx(void)
{
    CAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8];
    int count = 0;

    // 1. Clear FIFO 0 Overrun flag (FOVR0 locks hardware FIFO 0 if left set)
    if (hcan1.Instance != NULL && (hcan1.Instance->RF0R & CAN_RF0R_FOVR0))
    {
        SET_BIT(hcan1.Instance->RF0R, CAN_RF0R_FOVR0);
    }

    // 2. Auto-recover CAN from Error or Bus-Off state (must cycle MCR.INRQ to exit Bus-Off)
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
    }
    else if (HAL_CAN_GetState(&hcan1) == HAL_CAN_STATE_READY)
    {
        HAL_CAN_Start(&hcan1);
    }

    // 3. Drain all messages in FIFO 0 so multiple nodes never overwrite each other
    while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0)
    {
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK)
        {
            if (RxHeader.IDE == CAN_ID_STD && RxHeader.DLC >= 8 &&
                RxHeader.StdId >= CAN_BASE_TELEMETRY_ID &&
                RxHeader.StdId < (CAN_BASE_TELEMETRY_ID + CAN_MAX_NODES))
            {
                uint8_t nodeIdx = (uint8_t)(RxHeader.StdId - CAN_BASE_TELEMETRY_ID);

                int16_t t1_raw = (int16_t)(RxData[0] | (RxData[1] << 8));
                uint16_t r1_raw = (uint16_t)(RxData[2] | (RxData[3] << 8));
                int16_t t2_raw = (int16_t)(RxData[4] | (RxData[5] << 8));
                uint16_t r2_raw = (uint16_t)(RxData[6] | (RxData[7] << 8));

                s_canNodes[nodeIdx].tempA = (t1_raw == (int16_t)0x8000) ? -999.0f : (((float)t1_raw) / 100.0f);
                s_canNodes[nodeIdx].resA  = ((float)r1_raw) / 10.0f;
                s_canNodes[nodeIdx].tempB = (t2_raw == (int16_t)0x8000) ? -999.0f : (((float)t2_raw) / 100.0f);
                s_canNodes[nodeIdx].resB  = ((float)r2_raw) / 10.0f;
                s_canNodes[nodeIdx].lastRxTime = HAL_GetTick();
                s_canNodes[nodeIdx].active = 1;

                count++;
            }
        }
        else
        {
            break;
        }
    }

    return count;
}

const CAN_NodeTelemetry_t* CAN_Driver_GetNode(uint8_t nodeIdx)
{
    if (nodeIdx >= CAN_MAX_NODES) return NULL;
    return &s_canNodes[nodeIdx];
}

uint8_t CAN_Driver_IsNodeOnline(uint8_t nodeIdx)
{
    if (nodeIdx >= CAN_MAX_NODES || !s_canNodes[nodeIdx].active) return 0;
    return ((HAL_GetTick() - s_canNodes[nodeIdx].lastRxTime) < CAN_NODE_TIMEOUT_MS) ? 1 : 0;
}
