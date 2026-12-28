#include "pin_scanner.h"
#include <stdio.h>
#include <string.h>

static const PinToScan_t s_pinsToScan[] = {
    { "PB8",  GPIOB, GPIO_PIN_8,  "CAN_RX (Active Config Remap)",  0 },
    { "PB9",  GPIOB, GPIO_PIN_9,  "CAN_TX (Active Config Remap)",  0 },
    { "PA11", GPIOA, GPIO_PIN_11, "CAN_RX_ALT (Default CAN RX)",   0 },
    { "PA12", GPIOA, GPIO_PIN_12, "CAN_TX_ALT (Default CAN TX)",   0 },
    { "PA9",  GPIOA, GPIO_PIN_9,  "USART1_TX (To PC Serial Mon)",  1 },
    { "PA10", GPIOA, GPIO_PIN_10, "USART1_RX (From PC Serial Mon)", 0 },
    { "PA5",  GPIOA, GPIO_PIN_5,  "SPI1_SCK (To Sensor 1 S1)",     0 },
    { "PA6",  GPIOA, GPIO_PIN_6,  "SPI1_MISO (From Sensor 1 SDO)", 0 },
    { "PA7",  GPIOA, GPIO_PIN_7,  "SPI1_MOSI (To Sensor 1 SDI)",   0 },
    { "PB0",  GPIOB, GPIO_PIN_0,  "CS1 (Sensor 1 Chip Select)",    0 },
    { "PB13", GPIOB, GPIO_PIN_13, "SPI2_SCK (To Sensor 2 S2)",     0 },
    { "PB14", GPIOB, GPIO_PIN_14, "SPI2_MISO (From Sensor 2 SDO)", 0 },
    { "PB15", GPIOB, GPIO_PIN_15, "SPI2_MOSI (To Sensor 2 SDI)",   0 },
    { "PB12", GPIOB, GPIO_PIN_12, "CS2 (Sensor 2 Chip Select)",    0 }
};

#define SCAN_PIN_COUNT (sizeof(s_pinsToScan) / sizeof(s_pinsToScan[0]))

static void SendString(UART_HandleTypeDef *huart, const char *str)
{
    if (huart != NULL)
    {
        HAL_UART_Transmit(huart, (uint8_t*)str, (uint16_t)strlen(str), 200);
    }
}

static PinDiagnosticState_e Scan_Single_Pin(GPIO_TypeDef *port, uint16_t pin, uint8_t isTx)
{
    if (isTx)
    {
        return PIN_STATE_ACTIVE_TX;
    }

    // Save original GPIO registers (F1 uses CRL, CRH, ODR)
    uint32_t orig_crl = port->CRL;
    uint32_t orig_crh = port->CRH;
    uint32_t orig_odr = port->ODR;

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;

    // Test 1: Weak Pull-Down
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(port, &GPIO_InitStruct);
    HAL_Delay(3);
    uint8_t read_pd = HAL_GPIO_ReadPin(port, pin);

    // Test 2: Weak Pull-Up
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(port, &GPIO_InitStruct);
    HAL_Delay(3);
    uint8_t read_pu = HAL_GPIO_ReadPin(port, pin);

    // Restore original register state exactly
    port->CRL = orig_crl;
    port->CRH = orig_crh;
    port->ODR = orig_odr;

    if (read_pd == 1 && read_pu == 1) return PIN_STATE_TIED_TO_3V3;
    if (read_pd == 0 && read_pu == 0) return PIN_STATE_TIED_TO_GND;
    return PIN_STATE_FLOATING;
}

void PinScanner_Run(UART_HandleTypeDef *huart)
{
    const char banner[] =
        "\r\n========================================================================================\r\n"
        "                  STM32F103 (BLUE PILL) HARDWARE PIN HEALTH REPORT                      \r\n"
        "========================================================================================\r\n"
        "PIN   | EXPECTED ROLE                  | ELECTRICAL STATE    | DIAGNOSIS                \r\n"
        "------+--------------------------------+---------------------+--------------------------\r\n";
    SendString(huart, banner);

    char row[160];
    for (size_t i = 0; i < SCAN_PIN_COUNT; i++)
    {
        PinDiagnosticState_e state = Scan_Single_Pin(s_pinsToScan[i].port,
                                                     s_pinsToScan[i].pin,
                                                     s_pinsToScan[i].isTxOutput);

        const char *stateStr;
        const char *diagStr;

        switch (state)
        {
            case PIN_STATE_ACTIVE_TX:
                stateStr = "ACTIVE TRANSMITTER   ";
                diagStr  = "[OK] Active Serial Out";
                break;
            case PIN_STATE_TIED_TO_3V3:
                stateStr = "TIED TO 3.3V (HIGH)  ";
                diagStr  = "[OK] Connected & Idle";
                break;
            case PIN_STATE_TIED_TO_GND:
                stateStr = "TIED TO 0V (GND)     ";
                diagStr  = "[WARN] Grounded / Low";
                break;
            case PIN_STATE_FLOATING:
            default:
                stateStr = "FLOATING (OPEN)      ";
                diagStr  = "[FAIL] WIRE DISCONNECTED!";
                break;
        }

        snprintf(row, sizeof(row), "%-5s | %-30s | %s | %s\r\n",
                 s_pinsToScan[i].pinName,
                 s_pinsToScan[i].expectedRole,
                 stateStr,
                 diagStr);
        SendString(huart, row);
    }

    // Check for common CAN pin wiring confusion (PA11/PA12 vs PB8/PB9)
    PinDiagnosticState_e pb8_state  = Scan_Single_Pin(GPIOB, GPIO_PIN_8,  0);
    PinDiagnosticState_e pa11_state = Scan_Single_Pin(GPIOA, GPIO_PIN_11, 0);
    if ((pb8_state == PIN_STATE_FLOATING || pb8_state == PIN_STATE_TIED_TO_GND) &&
        (pa11_state == PIN_STATE_TIED_TO_3V3))
    {
        const char alertMsg[] =
            "\r\n"
            "****************************************************************************************\r\n"
            "  [CRITICAL PIN WARNING] CAN Transceiver detected on PA11 / PA12!\r\n"
            "  This firmware is configured for Remapped CAN pins: PB8 (RX) and PB9 (TX).\r\n"
            "  ACTION REQUIRED: Move Transceiver CRX -> PB8, and CTX -> PB9 on your Blue Pill!\r\n"
            "****************************************************************************************\r\n\r\n";
        SendString(huart, alertMsg);
    }

    const char footer[] =
        "========================================================================================\r\n"
        "Pin Scan Complete. Starting CAN Node Telemetry...\r\n\r\n";
    SendString(huart, footer);
}
