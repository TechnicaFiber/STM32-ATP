#include "max31865.h"

volatile uint8_t debugRx0 = 0;
volatile uint8_t debugRx1 = 0;
volatile uint8_t debugRtdMsb = 0;
volatile uint8_t debugRtdLsb = 0;
volatile uint16_t debugRawRtd = 0;
volatile uint16_t debugAdcCode = 0;
volatile float debugRtdResistance = 0.0f;
volatile uint8_t debugFaultReg = 0;

static void MAX31865_CS_Low(MAX31865_t *max)
{
    HAL_GPIO_WritePin(max->csPort, max->csPin, GPIO_PIN_RESET);
}

static void MAX31865_CS_High(MAX31865_t *max)
{
    HAL_GPIO_WritePin(max->csPort, max->csPin, GPIO_PIN_SET);
}

/**
  * @brief Write a single register to MAX31865 using SPI
  */
void MAX31865_WriteRegister(MAX31865_t *max, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = { (uint8_t)(reg | 0x80), value };

    __HAL_SPI_CLEAR_OVRFLAG(max->hspi);
    MAX31865_CS_Low(max);
    HAL_SPI_Transmit(max->hspi, buf, 2, 50);
    MAX31865_CS_High(max);
}

/**
  * @brief Read a single register from MAX31865 using SPI
  */
uint8_t MAX31865_ReadRegister(MAX31865_t *max, uint8_t reg)
{
    uint8_t txBuf[2] = { (uint8_t)(reg & 0x7F), 0x00 };
    uint8_t rxBuf[2] = { 0, 0 };

    __HAL_SPI_CLEAR_OVRFLAG(max->hspi);
    MAX31865_CS_Low(max);
    HAL_SPI_TransmitReceive(max->hspi, txBuf, rxBuf, 2, 50);
    MAX31865_CS_High(max);

    return rxBuf[1];
}

/**
  * @brief Read multiple sequential registers from MAX31865 using SPI
  */
void MAX31865_ReadRegisters(MAX31865_t *max, uint8_t startReg, uint8_t *pData, uint8_t count)
{
    if (count > 8) count = 8;

    uint8_t txBuf[9] = {0};
    uint8_t rxBuf[9] = {0};

    txBuf[0] = (startReg & 0x7F);

    __HAL_SPI_CLEAR_OVRFLAG(max->hspi);
    MAX31865_CS_Low(max);
    HAL_SPI_TransmitReceive(max->hspi, txBuf, rxBuf, count + 1, 50);
    MAX31865_CS_High(max);

    for (uint8_t i = 0; i < count; i++)
    {
        pData[i] = rxBuf[i + 1];
    }
}

/**
  * @brief Read Fault Status Register (0x07)
  */
uint8_t MAX31865_ReadFault(MAX31865_t *max)
{
    return MAX31865_ReadRegister(max, MAX31865_REG_FAULT_STATUS);
}

/**
  * @brief Clear Fault Status Register using MAX31865 configuration register
  */
void MAX31865_ClearFault(MAX31865_t *max)
{
    uint8_t config = MAX31865_CONFIG_VBIAS | MAX31865_CONFIG_MODE_AUTO | max->wireConfig | MAX31865_CONFIG_FAULT_CLR;
    MAX31865_WriteRegister(max, MAX31865_REG_CONFIG, config);
}

/**
  * @brief Initialize MAX31865 with VBIAS settling and Auto Conversion Mode
  */
void MAX31865_Init(MAX31865_t *max)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Pin = max->csPin;
    HAL_GPIO_Init(max->csPort, &GPIO_InitStruct);

    MAX31865_CS_High(max);
    HAL_Delay(10);

    // Step 1: Enable VBIAS first to charge input filter capacitors
    MAX31865_WriteRegister(max, MAX31865_REG_CONFIG, MAX31865_CONFIG_VBIAS | max->wireConfig);
    HAL_Delay(10); // 10ms settling time for input capacitor charging

    // Step 2: Enable Auto Conversion Mode + VBIAS + Wire Mode + Clear Faults
    uint8_t config = MAX31865_CONFIG_VBIAS | 
                     MAX31865_CONFIG_MODE_AUTO | 
                     max->wireConfig |
                     MAX31865_CONFIG_FAULT_CLR;

    MAX31865_WriteRegister(max, MAX31865_REG_CONFIG, config);
    HAL_Delay(65);
}

/**
  * @brief Read RTD temperature in °C using Callendar-Van Dusen equation
  */
float MAX31865_ReadTemperature(MAX31865_t *max)
{
    uint8_t regs[8] = {0};
    MAX31865_ReadRegisters(max, MAX31865_REG_CONFIG, regs, 8);

    max->configReg = regs[0];
    max->rtdMsb    = regs[1];
    max->rtdLsb    = regs[2];
    max->faultReg  = regs[7];

    if (max->configReg == 0xFF || max->configReg == 0x00 || (max->configReg & MAX31865_CONFIG_VBIAS) == 0)
    {
        if ((HAL_GetTick() - max->lastInitAttempt) > 2000)
        {
            max->lastInitAttempt = HAL_GetTick();
            MAX31865_Init(max);
        }
        return -999.0f;
    }

    uint16_t rawADC = ((uint16_t)max->rtdMsb << 8) | max->rtdLsb;
    max->rawADC = rawADC;

    uint8_t faultBit = rawADC & 0x0001;
    uint16_t adcCode = rawADC >> 1;
    max->adcCode = adcCode;

    if (faultBit != 0 || max->faultReg != 0)
    {
        MAX31865_ClearFault(max);
    }

    float rRtd = ((float)adcCode * MAX31865_RREF) / 32768.0f;
    max->rtdResistance = rRtd;

    const float A = 3.9083e-3f;
    const float B = -5.775e-7f;
    const float C = -4.183e-12f;

    float tempC = 0.0f;

    if (rRtd >= MAX31865_R0)
    {
        float discriminant = (A * A) - (4.0f * B * (1.0f - (rRtd / MAX31865_R0)));
        if (discriminant < 0.0f)
        {
            return -999.0f;
        }
        tempC = (-A + sqrtf(discriminant)) / (2.0f * B);
    }
    else
    {
        float discriminant = (A * A) - (4.0f * B * (1.0f - (rRtd / MAX31865_R0)));
        if (discriminant < 0.0f)
        {
            return -999.0f;
        }
        tempC = (-A + sqrtf(discriminant)) / (2.0f * B);

        for (int i = 0; i < 4; i++)
        {
            float t2 = tempC * tempC;
            float t3 = t2 * tempC;
            float f = MAX31865_R0 * (1.0f + A * tempC + B * t2 + C * (tempC - 100.0f) * t3) - rRtd;
            float f_prime = MAX31865_R0 * (A + 2.0f * B * tempC + C * (4.0f * t3 - 300.0f * t2));
            if (fabsf(f_prime) < 1e-9f) break;
            tempC = tempC - (f / f_prime);
        }
    }

    return tempC;
}
