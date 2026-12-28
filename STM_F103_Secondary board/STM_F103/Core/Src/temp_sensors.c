#include "temp_sensors.h"

extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;

static MAX31865_t s_sensor1 = { &hspi1, GPIOB, GPIO_PIN_0, MAX31865_WIRE_2WIRE };
static MAX31865_t s_sensor2 = { &hspi2, GPIOB, GPIO_PIN_12, MAX31865_WIRE_2WIRE };

void TempSensors_Init(void)
{
    MAX31865_Init(&s_sensor1);
    MAX31865_Init(&s_sensor2);
}

void TempSensors_Read(float *pT1, float *pR1, float *pT2, float *pR2, uint8_t *s1Regs, uint8_t *s2Regs)
{
    float t1 = MAX31865_ReadTemperature(&s_sensor1);
    float t2 = MAX31865_ReadTemperature(&s_sensor2);

    if (pT1) *pT1 = t1;
    if (pR1) *pR1 = s_sensor1.rtdResistance;
    if (pT2) *pT2 = t2;
    if (pR2) *pR2 = s_sensor2.rtdResistance;

    uint8_t localRegs1[8] = {0};
    uint8_t localRegs2[8] = {0};
    MAX31865_ReadRegisters(&s_sensor1, 0x00, localRegs1, 8);
    MAX31865_ReadRegisters(&s_sensor2, 0x00, localRegs2, 8);

    if (s1Regs) {
        for (int i = 0; i < 8; i++) s1Regs[i] = localRegs1[i];
    }
    if (s2Regs) {
        for (int i = 0; i < 8; i++) s2Regs[i] = localRegs2[i];
    }

    // Hardware LED Diagnostic:
    // Green LED (PG13, LD3) = SOLID ON when SPI communication with at least 1 sensor is working
    // Red LED (PG14, LD4)   = SOLID ON when SPI communication fails on both sensors
    uint8_t spi1Ok = (localRegs1[0] != 0xFF && localRegs1[0] != 0x00 && (localRegs1[0] & 0x80)); // VBIAS bit set
    uint8_t spi2Ok = (localRegs2[0] != 0xFF && localRegs2[0] != 0x00 && (localRegs2[0] & 0x80));

#if defined(GPIOC) && defined(GPIO_PIN_13)
    if (spi1Ok || spi2Ok)
    {
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET); // Blue Pill LED ON (Active LOW)
    }
    else
    {
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);   // Blue Pill LED OFF
    }
#endif
}

MAX31865_t* TempSensors_GetSensor1(void)
{
    return &s_sensor1;
}

MAX31865_t* TempSensors_GetSensor2(void)
{
    return &s_sensor2;
}
