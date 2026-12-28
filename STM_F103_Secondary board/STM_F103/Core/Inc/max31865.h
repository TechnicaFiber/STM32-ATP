#ifndef __MAX31865_H
#define __MAX31865_H

#include "main.h"
#include <math.h>

/* MAX31865 Register Addresses */
#define MAX31865_REG_CONFIG         0x00
#define MAX31865_REG_RTD_MSB        0x01
#define MAX31865_REG_RTD_LSB        0x02
#define MAX31865_REG_HIGH_FAULT_MSB 0x03
#define MAX31865_REG_HIGH_FAULT_LSB 0x04
#define MAX31865_REG_LOW_FAULT_MSB  0x05
#define MAX31865_REG_LOW_FAULT_LSB  0x06
#define MAX31865_REG_FAULT_STATUS   0x07

/* MAX31865 Configuration Bitmasks */
#define MAX31865_CONFIG_VBIAS       (1 << 7)
#define MAX31865_CONFIG_MODE_AUTO   (1 << 6)
#define MAX31865_CONFIG_1SHOT       (1 << 5)
#define MAX31865_CONFIG_3WIRE       (1 << 4) // Bit 4 = 1 for 3-Wire PT100 mode (0x10)
#define MAX31865_CONFIG_FAULT_CLR   (1 << 1)
#define MAX31865_CONFIG_50HZ        (1 << 0)

/* Reference Resistor & PT100 Constants */
#define MAX31865_RREF               430.0f  // 430 Ohm reference resistor on 7SEMI module
#define MAX31865_R0                 100.0f  // PT100 nominal resistance at 0°C

/* Sensor Wiring Configuration */
#define MAX31865_WIRE_2WIRE         0x00
#define MAX31865_WIRE_3WIRE         0x10  // MAX31865_CONFIG_3WIRE
#define MAX31865_WIRE_CONFIG        0x00

/* Multi-Sensor Object Handle Structure */
typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef      *csPort;
    uint16_t           csPin;
    uint8_t            wireConfig; // 0x00 for 2/4-wire, 0x10 for 3-wire
    uint8_t            configReg;
    uint8_t            faultReg;
    uint8_t            rtdMsb;
    uint8_t            rtdLsb;
    uint16_t           rawADC;
    uint16_t           adcCode;
    float              rtdResistance;
    uint32_t           lastInitAttempt;
} MAX31865_t;

/* Function Prototypes */
void MAX31865_Init(MAX31865_t *max);
void MAX31865_WriteRegister(MAX31865_t *max, uint8_t reg, uint8_t value);
uint8_t MAX31865_ReadRegister(MAX31865_t *max, uint8_t reg);
void MAX31865_ReadRegisters(MAX31865_t *max, uint8_t startReg, uint8_t *pData, uint8_t count);
uint8_t MAX31865_ReadFault(MAX31865_t *max);
void MAX31865_ClearFault(MAX31865_t *max);
float MAX31865_ReadTemperature(MAX31865_t *max);

#endif /* __MAX31865_H */
