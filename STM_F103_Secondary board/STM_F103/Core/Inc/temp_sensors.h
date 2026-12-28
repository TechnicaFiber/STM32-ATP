#ifndef __TEMP_SENSORS_H
#define __TEMP_SENSORS_H

#include "main.h"
#include "max31865.h"

/**
  * @brief  Initializes Sensor 1 (SPI1, PB0) and Sensor 2 (SPI2, PB12).
  */
void TempSensors_Init(void);

/**
  * @brief  Reads temperatures from both MAX31865 sensors, evaluates register health,
  *         and updates Green (PG13) / Red (PG14) diagnostic LEDs.
  * @param  pT1 Output pointer for Sensor 1 temperature in °C
  * @param  pR1 Output pointer for Sensor 1 resistance in Ohms
  * @param  pT2 Output pointer for Sensor 2 temperature in °C
  * @param  pR2 Output pointer for Sensor 2 resistance in Ohms
  * @param  s1Regs Optional 8-byte array pointer to receive Sensor 1 registers (or NULL)
  * @param  s2Regs Optional 8-byte array pointer to receive Sensor 2 registers (or NULL)
  */
void TempSensors_Read(float *pT1, float *pR1, float *pT2, float *pR2, uint8_t *s1Regs, uint8_t *s2Regs);

/**
  * @brief  Returns pointer to sensor 1 handle structure.
  */
MAX31865_t* TempSensors_GetSensor1(void);

/**
  * @brief  Returns pointer to sensor 2 handle structure.
  */
MAX31865_t* TempSensors_GetSensor2(void);

#endif /* __TEMP_SENSORS_H */
