#ifndef __PIN_SCANNER_H
#define __PIN_SCANNER_H

#include "main.h"

typedef enum {
    PIN_STATE_FLOATING = 0,    // Wire is disconnected / Open circuit
    PIN_STATE_TIED_TO_GND,     // Shorted to 0V / Grounded
    PIN_STATE_TIED_TO_3V3,     // Healthy: Driven by external device or pulled to 3.3V
    PIN_STATE_ACTIVE_TX        // Active transmitter pin (transmitting banner)
} PinDiagnosticState_e;

typedef struct {
    const char   *pinName;
    GPIO_TypeDef *port;
    uint16_t      pin;
    const char   *expectedRole;
    uint8_t       isTxOutput;
} PinToScan_t;

/**
 * @brief Scans all critical hardware pins on STM32F103 and prints an electrical health report.
 * @param huart UART handle (e.g. &huart1) for serial output
 */
void PinScanner_Run(UART_HandleTypeDef *huart);

#endif /* __PIN_SCANNER_H */
