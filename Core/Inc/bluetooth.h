#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include "main.h"

typedef enum
{
    CAR_STOP = 0,
    CAR_FORWARD,
    CAR_BACKWARD,
    CAR_LEFT,
    CAR_RIGHT
} CarDirection_t;

void Bluetooth_Init(UART_HandleTypeDef *huart);
void Bluetooth_RxCallback(UART_HandleTypeDef *huart);
void Bluetooth_Process(void);

CarDirection_t Bluetooth_GetDirection(void);

#endif