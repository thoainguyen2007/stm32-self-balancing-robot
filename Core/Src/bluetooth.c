#include "bluetooth.h"
#include <stdio.h>
#include <string.h>

static UART_HandleTypeDef *bt_uart = NULL;
static uint8_t rx_byte;

static volatile uint8_t pending_command = 0;
static volatile CarDirection_t direction = CAR_STOP;

static void Bluetooth_UpdateLEDs(CarDirection_t dir)
{
    HAL_GPIO_WritePin(
        GPIOB,
        GPIO_PIN_12 | GPIO_PIN_13 |
        GPIO_PIN_14 | GPIO_PIN_15,
        GPIO_PIN_RESET
    );

    uint16_t pin = 0;

    switch (dir)
    {
        case CAR_FORWARD:  pin = GPIO_PIN_12; break;
        case CAR_BACKWARD: pin = GPIO_PIN_13; break;
        case CAR_LEFT:     pin = GPIO_PIN_14; break;
        case CAR_RIGHT:    pin = GPIO_PIN_15; break;
        default: break;
    }

    if (pin != 0)
        HAL_GPIO_WritePin(GPIOB, pin, GPIO_PIN_SET);
}

void Bluetooth_Init(UART_HandleTypeDef *huart)
{
    bt_uart = huart;
    direction = CAR_STOP;
    pending_command = 0;

    // Bluetooth_UpdateLEDs(CAR_STOP);

    HAL_UART_Receive_IT(bt_uart, &rx_byte, 1);
}

void Bluetooth_RxCallback(UART_HandleTypeDef *huart)
{
    if (huart != bt_uart)
        return;

    switch (rx_byte)
    {
        case 'F': case 'f':
        case 'B': case 'b':
        case 'L': case 'l':
        case 'R': case 'r':
        case 'S': case 's':
            pending_command = rx_byte;
            break;
    }

    HAL_UART_Receive_IT(bt_uart, &rx_byte, 1);
}

void Bluetooth_Process(void)
{
    char command;

    __disable_irq();
    command = pending_command;
    pending_command = 0;
    __enable_irq();

    if (command == 0)
        return;

    const char *name = "STOP";

    switch (command)
    {
        case 'F': case 'f':
            direction = CAR_FORWARD;
            name = "FORWARD";
            break;

        case 'B': case 'b':
            direction = CAR_BACKWARD;
            name = "BACKWARD";
            break;

        case 'L': case 'l':
            direction = CAR_LEFT;
            name = "LEFT";
            break;

        case 'R': case 'r':
            direction = CAR_RIGHT;
            name = "RIGHT";
            break;

        case 'S': case 's':
            direction = CAR_STOP;
            break;
    }

    // Bluetooth_UpdateLEDs(direction);

    char msg[48];

    snprintf(msg, sizeof(msg),
             "Direction: %s\r\n", name);

    extern UART_HandleTypeDef huart2;

    HAL_UART_Transmit(&huart2,
                      (uint8_t *)msg,
                      strlen(msg),
                      100);
}

CarDirection_t Bluetooth_GetDirection(void)
{
    return direction;
}