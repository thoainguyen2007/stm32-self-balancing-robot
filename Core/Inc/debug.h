#ifndef DEBUG_H
#define DEBUG_H

#include "main.h"

#define DEBUG_MODE_OFF      0
#define DEBUG_MODE_MPU_RAW  1
#define DEBUG_MODE_ENCODER  2

#define DEBUG_MODE DEBUG_MODE_ENCODER
#define DEBUG_PERIOD_MS 100U

HAL_StatusTypeDef Debug_Init(UART_HandleTypeDef *huart,
                             TIM_HandleTypeDef *encoder_timer);
void Debug_Print(const char *str);
void Debug_Printf(const char *format, ...);
void Debug_Process(void);

#endif
