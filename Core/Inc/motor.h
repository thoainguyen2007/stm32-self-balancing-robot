#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

HAL_StatusTypeDef Motor_Init(TIM_HandleTypeDef *htim);

void Motor_SetLeft(int16_t speed);
void Motor_SetRight(int16_t speed);
void Motor_Stop(void);

#endif