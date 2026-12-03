#include "motor.h"

static TIM_HandleTypeDef *motor_tim = NULL;

static void Motor_Set(TIM_HandleTypeDef *htim,
                      uint32_t channel,
                      uint16_t in1,
                      uint16_t in2,
                      int16_t speed)
{
    if (htim == NULL)
        return;

    // Gioi han dau vao
    if (speed > 1000)
        speed = 1000;

    if (speed < -1000)
        speed = -1000;

    // Tat PWM truoc khi doi chieu
    __HAL_TIM_SET_COMPARE(htim, channel, 0);

    if (speed > 0)
    {
        HAL_GPIO_WritePin(GPIOB, in1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, in2, GPIO_PIN_RESET);
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(GPIOB, in1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, in2, GPIO_PIN_SET);

        speed = -speed;
    }
    else
    {
        HAL_GPIO_WritePin(GPIOB,
                         in1 | in2,
                         GPIO_PIN_RESET);
    }

    uint32_t period = __HAL_TIM_GET_AUTORELOAD(htim) + 1;

    uint32_t pwm = ((uint32_t)speed * period) / 1000;

    __HAL_TIM_SET_COMPARE(htim, channel, pwm);
}

HAL_StatusTypeDef Motor_Init(TIM_HandleTypeDef *htim)
{
    if (htim == NULL)
        return HAL_ERROR;

    motor_tim = htim;

    Motor_Stop();

    if (HAL_TIM_PWM_Start(motor_tim, TIM_CHANNEL_3)
        != HAL_OK)
        return HAL_ERROR;

    if (HAL_TIM_PWM_Start(motor_tim, TIM_CHANNEL_4)
        != HAL_OK)
    {
        HAL_TIM_PWM_Stop(motor_tim, TIM_CHANNEL_3);
        return HAL_ERROR;
    }

    return HAL_OK;
}

void Motor_SetLeft(int16_t speed)
{
    Motor_Set(motor_tim,
              TIM_CHANNEL_3,
              GPIO_PIN_12,
              GPIO_PIN_13,
              speed);
}

void Motor_SetRight(int16_t speed)
{
    Motor_Set(motor_tim,
              TIM_CHANNEL_4,
              GPIO_PIN_14,
              GPIO_PIN_15,
              speed);
}

void Motor_Stop(void)
{
    Motor_SetLeft(0);
    Motor_SetRight(0);
}