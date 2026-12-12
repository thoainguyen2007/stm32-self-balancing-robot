#include "motor.h"

typedef struct
{
    uint32_t       channel;     /* kênh PWM của TIM4 */
    GPIO_TypeDef  *port;        /* cổng GPIO của 2 chân chiều */
    uint16_t       in_a;        /* chân chiều "tiến" */
    uint16_t       in_b;        /* chân chiều "lùi"  */
    uint8_t        reverse;     /* 1 = đảo chiều */
    int8_t         dir;         /* chiều đang chạy: +1, -1, 0 */
} Motor_t;

static TIM_HandleTypeDef *motor_tim = NULL;
static volatile uint16_t deadzone = MOTOR_DEADZONE_DEFAULT;   /* chỉnh nóng được */

static Motor_t motor_left  = { MOTOR_LEFT_CHANNEL,  MOTOR_LEFT_DIR_PORT,
                               MOTOR_LEFT_IN_A_PIN, MOTOR_LEFT_IN_B_PIN,
                               MOTOR_LEFT_REVERSE,  0 };
static Motor_t motor_right = { MOTOR_RIGHT_CHANNEL,  MOTOR_RIGHT_DIR_PORT,
                               MOTOR_RIGHT_IN_A_PIN, MOTOR_RIGHT_IN_B_PIN,
                               MOTOR_RIGHT_REVERSE,  0 };

static void Motor_Drive(Motor_t *m, int32_t pwm)
{
    if (motor_tim == NULL)
        return;

    if (m->reverse)
        pwm = -pwm;

    if (pwm >  MOTOR_PWM_MAX) pwm =  MOTOR_PWM_MAX;
    if (pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;

    int8_t   dir  = 0;
    uint32_t duty = 0;

    if (pwm >= MOTOR_MIN_INPUT)
    {
        dir  = 1;
        duty = (uint32_t)pwm;
    }
    else if (pwm <= -MOTOR_MIN_INPUT)
    {
        dir  = -1;
        duty = (uint32_t)(-pwm);
    }

    /* Bù vùng chết: [1 .. PWM_MAX] -> [DEADZONE .. PWM_MAX] */
    if (dir != 0)
    {
        uint32_t dz = deadzone;
        duty = dz + (duty * (MOTOR_PWM_MAX - dz)) / MOTOR_PWM_MAX;
    }

    /* Chỉ đụng tới chân chiều khi đổi chiều; tắt PWM trước khi đổi */
    if (dir != m->dir)
    {
        __HAL_TIM_SET_COMPARE(motor_tim, m->channel, 0);

        HAL_GPIO_WritePin(m->port, m->in_a, (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->port, m->in_b, (dir < 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

        m->dir = dir;
    }

    __HAL_TIM_SET_COMPARE(motor_tim, m->channel, duty);
}

HAL_StatusTypeDef Motor_Init(void)
{
    motor_tim = MOTOR_PWM_TIM;

    if (motor_tim == NULL)
        return HAL_ERROR;

    Motor_Stop();

    if (HAL_TIM_PWM_Start(motor_tim, MOTOR_LEFT_CHANNEL) != HAL_OK)
        return HAL_ERROR;

    if (HAL_TIM_PWM_Start(motor_tim, MOTOR_RIGHT_CHANNEL) != HAL_OK)
    {
        HAL_TIM_PWM_Stop(motor_tim, MOTOR_LEFT_CHANNEL);
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef Motor_SetDeadzone(uint16_t dz)
{
    if (dz > MOTOR_DEADZONE_MAX)
        return HAL_ERROR;

    deadzone = dz;
    return HAL_OK;
}

uint16_t Motor_GetDeadzone(void)
{
    return deadzone;
}

void Motor_SetSpeed(int16_t left_pwm, int16_t right_pwm)
{
    Motor_Drive(&motor_left,  left_pwm);
    Motor_Drive(&motor_right, right_pwm);
}

void Motor_Stop(void)
{
    if (motor_tim != NULL)
    {
        __HAL_TIM_SET_COMPARE(motor_tim, MOTOR_LEFT_CHANNEL,  0);
        __HAL_TIM_SET_COMPARE(motor_tim, MOTOR_RIGHT_CHANNEL, 0);
    }

    HAL_GPIO_WritePin(MOTOR_LEFT_DIR_PORT,
                      MOTOR_LEFT_IN_A_PIN | MOTOR_LEFT_IN_B_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(MOTOR_RIGHT_DIR_PORT,
                      MOTOR_RIGHT_IN_A_PIN | MOTOR_RIGHT_IN_B_PIN, GPIO_PIN_RESET);

    motor_left.dir  = 0;
    motor_right.dir = 0;
}
