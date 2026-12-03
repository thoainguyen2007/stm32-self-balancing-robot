#include "debug.h"
#include "mpu.h"
#include "motor.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

static UART_HandleTypeDef *debug_uart;
static uint32_t last_debug_time;

#if DEBUG_MODE == DEBUG_MODE_ENCODER
static TIM_HandleTypeDef *enc_timer;
#endif

HAL_StatusTypeDef Debug_Init(UART_HandleTypeDef *huart,
                             TIM_HandleTypeDef *encoder_timer)
{
    if (huart == NULL)
        return HAL_ERROR;

    debug_uart = huart;
    last_debug_time = HAL_GetTick();

#if DEBUG_MODE == DEBUG_MODE_ENCODER
    if (encoder_timer == NULL || encoder_timer->Instance != TIM2)
        return HAL_ERROR;

    if (HAL_TIM_Encoder_Start(encoder_timer, TIM_CHANNEL_ALL) != HAL_OK)
        return HAL_ERROR;

    __HAL_TIM_SET_COUNTER(encoder_timer, 0);
    enc_timer = encoder_timer;
#else
    (void)encoder_timer;
#endif

    return HAL_OK;
}

static void Debug_TestMotor(void)
{
    static uint8_t state = 0;
    static uint32_t start_time = 0;

    uint32_t now = HAL_GetTick();

    switch (state)
    {
        case 0:
            Motor_Stop();

            start_time = now;
            state = 1;
            break;

        case 1:
            if (now - start_time >= 5000)
            {
                Debug_Print("Motor L: PWM 60%\r\n");

                Motor_SetLeft(600);

                start_time = now;
                state = 2;
            }
            break;

        case 2:
            if (now - start_time >= 2000)
            {
                Motor_Stop();

                Debug_Print("Motor stopped\r\n");

                state = 3;
            }
            break;

        case 3:
            // Ket thuc test, khong tu dong lap lai
            break;
    }
}

void Debug_Print(const char *str)
{
    if (debug_uart == NULL || str == NULL)
        return;

    HAL_UART_Transmit(debug_uart, (uint8_t *)str,
                      (uint16_t)strlen(str), 20);
}

void Debug_Printf(const char *format, ...)
{
    char msg[128];
    va_list args;
    va_start(args, format);
    int n = vsnprintf(msg, sizeof(msg), format, args);
    va_end(args);

    if (n > 0)
        Debug_Print(msg);
}

void Debug_Process(void)
{
    Debug_TestMotor();

    uint32_t now = HAL_GetTick();
    

    if (now - last_debug_time < DEBUG_PERIOD_MS)
        return;

    last_debug_time = now;

#if DEBUG_MODE == DEBUG_MODE_ENCODER
    if (enc_timer == NULL)
        return;

    int16_t count = (int16_t)__HAL_TIM_GET_COUNTER(enc_timer);

    Debug_Printf("ENC L:%d | A:%u B:%u\r\n",
                 (int)count,
                 (unsigned)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0),
                 (unsigned)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1));

#elif DEBUG_MODE == DEBUG_MODE_MPU_RAW
    MPU_Data_t raw;
    if (MPU_Read(&raw) == HAL_OK)
    {
        Debug_Printf("AX:%d AY:%d AZ:%d | GX:%d GY:%d GZ:%d\r\n",
                     raw.ax, raw.ay, raw.az,
                     raw.gx, raw.gy, raw.gz);
    }
    else
    {
        Debug_Print("MPU Read: ERROR\r\n");
    }
#endif
}
