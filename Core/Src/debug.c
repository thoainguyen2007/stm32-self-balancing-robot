#include "debug.h"
#include "balance.h"
#include "mpu.h"
#include "encoder.h"
#include "motor.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

static UART_HandleTypeDef *debug_uart = NULL;

void Debug_Init(void)
{
    debug_uart = DEBUG_UART_HANDLE;
}

void Debug_Print(const char *str)
{
#if DEBUG_ENABLE
    if (debug_uart == NULL || str == NULL)
        return;

    HAL_UART_Transmit(debug_uart, (uint8_t *)str,
                      (uint16_t)strlen(str), DEBUG_TX_TIMEOUT_MS);
#else
    (void)str;
#endif
}

void Debug_Printf(const char *format, ...)
{
#if DEBUG_ENABLE
    char msg[192];
    va_list args;
    va_start(args, format);
    int n = vsnprintf(msg, sizeof(msg), format, args);
    va_end(args);

    if (n > 0)
        Debug_Print(msg);
#else
    (void)format;
#endif
}

const char *Debug_Fmt(float value, uint8_t decimals)
{
    static char bufs[6][16];
    static uint8_t idx = 0;
    static const int32_t p10[5] = { 1, 10, 100, 1000, 10000 };
    static const char *const fmts[5] =
    {
        "%s%ld", "%s%ld.%01ld", "%s%ld.%02ld", "%s%ld.%03ld", "%s%ld.%04ld"
    };

    char *b = bufs[idx];
    idx = (uint8_t)((idx + 1) % 6);

    if (decimals > 4)
        decimals = 4;

    float scaled_f = value * (float)p10[decimals];
    scaled_f += (scaled_f >= 0.0f) ? 0.5f : -0.5f;

    int32_t scaled = (int32_t)scaled_f;
    const char *sign = "";

    if (scaled < 0)
    {
        sign = "-";
        scaled = -scaled;
    }

    snprintf(b, sizeof(bufs[0]), fmts[decimals], sign,
             (long)(scaled / p10[decimals]),
             (long)(scaled % p10[decimals]));

    return b;
}

void Debug_TestHardware(void)
{
    static uint8_t  started = 0;
    static uint32_t last_ms = 0;
    static uint32_t last_tick = 0;
    static float    last_turn_l = 0.0f;
    static float    last_turn_r = 0.0f;

#if DEBUG_TEST_MOTOR
    static const int16_t seq[8][2] =
    {
        {  DEBUG_TEST_MOTOR_PWM, 0 }, { 0, 0 },
        { -DEBUG_TEST_MOTOR_PWM, 0 }, { 0, 0 },
        { 0,  DEBUG_TEST_MOTOR_PWM }, { 0, 0 },
        { 0, -DEBUG_TEST_MOTOR_PWM }, { 0, 0 }
    };
    static uint8_t phase = 0;
    static int16_t cur_l = 0;
    static int16_t cur_r = 0;
#endif

#if !DEBUG_ENABLE && !DEBUG_TEST_MOTOR
    return;
#endif

    uint32_t now = HAL_GetTick();
    Balance_State_t st = Balance_GetState();

    if (!started)
    {
        started = 1;
        last_ms = now;
        last_tick = st.tick_total;
        return;
    }

    /* Tự đọc MPU và Encoder mỗi nhịp 5ms của TIM1 mà không chạy PID motor */
    uint32_t dt_ticks = st.tick_total - last_tick;
    if (dt_ticks > 0)
    {
        float dt = (float)dt_ticks * BALANCE_LOOP_DT_S;
        MPU_UpdateAngle(dt);
        Encoder_Update(dt);
        last_tick = st.tick_total;
    }

    uint32_t elapsed = now - last_ms;
    if (elapsed < DEBUG_TEST_PERIOD_MS)
        return;

    last_ms = now;

    int32_t cnt_l, cnt_r;
    float turn_l, turn_r;
    Encoder_Speed_t spd = Encoder_GetSpeed();
    Encoder_GetCounts(&cnt_l, &cnt_r);
    Encoder_GetTurns(&turn_l, &turn_r);

    Debug_Print("\r\n------ [5s] ------\r\n");

    Debug_Printf("[MPU] goc=%s do | gyro=%s do/s | loi I2C=%lu (lien tiep=%u)\r\n",
                 Debug_Fmt(MPU_GetAngle(), 2),
                 Debug_Fmt(MPU_GetGyroRate(), 2),
                 (unsigned long)MPU_GetErrorCount(),
                 (unsigned)MPU_GetFailStreak());

    Debug_Printf("[ENC] TRAI: %ld xung = %s vong (d=%s) | PHAI: %ld xung = %s vong (d=%s)\r\n",
                 (long)cnt_l, Debug_Fmt(turn_l, 2), Debug_Fmt(turn_l - last_turn_l, 2),
                 (long)cnt_r, Debug_Fmt(turn_r, 2), Debug_Fmt(turn_r - last_turn_r, 2));

    Debug_Printf("[ENC] toc do: TRAI=%s PHAI=%s vong/s\r\n",
                 Debug_Fmt(spd.left, 2), Debug_Fmt(spd.right, 2));

    last_turn_l = turn_l;
    last_turn_r = turn_r;

#if DEBUG_TEST_MOTOR
    Debug_Printf("[MOT] PWM test vua chay: TRAI=%d PHAI=%d\r\n", (int)cur_l, (int)cur_r);
    cur_l = seq[phase][0];
    cur_r = seq[phase][1];
    phase = (uint8_t)((phase + 1) % 8);
    Motor_SetSpeed(cur_l, cur_r);
#else
    Debug_Print("[MOT] test tat (DEBUG_TEST_MOTOR=0)\r\n");
#endif
}
