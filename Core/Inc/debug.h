#ifndef DEBUG_H
#define DEBUG_H

#include "main.h"

/* ================================================================== */
/*  CẤU HÌNH DEBUG - chỉ sửa trong khối này                            */
/* ================================================================== */

/* USART2: PA2 (TX), PA3 (RX), 115200 bps */
extern UART_HandleTypeDef huart2;
#define DEBUG_UART_HANDLE       (&huart2)

/* 1 = bật log UART, 0 = tắt toàn bộ log khi chạy thật */
#define DEBUG_ENABLE            0

#define DEBUG_TX_TIMEOUT_MS     100U

/* ---- Test phần cứng (chỉ dùng khi KHÔNG chạy Balance_Update) ---- */
#define DEBUG_TEST_PERIOD_MS    5000U   /* chu kỳ in log của Debug_TestHardware */

/* 1 = Debug_TestHardware tự quay thử từng động cơ (5s/bước): trái tiến, dừng,
 *     trái lùi, dừng, phải tiến, dừng, phải lùi, dừng, rồi lặp lại.
 * !!! NHẤC BÁNH XE KHỎI MẶT ĐẤT trước khi bật, và KHÔNG gọi cùng Balance_Update !!! */
#define DEBUG_TEST_MOTOR        1
#define DEBUG_TEST_MOTOR_PWM    1500    /* ~42% */

void Debug_Init(void);

void Debug_Print(const char *str);
void Debug_Printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

/* Đổi float -> chuỗi "-12.34" (newlib-nano mặc định KHÔNG hỗ trợ %f).
 * decimals: 0..4. Dùng tối đa 6 lần trong 1 câu Debug_Printf. */
const char *Debug_Fmt(float value, uint8_t decimals);

/* Gọi liên tục trong while(1) (tùy chọn, để test riêng). Mỗi DEBUG_TEST_PERIOD_MS
 * in 1 khối log lấy từ Balance_GetState() và Encoder_GetCounts():
 * góc, gyro, số vòng, vận tốc TRÁI/PHẢI, PWM, số tick TIM1. */
void Debug_TestHardware(void);

#endif
