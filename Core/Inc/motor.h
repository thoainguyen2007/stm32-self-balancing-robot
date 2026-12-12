#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

/* ================================================================== */
/*  CẤU HÌNH PHẦN CỨNG MOTOR (L298N) - chỉ sửa trong khối này          */
/* ================================================================== */

/* TIM4, PWM 20kHz */
extern TIM_HandleTypeDef htim4;
#define MOTOR_PWM_TIM           (&htim4)

/* PWM tối đa = giá trị ARR của TIM4 (Period = 3599 -> 20kHz) */
#define MOTOR_PWM_MAX           3599

/* ---- Bánh TRÁI : ENA <- TIM4_CH4 (PB9) ; chiều: PB14 (tiến), PB15 (lùi) ---- */
#define MOTOR_LEFT_CHANNEL      TIM_CHANNEL_4
#define MOTOR_LEFT_DIR_PORT     GPIOB
#define MOTOR_LEFT_IN_A_PIN     GPIO_PIN_14     /* SET khi tiến */
#define MOTOR_LEFT_IN_B_PIN     GPIO_PIN_15     /* SET khi lùi  */

/* ---- Bánh PHẢI : ENB <- TIM4_CH3 (PB8) ; chiều: PB12 (tiến), PB13 (lùi) ---- */
#define MOTOR_RIGHT_CHANNEL     TIM_CHANNEL_3
#define MOTOR_RIGHT_DIR_PORT    GPIOB
#define MOTOR_RIGHT_IN_A_PIN    GPIO_PIN_12     /* SET khi tiến */
#define MOTOR_RIGHT_IN_B_PIN    GPIO_PIN_13     /* SET khi lùi  */

/* Đảo chiều từng động cơ: 1 nếu lệnh dương mà bánh quay lùi */
#define MOTOR_LEFT_REVERSE      0
#define MOTOR_RIGHT_REVERSE     1

/* Vùng chết L298N: duty nhỏ nhất làm động cơ bắt đầu quay (thực nghiệm, ~7%).
 * Mọi lệnh khác 0 sẽ được ánh xạ tuyến tính vào khoảng [DEADZONE .. PWM_MAX].
 * MOTOR_DEADZONE_DEFAULT là giá trị lúc bật nguồn; chỉnh nóng bằng Motor_SetDeadzone()
 * (lệnh DZ qua Bluetooth), giới hạn trên là MOTOR_DEADZONE_MAX. */
#define MOTOR_DEADZONE_DEFAULT  600
#define MOTOR_DEADZONE_MAX      1000

/* Lệnh có |giá trị| nhỏ hơn ngưỡng này coi như 0 (tránh động cơ giật quanh điểm 0) */
#define MOTOR_MIN_INPUT         10

#if (MOTOR_DEADZONE_MAX >= MOTOR_PWM_MAX) || (MOTOR_DEADZONE_DEFAULT > MOTOR_DEADZONE_MAX)
#error "MOTOR_DEADZONE_DEFAULT <= MOTOR_DEADZONE_MAX < MOTOR_PWM_MAX"
#endif

/* Khởi động PWM trên MOTOR_PWM_TIM, 2 motor dừng */
HAL_StatusTypeDef Motor_Init(void);

/* left_pwm, right_pwm trong khoảng -3599 .. +3599 (dương = tiến) */
void Motor_SetSpeed(int16_t left_pwm, int16_t right_pwm);

/* Chỉnh nóng vùng chết. HAL_ERROR (không đổi gì) nếu > MOTOR_DEADZONE_MAX */
HAL_StatusTypeDef Motor_SetDeadzone(uint16_t deadzone);
uint16_t Motor_GetDeadzone(void);

/* PWM về 0 và kéo 4 chân chiều về mức thấp (động cơ quay tự do) */
void Motor_Stop(void);

#endif
