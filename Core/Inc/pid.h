#ifndef PID_H
#define PID_H

#include <stdint.h>
#include <stddef.h>

/*
 * PID dùng chung cho cả 2 vòng.
 *   sai số   e = setpoint - measured
 *   đầu ra   u = Kp*e + I + Kd*(de/dt),  kẹp trong [out_min, out_max]
 *
 * Khâu I lưu thẳng dạng "đóng góp vào đầu ra" (đã nhân Ki) và bị kẹp trong
 * ±i_limit, nên đổi Ki lúc đang chạy không làm đầu ra nhảy vọt.
 * Chống bão hòa tích phân (anti-windup) gồm 2 lớp:
 *   1) kẹp I trong ±i_limit
 *   2) khi đầu ra đang chạm trần/sàn mà sai số còn đẩy tiếp về phía đó thì
 *      ngừng tích lũy
 */
typedef struct
{
    float kp;
    float ki;
    float kd;

    float out_min;
    float out_max;
    float i_limit;          /* giới hạn |I| theo đơn vị đầu ra */

    float i_term;           /* khâu I hiện tại (đơn vị đầu ra) */
    float prev_measured;    /* dùng cho D theo giá trị đo */
    float last_out;
    uint8_t has_prev;
} PID_t;

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max, float i_limit);

/* Đổi Kp, Ki, Kd lúc đang chạy. Nếu ki == 0 thì xóa luôn khâu I đã tích lũy. */
void PID_SetTunings(PID_t *pid, float kp, float ki, float kd);

/* PID chuẩn. Khâu D tính trên GIÁ TRỊ ĐO (-d(measured)/dt) nên đổi setpoint
 * đột ngột không gây xung D. Dùng cho vòng ngoài (vận tốc). */
float PID_Compute(PID_t *pid, float setpoint, float measured, float dt);

/* PID với đạo hàm sai số cho sẵn (ví dụ lấy từ gyro, sạch hơn nhiều so với
 * đạo hàm số của góc). error_rate = d(setpoint - measured)/dt; khi setpoint
 * coi như hằng thì error_rate = -(tốc độ biến thiên của measured). */
float PID_ComputeWithRate(PID_t *pid, float setpoint, float measured,
                          float error_rate, float dt);

/* Xóa tích phân và trạng thái cũ (dùng khi xe ngã / dừng) */
void PID_Reset(PID_t *pid);

#endif
