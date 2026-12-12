#ifndef ENCODER_H
#define ENCODER_H

#include "main.h"

/* ================================================================== */
/*  CẤU HÌNH PHẦN CỨNG ENCODER - chỉ sửa trong khối này                */
/* ================================================================== */

/* Encoder TRÁI : TIM3 (PA6, PA7)
 * Encoder PHẢI : TIM2 (PA0, PA1)   (cả hai ở chế độ Encoder TI12) */
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
#define ENCODER_LEFT_TIM        (&htim3)
#define ENCODER_RIGHT_TIM       (&htim2)

/* Đảo dấu từng bánh: sao cho xe chạy TỚI thì cả 2 bánh đếm DƯƠNG */
#define ENCODER_LEFT_SIGN       (-1)
#define ENCODER_RIGHT_SIGN      (-1)

/* Thông số động cơ JGB37-520 */
#define ENCODER_PPR             11      /* xung / kênh / vòng của TRỤC MOTOR (trước hộp số) */
#define ENCODER_GEAR_RATIO      30.0f   /* tỉ số truyền hộp số 1:30 */
#define ENCODER_EDGE_MULT       4       /* TI12: đếm cả 2 kênh, cả 2 cạnh => x4 */

/* Số xung đếm được khi BÁNH XE quay đúng 1 vòng = 11 x 4 x 30 = 1320 */
#define ENCODER_PULSES_PER_REV  ((float)(ENCODER_PPR * ENCODER_EDGE_MULT) * ENCODER_GEAR_RATIO)

/* Lọc thông thấp vận tốc: 1.0f = không lọc, nhỏ hơn = mượt hơn nhưng trễ hơn.
 * (1 xung ở 200Hz tương đương ~0.15 vòng/s với 1320 xung/vòng nên cần lọc) */
#define ENCODER_SPEED_LPF_ALPHA (0.3f)

typedef struct
{
    float left;     /* [vòng/giây] - từ TIM3 */
    float right;    /* [vòng/giây] - từ TIM2 */
    float avg;      /* [vòng/giây] */
} Encoder_Speed_t;

/* Khởi động 2 timer encoder theo ENCODER_LEFT_TIM / ENCODER_RIGHT_TIM */
HAL_StatusTypeDef Encoder_Init(void);

/* Gọi đều đặn mỗi chu kỳ điều khiển, dt tính bằng giây */
void Encoder_Update(float dt);

Encoder_Speed_t Encoder_GetSpeed(void);

/* Tổng số xung tích lũy từ lúc Init (đã áp dụng dấu) */
void Encoder_GetCounts(int32_t *left, int32_t *right);

/* Tổng số vòng bánh xe tích lũy từ lúc Init (đã áp dụng dấu) */
void Encoder_GetTurns(float *left, float *right);

#endif
