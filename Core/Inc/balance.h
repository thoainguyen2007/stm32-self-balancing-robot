#ifndef BALANCE_H
#define BALANCE_H

#include "main.h"

/* ================================================================== */
/*  QUY ƯỚC DẤU (đã khớp với driver Nhóm 1)                            */
/*                                                                    */
/*   góc   > 0 : xe nghiêng về phía TRƯỚC                              */
/*   PWM   > 0 : bánh quay TỚI      vận tốc > 0 : xe đi TỚI            */
/*   turn  > 0 : rẽ PHẢI  (bánh trái nhanh hơn, bánh phải chậm hơn)     */
/*                                                                    */
/*   Vòng trong : PWM = -PID(góc đặt, góc đo), D lấy từ gyro            */
/*                (xe chúi tới thì bánh phải chạy tới để đỡ)             */
/*   Vòng ngoài : góc đặt = PID(vận tốc đặt, vận tốc đo)                */
/*                (chậm hơn mong muốn thì nghiêng tới nhiều hơn)         */
/*   YÊU CẦU: MPU_GetGyroRate() phải DƯƠNG khi góc đang TĂNG.           */
/* ================================================================== */

/* ---- Nhịp điều khiển: TIM1 = 200 Hz ---- */
#define BALANCE_LOOP_DT_S               0.005f

/* ---- Vòng ngoài (vận tốc -> góc đặt) ----
 * 0 = TẮT: góc đặt luôn bằng 0, chỉ chạy vòng góc (để tune vòng góc trước)
 * 1 = BẬT */
#define BALANCE_ENABLE_SPEED_LOOP       1
#define BALANCE_SPEED_LOOP_DIV          4       /* vòng ngoài chạy mỗi 4 tick = 20 ms (50 Hz) */
#define BALANCE_ANGLE_TARGET_MAX_DEG    10.0f   /* giới hạn góc đặt do vòng ngoài xuất ra
                                                 * (xe chạy nhanh hơn mong muốn -> góc đặt ÂM, ngả ra sau để hãm) */

/* ---- Giới hạn lệnh điều khiển từ Bluetooth ---- */
#define BALANCE_SPEED_TARGET_MAX        2.0f    /* [vòng/giây] */
#define BALANCE_TURN_MAX                800.0f  /* [PWM] cộng/trừ vào 2 bánh */

/* ---- Bảo vệ ngã / phục hồi ---- */
#define BALANCE_FALL_ANGLE_DEG          35.0f   /* |góc| lớn hơn -> dừng motor */
#define BALANCE_RECOVER_ANGLE_DEG       5.0f    /* |góc| nhỏ hơn mức này mới được chạy lại */
#define BALANCE_RECOVER_TICKS           100     /* ...và phải giữ liên tục 100 tick (0.5 s).
                                                 * Đặt 1 để chạy lại ngay khi vừa qua ±5° */
#define BALANCE_MPU_FAIL_LIMIT          5       /* đọc MPU lỗi liên tiếp ngần này lần -> dừng motor */

/* ---- Giới hạn khi chỉnh hệ số nóng (chặn giá trị rác từ Bluetooth) ---- */
#define BALANCE_GAIN_MAX                1000.0f

/* ---- Hệ số mặc định: điểm xuất phát THẬN TRỌNG, cần tune lại trên xe thật ---- */
/* Vòng trong: góc [độ] -> PWM (±3599) */
#define BALANCE_ANGLE_KP_DEFAULT        200.0f  /* PWM / độ */
#define BALANCE_ANGLE_KI_DEFAULT        0.0f    /* PWM / (độ·giây) */
#define BALANCE_ANGLE_KD_DEFAULT        30.0f    /* PWM / (độ/giây) */
#define BALANCE_ANGLE_I_LIMIT           500.0f  /* giới hạn |I| [PWM] */

/* Vòng ngoài: vận tốc [vòng/giây của BÁNH XE] -> góc đặt [độ]
 * Điểm xuất phát an toàn: chỉ P. Khi xe đã đứng được, thêm Ki nhỏ bằng lệnh SKI
 * (Ki bù lệch góc cân bằng, giúp xe không trôi dần). */
#define BALANCE_SPEED_KP_DEFAULT        0.5f    /* độ / (vòng/giây) */
#define BALANCE_SPEED_KI_DEFAULT        0.0f    /* độ / vòng */
#define BALANCE_SPEED_KD_DEFAULT        0.0f
#define BALANCE_SPEED_I_LIMIT_DEG       5.0f    /* giới hạn |I| [độ] */

typedef enum
{
    BALANCE_RUNNING = 0,    /* đang cân bằng, motor hoạt động */
    BALANCE_FALLEN,         /* đã ngã / chờ dựng thẳng, motor dừng */
    BALANCE_FAULT,          /* lỗi (MPU mất kết nối hoặc Init thất bại), motor dừng */
    BALANCE_STOPPED         /* người dùng dừng khẩn cấp (lệnh STOP), motor dừng đến khi START */
} Balance_Status_t;

typedef enum
{
    BALANCE_LOOP_ANGLE = 0, /* vòng trong: góc -> PWM */
    BALANCE_LOOP_SPEED      /* vòng ngoài: vận tốc -> góc đặt */
} Balance_Loop_t;

typedef struct
{
    Balance_Status_t status;

    float angle;            /* [độ] */
    float gyro_rate;        /* [độ/giây] */
    float speed_left;       /* [vòng/giây] */
    float speed_right;
    float speed_avg;

    float speed_target;     /* lệnh vận tốc đặt [vòng/giây] */
    float angle_target;     /* góc đặt do vòng ngoài xuất ra [độ] */
    float turn;             /* lệnh rẽ [PWM] */

    float   pwm_balance;    /* đầu ra vòng trong, trước khi cộng/trừ turn */
    int16_t pwm_left;       /* PWM thực tế gửi xuống motor */
    int16_t pwm_right;

    float angle_kp, angle_ki, angle_kd;
    float speed_kp, speed_ki, speed_kd;

    uint32_t tick_total;    /* tổng số tick TIM1 (5 ms) từ lúc bật nguồn */
    uint32_t tick_overrun;  /* số tick 5 ms bị trễ do vòng lặp chính bận */
    uint32_t fall_count;    /* số lần ngã từ lúc bật nguồn */
} Balance_State_t;

/* Khởi tạo Motor, Encoder, MPU (kèm calibrate gyro - GIỮ XE THẲNG ĐỨNG, ĐỨNG YÊN
 * khoảng 2 giây) và 2 bộ PID. Mọi handle phần cứng được khai báo trong .h của
 * từng driver (MPU_I2C_HANDLE, ENCODER_*_TIM, MOTOR_PWM_TIM), không truyền từ ngoài.
 * Cần gọi Debug_Init() trước để thấy log khởi động.
 * Trả về HAL_ERROR nếu có module lỗi: khi đó motor luôn dừng.
 * Sau khi Init xe ở trạng thái FALLEN: chỉ tự chạy khi được giữ thẳng. */
HAL_StatusTypeDef Balance_Init(void);

/* Gọi trong HAL_TIM_PeriodElapsedCallback khi htim->Instance == TIM1 (5 ms) */
void Balance_TickISR(void);

/* Gọi liên tục trong while(1). Chỉ làm việc khi có tick mới từ TIM1:
 * đọc MPU + Encoder -> cascade PID -> cộng turn -> Motor, kèm bảo vệ ngã. */
void Balance_Update(void);

/* Lệnh điều khiển (từ Bluetooth). Bị bỏ qua nếu xe không ở trạng thái RUNNING.
 *   speed_target: vận tốc đặt [vòng/giây], dương = tiến (chỉ có tác dụng khi
 *                 BALANCE_ENABLE_SPEED_LOOP = 1)
 *   turn        : lệnh rẽ [PWM], dương = rẽ phải */
void Balance_SetCommand(float speed_target, float turn);

/* Chỉnh nóng Kp, Ki, Kd của vòng góc hoặc vòng vận tốc. Trả HAL_ERROR (và không đổi gì) nếu giá trị âm,
 * NaN, hoặc lớn hơn BALANCE_GAIN_MAX. */
HAL_StatusTypeDef Balance_SetPID(Balance_Loop_t loop, float kp, float ki, float kd);

/* Dừng khẩn cấp: tắt motor ngay, xóa PID, giữ trạng thái STOPPED (bỏ qua mọi lỗi
 * cảm biến) cho tới khi gọi Balance_Start(). */
void Balance_Stop(void);

/* Thoát STOPPED -> FALLEN: xe vẫn phải được giữ thẳng ±5° trong 0.5 s mới chạy lại.
 * HAL_ERROR nếu Balance_Init() chưa thành công. */
HAL_StatusTypeDef Balance_Start(void);

Balance_State_t Balance_GetState(void);

#endif
