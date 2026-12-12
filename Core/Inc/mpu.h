#ifndef MPU_H
#define MPU_H

#include "main.h"

/* ================================================================== */
/*  CẤU HÌNH PHẦN CỨNG MPU6500 - chỉ sửa trong khối này                */
/* ================================================================== */

/* I2C1: PB6 = SCL, PB7 = SDA (handle được CubeMX sinh trong main.c) */
extern I2C_HandleTypeDef hi2c1;
#define MPU_I2C_HANDLE          (&hi2c1)

#define MPU_ADDR                (0x68 << 1)

/* MPU6500 trả WHO_AM_I = 0x70 (MPU6050 = 0x68, MPU9250 = 0x71).
 * 1 = Init trả lỗi nếu WHO_AM_I khác giá trị mong đợi, 0 = bỏ qua kiểm tra */
#define MPU_CHECK_WHO_AM_I      1
#define MPU_WHO_AM_I_EXPECTED   0x70

/* ------------------------------------------------------------------ */
/*  Trục nghiêng của xe                                                */
/*  MPU_AXIS_ROLL : xe nghiêng quanh trục X | accel atan2(ay, -az) | Gyro X */
/*  MPU_AXIS_PITCH: xe nghiêng quanh trục Y | accel atan2(-ax, -az)| Gyro Y */
/*  Cảm biến gắn ÚP MẶT XUỐNG nên Z hướng xuống -> dùng -az trong mpu.c */
/* ------------------------------------------------------------------ */
#define MPU_AXIS_ROLL           0
#define MPU_AXIS_PITCH          1

#define MPU_TILT_AXIS           MPU_AXIS_ROLL

/* Đảo chiều góc + gyro: +1.0f hoặc -1.0f.
 * Yêu cầu: nghiêng về phía TRƯỚC => angle > 0 VÀ gyro_rate > 0 */
#define MPU_ANGLE_SIGN          (1.0f)

/* Độ lệch cơ khí [độ]: góc xuất ra = góc đo - offset.
 * MPU_ANGLE_OFFSET_DEG chỉ là GIÁ TRỊ MẶC ĐỊNH lúc bật nguồn, có thể chỉnh nóng
 * bằng MPU_SetAngleOffset() (lệnh OFF qua Bluetooth).
 * Đã đo thực tế: xe đứng cân bằng đọc được 3.0° => offset = 3.0 */
#define MPU_ANGLE_OFFSET_DEG    (0.0f)
#define MPU_ANGLE_OFFSET_MAX_DEG (30.0f)    /* chặn giá trị rác khi chỉnh nóng */

/* ---- Cấu hình cảm biến ---- */
#define MPU_DLPF_CFG            3       /* 3 = lọc thông thấp ~42Hz */
#define MPU_GYRO_FS_SEL         1       /* 0:±250  1:±500  2:±1000  3:±2000 °/s */
#define MPU_ACCEL_FS_SEL        0       /* 0:±2g   1:±4g   2:±8g    3:±16g */
#define MPU_GYRO_LSB_PER_DPS    (131.0f / (float)(1 << MPU_GYRO_FS_SEL))

#define MPU_I2C_TIMEOUT_MS      5U      /* timeout 1 lần đọc 14 byte (khi chạy vòng điều khiển) */

/* ---- Calibrate gyro ---- */
#define MPU_CALIB_DISCARD       20      /* bỏ vài mẫu đầu cho cảm biến ổn định */
#define MPU_CALIB_SAMPLES       500
#define MPU_CALIB_MAX_FAIL      20
#define MPU_CALIB_MOTION_LIMIT  150     /* [LSB] biên độ gyro tối đa khi coi là đứng yên */

/* ---- Kalman 1D ---- */
#define MPU_KALMAN_Q_ANGLE      (0.001f)
#define MPU_KALMAN_Q_BIAS       (0.003f)
#define MPU_KALMAN_R_MEASURE    (0.03f)

typedef struct
{
    int16_t ax;
    int16_t ay;
    int16_t az;

    int16_t gx;
    int16_t gy;
    int16_t gz;
} MPU_Data_t;

/* Reset cảm biến, đánh thức, cấu hình DLPF + dải đo Accel/Gyro.
 * Dùng I2C theo MPU_I2C_HANDLE. */
HAL_StatusTypeDef MPU_Init(void);

/* Giữ xe ĐỨNG YÊN. Trả về:
 *   HAL_OK    : xong, đã lưu offset gyro và khởi tạo góc ban đầu từ accel
 *   HAL_BUSY  : phát hiện xe đang bị rung/di chuyển, chưa áp dụng offset -> gọi lại
 *   HAL_ERROR : lỗi I2C */
HAL_StatusTypeDef MPU_Calibrate(void);

/* Đọc 6 trục thô (accel XYZ, gyro XYZ) */
HAL_StatusTypeDef MPU_ReadRaw(MPU_Data_t *data);

/* Đọc cảm biến rồi cập nhật góc bằng Kalman. dt tính bằng giây.
 * Nếu đọc lỗi thì giữ nguyên góc cũ và trả về mã lỗi. */
HAL_StatusTypeDef MPU_UpdateAngle(float dt);

/* Chỉnh nóng góc bù [độ]. HAL_ERROR (không đổi gì) nếu NaN hoặc |v| > MPU_ANGLE_OFFSET_MAX_DEG */
HAL_StatusTypeDef MPU_SetAngleOffset(float offset_deg);
float    MPU_GetAngleOffset(void);

float    MPU_GetAngle(void);        /* góc nghiêng [độ], đã trừ góc bù */
float    MPU_GetGyroRate(void);     /* tốc độ góc [độ/giây], đã trừ offset */
uint8_t  MPU_GetWhoAmI(void);       /* giá trị thanh ghi WHO_AM_I */
uint8_t  MPU_GetFailStreak(void);   /* số lần đọc lỗi LIÊN TIẾP */
uint32_t MPU_GetErrorCount(void);   /* tổng số lần đọc lỗi */

#endif
