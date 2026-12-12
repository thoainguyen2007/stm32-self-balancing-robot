#include "mpu.h"
#include <math.h>

#define MPU_REG_SMPLRT_DIV      0x19
#define MPU_REG_CONFIG          0x1A
#define MPU_REG_GYRO_CONFIG     0x1B
#define MPU_REG_ACCEL_CONFIG    0x1C
#define MPU_REG_ACCEL_XOUT_H    0x3B
#define MPU_REG_PWR_MGMT_1      0x6B
#define MPU_REG_WHO_AM_I        0x75

#define RAD_TO_DEG_F            57.29577951f

static I2C_HandleTypeDef *mpu_i2c = NULL;

static float   gyro_offset[3];          /* [LSB] gx, gy, gz */
static uint8_t who_am_i = 0;
static uint8_t fail_streak = 0;
static uint32_t error_count = 0;

/* Trạng thái Kalman */
static float kal_angle = 0.0f;          /* [độ] */
static float kal_bias  = 0.0f;          /* [độ/giây] */
static float kal_P[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};

static float out_rate = 0.0f;           /* [độ/giây] */
static float angle_offset = MPU_ANGLE_OFFSET_DEG;   /* [độ] chỉnh nóng được */

static HAL_StatusTypeDef MPU_WriteReg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(mpu_i2c, MPU_ADDR, reg,
                             I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
}

/* Khởi tạo lại I2C khi bus bị treo (lỗi hay gặp trên STM32F1) */
static void MPU_I2C_Recover(void)
{
    HAL_I2C_DeInit(mpu_i2c);
    HAL_I2C_Init(mpu_i2c);
}

/* Góc nghiêng từ accel [độ], đã áp dụng dấu (offset trừ ở MPU_GetAngle để chỉnh nóng không làm nhiễu Kalman) */
static float MPU_AccelAngle(float ax, float ay, float az)
{
    float a;

#if MPU_TILT_AXIS == MPU_AXIS_ROLL
    (void)ax;
    a = atan2f(ay, -az);
#else
    (void)ay;
    a = atan2f(-ax, -az);
#endif
    return MPU_ANGLE_SIGN * a * RAD_TO_DEG_F;
}

/* Tốc độ góc [độ/giây] của trục nghiêng, đã trừ offset và áp dụng dấu */
static float MPU_GyroRate(const MPU_Data_t *d)
{
#if MPU_TILT_AXIS == MPU_AXIS_ROLL
    float g = (float)d->gx - gyro_offset[0];
#else
    float g = (float)d->gy - gyro_offset[1];
#endif
    return -MPU_ANGLE_SIGN * g / MPU_GYRO_LSB_PER_DPS;
}

HAL_StatusTypeDef MPU_Init(void)
{
    mpu_i2c = MPU_I2C_HANDLE;

    if (mpu_i2c == NULL)
        return HAL_ERROR;

    HAL_StatusTypeDef st;

    /* Reset toàn bộ thanh ghi, rồi đánh thức + chọn clock PLL theo gyro X */
    st = MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x80);
    if (st != HAL_OK)
        return st;
    HAL_Delay(100);

    st = MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x01);
    if (st != HAL_OK)
        return st;
    HAL_Delay(50);

    st = HAL_I2C_Mem_Read(mpu_i2c, MPU_ADDR, MPU_REG_WHO_AM_I,
                          I2C_MEMADD_SIZE_8BIT, &who_am_i, 1, 100);
    if (st != HAL_OK)
        return st;

#if MPU_CHECK_WHO_AM_I
    if (who_am_i != MPU_WHO_AM_I_EXPECTED)
        return HAL_ERROR;
#endif

    const uint8_t cfg[][2] =
    {
        { MPU_REG_SMPLRT_DIV,   0x00 },                     /* 1kHz khi bật DLPF */
        { MPU_REG_CONFIG,       MPU_DLPF_CFG },
        { MPU_REG_GYRO_CONFIG,  MPU_GYRO_FS_SEL  << 3 },
        { MPU_REG_ACCEL_CONFIG, MPU_ACCEL_FS_SEL << 3 },
    };

    for (uint8_t i = 0; i < (sizeof(cfg) / sizeof(cfg[0])); i++)
    {
        st = MPU_WriteReg(cfg[i][0], cfg[i][1]);
        if (st != HAL_OK)
            return st;
    }

    HAL_Delay(100);     /* chờ bộ lọc ổn định */

    gyro_offset[0] = gyro_offset[1] = gyro_offset[2] = 0.0f;
    kal_angle = 0.0f;
    kal_bias  = 0.0f;
    fail_streak = 0;
    error_count = 0;

    return HAL_OK;
}

HAL_StatusTypeDef MPU_ReadRaw(MPU_Data_t *data)
{
    if (mpu_i2c == NULL || data == NULL)
        return HAL_ERROR;

    uint8_t buf[14];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        mpu_i2c,
        MPU_ADDR,
        MPU_REG_ACCEL_XOUT_H,
        I2C_MEMADD_SIZE_8BIT,
        buf,
        14,
        MPU_I2C_TIMEOUT_MS
    );

    if (status != HAL_OK)
    {
        error_count++;
        if (fail_streak < 255)
            fail_streak++;

        MPU_I2C_Recover();
        return status;
    }

    fail_streak = 0;

    data->ax = (int16_t)((buf[0]  << 8) | buf[1]);
    data->ay = (int16_t)((buf[2]  << 8) | buf[3]);
    data->az = (int16_t)((buf[4]  << 8) | buf[5]);

    /* buf[6], buf[7] là nhiệt độ, bỏ qua */

    data->gx = (int16_t)((buf[8]  << 8) | buf[9]);
    data->gy = (int16_t)((buf[10] << 8) | buf[11]);
    data->gz = (int16_t)((buf[12] << 8) | buf[13]);

    return HAL_OK;
}

HAL_StatusTypeDef MPU_Calibrate(void)
{
    MPU_Data_t d;
    int32_t sum_g[3] = {0, 0, 0};
    int32_t sum_a[3] = {0, 0, 0};
    int16_t g_min[3] = {32767, 32767, 32767};
    int16_t g_max[3] = {-32768, -32768, -32768};
    uint16_t n = 0;
    uint16_t fail = 0;

    for (uint16_t i = 0; i < (MPU_CALIB_DISCARD + MPU_CALIB_SAMPLES); i++)
    {
        if (MPU_ReadRaw(&d) != HAL_OK)
        {
            if (++fail > MPU_CALIB_MAX_FAIL)
                return HAL_ERROR;

            HAL_Delay(2);
            continue;
        }

        if (i >= MPU_CALIB_DISCARD)
        {
            const int16_t g[3] = { d.gx, d.gy, d.gz };

            for (uint8_t k = 0; k < 3; k++)
            {
                sum_g[k] += g[k];
                if (g[k] < g_min[k]) g_min[k] = g[k];
                if (g[k] > g_max[k]) g_max[k] = g[k];
            }

            sum_a[0] += d.ax;
            sum_a[1] += d.ay;
            sum_a[2] += d.az;
            n++;
        }

        HAL_Delay(2);
    }

    if (n < (MPU_CALIB_SAMPLES / 2))
        return HAL_ERROR;

    /* Xe đang bị rung / di chuyển -> offset không đáng tin */
    for (uint8_t k = 0; k < 3; k++)
    {
        if ((g_max[k] - g_min[k]) > MPU_CALIB_MOTION_LIMIT)
            return HAL_BUSY;
    }

    for (uint8_t k = 0; k < 3; k++)
        gyro_offset[k] = (float)sum_g[k] / (float)n;

    /* Góc ban đầu lấy từ accel trung bình để Kalman không phải hội tụ từ 0 */
    kal_angle = MPU_AccelAngle((float)sum_a[0] / (float)n,
                               (float)sum_a[1] / (float)n,
                               (float)sum_a[2] / (float)n);
    kal_bias = 0.0f;
    kal_P[0][0] = kal_P[0][1] = kal_P[1][0] = kal_P[1][1] = 0.0f;
    out_rate = 0.0f;

    return HAL_OK;
}

HAL_StatusTypeDef MPU_UpdateAngle(float dt)
{
    MPU_Data_t d;

    HAL_StatusTypeDef st = MPU_ReadRaw(&d);
    if (st != HAL_OK)
        return st;

    if (dt <= 0.0f)
        return HAL_ERROR;

    float acc_angle = MPU_AccelAngle((float)d.ax, (float)d.ay, (float)d.az);
    float gyro_rate = MPU_GyroRate(&d);

    /* ---- Kalman: bước dự đoán ---- */
    float rate = gyro_rate - kal_bias;
    kal_angle += dt * rate;

    kal_P[0][0] += dt * (dt * kal_P[1][1] - kal_P[0][1] - kal_P[1][0] + MPU_KALMAN_Q_ANGLE);
    kal_P[0][1] -= dt * kal_P[1][1];
    kal_P[1][0] -= dt * kal_P[1][1];
    kal_P[1][1] += MPU_KALMAN_Q_BIAS * dt;

    /* ---- Kalman: bước hiệu chỉnh bằng góc accel ---- */
    float S  = kal_P[0][0] + MPU_KALMAN_R_MEASURE;
    float K0 = kal_P[0][0] / S;
    float K1 = kal_P[1][0] / S;

    float y = acc_angle - kal_angle;
    kal_angle += K0 * y;
    kal_bias  += K1 * y;

    float P00 = kal_P[0][0];
    float P01 = kal_P[0][1];
    kal_P[0][0] -= K0 * P00;
    kal_P[0][1] -= K0 * P01;
    kal_P[1][0] -= K1 * P00;
    kal_P[1][1] -= K1 * P01;

    out_rate = gyro_rate - kal_bias;

    return HAL_OK;
}

float MPU_GetAngle(void)        { return kal_angle - angle_offset; }
float MPU_GetGyroRate(void)     { return out_rate; }
uint8_t MPU_GetWhoAmI(void)     { return who_am_i; }
uint8_t MPU_GetFailStreak(void) { return fail_streak; }
uint32_t MPU_GetErrorCount(void){ return error_count; }

HAL_StatusTypeDef MPU_SetAngleOffset(float offset_deg)
{
    if (!isfinite(offset_deg) ||
        (offset_deg >  MPU_ANGLE_OFFSET_MAX_DEG) ||
        (offset_deg < -MPU_ANGLE_OFFSET_MAX_DEG))
        return HAL_ERROR;

    angle_offset = offset_deg;
    return HAL_OK;
}

float MPU_GetAngleOffset(void)  { return angle_offset; }
