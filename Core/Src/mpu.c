#include "mpu.h"

#define MPU_PWR_MGMT_1    0x6B
#define MPU_ACCEL_XOUT_H  0x3B

static I2C_HandleTypeDef *mpu_i2c = NULL;

HAL_StatusTypeDef MPU_Init(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == NULL)
        return HAL_ERROR;

    mpu_i2c = hi2c;

    // Đánh thức cảm biến, chọn nguồn clock
    uint8_t data = 0x01;

    return HAL_I2C_Mem_Write(
        mpu_i2c,
        MPU_ADDR,
        MPU_PWR_MGMT_1,
        I2C_MEMADD_SIZE_8BIT,
        &data,
        1,
        100
    );
}

HAL_StatusTypeDef MPU_Read(MPU_Data_t *data)
{
    if (mpu_i2c == NULL || data == NULL)
        return HAL_ERROR;

    uint8_t buf[14];

    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        mpu_i2c,
        MPU_ADDR,
        MPU_ACCEL_XOUT_H,
        I2C_MEMADD_SIZE_8BIT,
        buf,
        14,
        100
    );

    if (status != HAL_OK)
        return status;

    data->ax = (int16_t)((buf[0]  << 8) | buf[1]);
    data->ay = (int16_t)((buf[2]  << 8) | buf[3]);
    data->az = (int16_t)((buf[4]  << 8) | buf[5]);

    // buf[6], buf[7] là nhiệt độ, tạm bỏ qua

    data->gx = (int16_t)((buf[8]  << 8) | buf[9]);
    data->gy = (int16_t)((buf[10] << 8) | buf[11]);
    data->gz = (int16_t)((buf[12] << 8) | buf[13]);

    return HAL_OK;
}