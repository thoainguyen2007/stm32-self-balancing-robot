#ifndef MPU_H
#define MPU_H

#include "main.h"

#define MPU_ADDR          (0x68 << 1)

typedef struct
{
    int16_t ax;
    int16_t ay;
    int16_t az;

    int16_t gx;
    int16_t gy;
    int16_t gz;
} MPU_Data_t;

HAL_StatusTypeDef MPU_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MPU_Read(MPU_Data_t *data);

#endif