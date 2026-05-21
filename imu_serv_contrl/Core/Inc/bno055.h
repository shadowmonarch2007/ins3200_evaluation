#ifndef BNO055_H
#define BNO055_H

#include "stm32f4xx_hal.h"

#define BNO055_I2C_ADDR (0x28 << 1)

HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *hi2c);
void BNO055_ReadEuler(float *roll, float *pitch, float *yaw);
void BNO055_GetCalibration(uint8_t *sys, uint8_t *gyro, uint8_t *accel, uint8_t *mag);

#endif
