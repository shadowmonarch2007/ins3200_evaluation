#include "bno055.h"

static I2C_HandleTypeDef *_hi2c;

HAL_StatusTypeDef BNO055_Init(I2C_HandleTypeDef *hi2c) {
    _hi2c = hi2c;
    uint8_t data[2];
    HAL_StatusTypeDef status;
    
    // Soft reset
    data[0] = 0x20;
    HAL_I2C_Mem_Write(_hi2c, BNO055_I2C_ADDR, 0x3F, 1, data, 1, 100);
    HAL_Delay(700);
    
    // Check ID
    status = HAL_I2C_Mem_Read(_hi2c, BNO055_I2C_ADDR, 0x00, 1, data, 1, 100);
    if (status != HAL_OK || data[0] != 0xA0) return HAL_ERROR;
    
    // Set to CONFIG mode before changing settings
    data[0] = 0x00;
    HAL_I2C_Mem_Write(_hi2c, BNO055_I2C_ADDR, 0x3D, 1, data, 1, 100);
    HAL_Delay(25);
    
    // Set Page 0
    data[0] = 0x00;
    HAL_I2C_Mem_Write(_hi2c, BNO055_I2C_ADDR, 0x07, 1, data, 1, 100);
    
    // Units: Degrees, Celsius, Windows orientation
    data[0] = 0x00;
    HAL_I2C_Mem_Write(_hi2c, BNO055_I2C_ADDR, 0x3B, 1, data, 1, 100);
    
    // Power Mode Normal
    data[0] = 0x00;
    HAL_I2C_Mem_Write(_hi2c, BNO055_I2C_ADDR, 0x3E, 1, data, 1, 100);
    
    // Operation Mode NDOF
    data[0] = 0x0C;
    HAL_I2C_Mem_Write(_hi2c, BNO055_I2C_ADDR, 0x3D, 1, data, 1, 100);
    HAL_Delay(50);
    
    return HAL_OK;
}

void BNO055_ReadEuler(float *roll, float *pitch, float *yaw) {
    uint8_t data[6];
    // Euler data starts at 0x1A
    HAL_I2C_Mem_Read(_hi2c, BNO055_I2C_ADDR, 0x1A, 1, data, 6, 100);
    
    int16_t raw_yaw = (int16_t)(data[0] | (data[1] << 8));
    int16_t raw_roll = (int16_t)(data[2] | (data[3] << 8));
    int16_t raw_pitch = (int16_t)(data[4] | (data[5] << 8));
    
    // Euler angles are in 1/16th degrees
    *yaw = (float)raw_yaw / 16.0f;
    *roll = (float)raw_roll / 16.0f;
    *pitch = (float)raw_pitch / 16.0f;
}

void BNO055_GetCalibration(uint8_t *sys, uint8_t *gyro, uint8_t *accel, uint8_t *mag) {
    uint8_t cal;
    HAL_I2C_Mem_Read(_hi2c, BNO055_I2C_ADDR, 0x35, 1, &cal, 1, 100);
    
    *sys = (cal >> 6) & 0x03;
    *gyro = (cal >> 4) & 0x03;
    *accel = (cal >> 2) & 0x03;
    *mag = cal & 0x03;
}
