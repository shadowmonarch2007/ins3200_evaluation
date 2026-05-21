#include "bno055.h"
#include <math.h>

uint8_t BNO055_Init(I2C_HandleTypeDef *hi2c) {
    uint8_t data = 0;
    
    // Check if device is ready
    if (HAL_I2C_IsDeviceReady(hi2c, BNO055_I2C_ADDR, 3, 100) != HAL_OK) {
        return 0; // Device not found
    }
    
    // Check Chip ID
    HAL_I2C_Mem_Read(hi2c, BNO055_I2C_ADDR, BNO055_CHIP_ID_ADDR, 1, &data, 1, 100);
    if (data != 0xA0) {
        return 0; // Not a BNO055
    }
    
    // Switch to CONFIG mode
    data = OPERATION_MODE_CONFIG;
    HAL_I2C_Mem_Write(hi2c, BNO055_I2C_ADDR, BNO055_OPR_MODE_ADDR, 1, &data, 1, 100);
    HAL_Delay(50);

    // Reset the sensor
    data = 0x20;
    HAL_I2C_Mem_Write(hi2c, BNO055_I2C_ADDR, BNO055_SYS_TRIGGER_ADDR, 1, &data, 1, 100);
    HAL_Delay(600); // BNO055 takes a long time to reboot
    
    // Wait for sensor to come back online
    uint8_t retries = 0;
    while(1) {
        data = 0;
        HAL_I2C_Mem_Read(hi2c, BNO055_I2C_ADDR, BNO055_CHIP_ID_ADDR, 1, &data, 1, 100);
        if (data == 0xA0) break; // Rebooted!
        HAL_Delay(50);
        if (retries++ > 20) return 0; // Timeout rebooting
    }
    
    // Switch to CONFIG mode again (just to be safe)
    data = OPERATION_MODE_CONFIG;
    HAL_I2C_Mem_Write(hi2c, BNO055_I2C_ADDR, BNO055_OPR_MODE_ADDR, 1, &data, 1, 100);
    HAL_Delay(50);
    
    // Set to NDOF mode (Fusion)
    data = OPERATION_MODE_NDOF;
    HAL_I2C_Mem_Write(hi2c, BNO055_I2C_ADDR, BNO055_OPR_MODE_ADDR, 1, &data, 1, 100);
    HAL_Delay(100); // Wait for mode switch to complete
    
    // Verify NDOF mode was set (mask lower 4 bits only)
    data = 0;
    HAL_I2C_Mem_Read(hi2c, BNO055_I2C_ADDR, BNO055_OPR_MODE_ADDR, 1, &data, 1, 100);
    if ((data & 0x0F) != OPERATION_MODE_NDOF) {
        return 0; // Failed to set mode
    }
    
    return 1; // Success
}

HAL_StatusTypeDef BNO055_ReadEuler(I2C_HandleTypeDef *hi2c, BNO055_Euler_t *euler) {
    uint8_t buf[6] = {0};
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c, BNO055_I2C_ADDR, BNO055_EULER_H_LSB_ADDR, 1, buf, 6, 100);
    if (status != HAL_OK) return status; // Keep last good value
    
    int16_t heading = (buf[1] << 8) | buf[0];
    int16_t roll    = (buf[3] << 8) | buf[2];
    int16_t pitch   = (buf[5] << 8) | buf[4];
    
    // 1 degree = 16 LSB
    euler->heading = heading / 16.0f;
    euler->roll = roll / 16.0f;
    euler->pitch = pitch / 16.0f;
    return HAL_OK;
}

HAL_StatusTypeDef BNO055_ReadGravity(I2C_HandleTypeDef *hi2c, BNO055_Gravity_t *gravity) {
    uint8_t buf[6] = {0};
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(hi2c, BNO055_I2C_ADDR, BNO055_GRAVITY_DATA_X_LSB_ADDR, 1, buf, 6, 100);
    if (status != HAL_OK) return status; // Keep last good value
    
    int16_t gx = (buf[1] << 8) | buf[0];
    int16_t gy = (buf[3] << 8) | buf[2];
    int16_t gz = (buf[5] << 8) | buf[4];
    
    // 1 m/s^2 = 100 LSB
    gravity->x = gx / 100.0f;
    gravity->y = gy / 100.0f;
    gravity->z = gz / 100.0f;
    gravity->magnitude = sqrtf(gravity->x * gravity->x + gravity->y * gravity->y + gravity->z * gravity->z);
    return HAL_OK;
}

void BNO055_ReadCalibration(I2C_HandleTypeDef *hi2c, BNO055_Calib_t *calib) {
    uint8_t calData = 0;
    HAL_I2C_Mem_Read(hi2c, BNO055_I2C_ADDR, BNO055_CALIB_STAT_ADDR, 1, &calData, 1, 100);
    
    calib->sys = (calData >> 6) & 0x03;
    calib->gyro = (calData >> 4) & 0x03;
    calib->accel = (calData >> 2) & 0x03;
    calib->mag = calData & 0x03;
}
