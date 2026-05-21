#ifndef BNO055_H
#define BNO055_H

#include "stm32f4xx_hal.h"

// BNO055 I2C Address (0x28 or 0x29 depending on COM3 pin)
#define BNO055_I2C_ADDR_LO (0x28 << 1)
#define BNO055_I2C_ADDR_HI (0x29 << 1)

// Selected address
#define BNO055_I2C_ADDR BNO055_I2C_ADDR_LO

// Registers
#define BNO055_CHIP_ID_ADDR       0x00
#define BNO055_EULER_H_LSB_ADDR   0x1A
#define BNO055_GRAVITY_DATA_X_LSB_ADDR 0x2E
#define BNO055_CALIB_STAT_ADDR    0x35
#define BNO055_OPR_MODE_ADDR      0x3D
#define BNO055_SYS_TRIGGER_ADDR   0x3F

// Operation Modes
#define OPERATION_MODE_CONFIG     0x00
#define OPERATION_MODE_NDOF       0x0C

typedef struct {
    float heading;
    float roll;
    float pitch;
} BNO055_Euler_t;

typedef struct {
    float x;
    float y;
    float z;
    float magnitude;
} BNO055_Gravity_t;

typedef struct {
    uint8_t sys;
    uint8_t gyro;
    uint8_t accel;
    uint8_t mag;
} BNO055_Calib_t;

// Function prototypes
uint8_t BNO055_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef BNO055_ReadEuler(I2C_HandleTypeDef *hi2c, BNO055_Euler_t *euler);
HAL_StatusTypeDef BNO055_ReadGravity(I2C_HandleTypeDef *hi2c, BNO055_Gravity_t *gravity);
void BNO055_ReadCalibration(I2C_HandleTypeDef *hi2c, BNO055_Calib_t *calib);

#endif // BNO055_H
