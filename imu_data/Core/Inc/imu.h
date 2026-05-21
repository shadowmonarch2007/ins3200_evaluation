#ifndef INC_IMU_H_
#define INC_IMU_H_

#include "stm32g0xx_hal.h"

typedef struct
{
    int32_t x_out; /* Range: 0 to 35999 (0.00 to 359.99 degrees) */
    int32_t y_out; /* Range: 0 to 35999 (0.00 to 359.99 degrees) */
} IMU_Data_t;

/* Initialize I2C handle */
void IMU_AttachBus(I2C_HandleTypeDef *hi2c);

/* Main logic: Handles scanning, connection, and data transmission */
void IMU_Process(void);

#endif
