#ifndef IMU_HANDLER_H
#define IMU_HANDLER_H

#include "main.h"

void IMU_Handler_Init(I2C_HandleTypeDef *hi2c);
void IMU_Handler_Process(I2C_HandleTypeDef *hi2c);

#endif // IMU_HANDLER_H
