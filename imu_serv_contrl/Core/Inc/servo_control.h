#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include "stm32f4xx_hal.h"

void Servo_Init(TIM_HandleTypeDef *htim);
void Servo_SetAngle(uint32_t channel, float angle);

#endif
