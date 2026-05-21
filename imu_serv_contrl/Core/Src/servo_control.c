#include "servo_control.h"

static TIM_HandleTypeDef *_htim;

void Servo_Init(TIM_HandleTypeDef *htim) {
    _htim = htim;
   HAL_TIM_PWM_Start(_htim, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(_htim, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(_htim, TIM_CHANNEL_3);
}

void Servo_SetAngle(uint32_t channel, float angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    // Expanded range: 500us to 2500us for full 180 degree travel
    // Pulse = 500 + (angle / 180.0) * 2000
    uint32_t pulse = 500 + (uint32_t)(angle * 2000.0f / 180.0f);
    __HAL_TIM_SET_COMPARE(_htim, channel, pulse);
}
