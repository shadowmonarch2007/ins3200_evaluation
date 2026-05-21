#include "ultrasonic.h"
#include <stdlib.h>

static uint32_t last_stable_dist = 0;

void delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t freq = HAL_RCC_GetSysClockFreq();
    if (freq == 0) freq = 16000000;
    uint32_t delay = us * (freq / 1000000);
    while ((DWT->CYCCNT - start) < delay);
}

void Ultrasonic_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // Trigger Pin: PE5
    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET);

    // Echo Pin: PA3
    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN; 
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // DWT Init
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static int compare_u32(const void *a, const void *b) {
    return (*(uint32_t*)a - *(uint32_t*)b);
}

uint32_t Ultrasonic_SingleMeasure(void) {
    uint32_t freq_mhz = HAL_RCC_GetSysClockFreq() / 1000000;
    if (freq_mhz == 0) freq_mhz = 16;

    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET);
    delay_us(5);
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_SET);
    delay_us(15); 
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET);

    // Increase timeout to 60ms (~10 meters round trip)
    uint32_t timeout = freq_mhz * 60000; 
    uint32_t start = DWT->CYCCNT;
    
    while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_RESET) {
        if ((DWT->CYCCNT - start) > timeout) return 0;
    }
    
    uint32_t echo_start = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_SET) {
        if ((DWT->CYCCNT - echo_start) > timeout) break;
    }
    uint32_t echo_end = DWT->CYCCNT;
    
    return (echo_end - echo_start) / freq_mhz;
}

uint32_t Ultrasonic_GetDistance(void) {
    uint32_t samples[5];
    int count = 0;

    for (int i = 0; i < 5; i++) {
        uint32_t val = Ultrasonic_SingleMeasure();
        // Accept readings up to 30000us (~500cm)
        if (val > 100 && val < 40000) {
            samples[count++] = val;
        }
        HAL_Delay(15); 
    }

    if (count == 0) return 0;

    qsort(samples, count, sizeof(uint32_t), compare_u32);
    uint32_t median_dist = samples[count / 2] / 58;

    // Simple smoothing filter
    if (last_stable_dist == 0) last_stable_dist = median_dist;
    last_stable_dist = (last_stable_dist * 2 + median_dist) / 3;

    return last_stable_dist;
}
