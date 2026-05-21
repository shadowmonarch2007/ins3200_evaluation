#include "rs485.h"
#include <string.h>

static UART_HandleTypeDef *rs485_uart;

void RS485_Init(UART_HandleTypeDef *huart)
{
    rs485_uart = huart;

    /* Initialize DE Pin (PA1) */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    
    /* Default to RECEIVE mode (Active-Low DE set to HIGH) */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
}

void RS485_Transmit(char *msg)
{
    /* 1. Wait until UART is ready (previous DMA transfer completed) */
    while (rs485_uart->gState != HAL_UART_STATE_READY);

    /* 2. Switch to Transmit Mode (Active-Low: Set to LOW) */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);
    
    /* 3. Send the message via DMA */
    HAL_UART_Transmit_DMA(rs485_uart, (uint8_t*)msg, strlen(msg));
}

/* 4. Callback automatically triggered when DMA + UART TX completes */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        /* Switch back to Receive Mode (Set to HIGH) */
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    }
}
