#ifndef INC_RS485_H_
#define INC_RS485_H_

#include "stm32g0xx_hal.h"

/* Initialize the DE Pin (PA1) */
void RS485_Init(UART_HandleTypeDef *huart);

/* Transmit data with Software DE toggling (Active-Low) */
void RS485_Transmit(char *msg);

#endif
