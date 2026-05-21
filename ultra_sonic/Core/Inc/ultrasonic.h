#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include "main.h"

#define DETECTION_THRESHOLD 50  // cm: Objects closer than this are "detected"
#define OBSTACLE_DISTANCE   20  // cm: Value to return if obstacle is present
#define CLEAR_DISTANCE      0   // cm: Value to return if no obstacle (0 = "Clear" in webapp)

void Ultrasonic_Init(void);
uint32_t Ultrasonic_GetDistance(void);
void delay_us(uint32_t us);

#endif /* ULTRASONIC_H */
