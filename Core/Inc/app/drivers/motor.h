#ifndef APP_DRIVERS_MOTOR_H
#define APP_DRIVERS_MOTOR_H

#include <stdint.h>

void Motor_Init(void);
void Motor_SetPulseUs(const uint16_t pulse_us[4]);
uint8_t Motor_IsReady(void);

#endif
