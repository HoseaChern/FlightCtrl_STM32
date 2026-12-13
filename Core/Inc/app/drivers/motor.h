/**
 * @file motor.h
 * @brief TIM4 四路 PWM 输出接口.
 *
 * 输入脉宽单位 us, 有效范围 1000-2000 us; 内部换算为 500 kHz 定时器
 * 计数比较值.
 */

#ifndef APP_DRIVERS_MOTOR_H
#define APP_DRIVERS_MOTOR_H

#include <stdint.h>

void Motor_Init(void);
void Motor_SetPulseUs(const uint16_t pulse_us[4]);
uint8_t Motor_IsReady(void);

#endif
