#ifndef APP_DRIVERS_MPU6050_H
#define APP_DRIVERS_MPU6050_H

#include <stdint.h>

#include "stm32f4xx_hal.h"

#define MPU6050_ADDR 0x68U

typedef struct {
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
    uint32_t read_us;
} Mpu6050Data;

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef* hi2c);
HAL_StatusTypeDef MPU6050_Read(I2C_HandleTypeDef* hi2c, Mpu6050Data* data);
uint8_t MPU6050_GetWhoAmI(void);
float MPU6050_GetGyroBiasZ(void);
void MPU6050_SetGyroBiasRaw(const int16_t raw[3]);
void MPU6050_GetGyroBiasRaw(int16_t out[3]);

#endif
