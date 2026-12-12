#include "app/drivers/mpu6050.h"

#include <math.h>

#include "i2c.h"
#include "main.h"

#define MPU6050_REG_SMPLRT_DIV 0x19U
#define MPU6050_REG_CONFIG 0x1AU
#define MPU6050_REG_GYRO_CONFIG 0x1BU
#define MPU6050_REG_ACCEL_CONFIG 0x1CU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU
#define MPU6050_REG_PWR_MGMT_1 0x6BU
#define MPU6050_REG_WHO_AM_I 0x75U

#define MPU6050_ACCEL_LSB_PER_G 8192.0f
#define MPU6050_GYRO_LSB_PER_DPS 16.4f
#define MPU6050_GRAVITY 9.80665f
#define MPU6050_DEG_TO_RAD 0.017453292519943295f

static uint8_t who_am_i;
static float gyro_bias[3];

static void delay_ms(uint32_t ms) {
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (uint32_t)(((uint64_t)SystemCoreClock * ms) / 1000ULL);
    while ((DWT->CYCCNT - start) < cycles) {
    }
}

static uint16_t be_u16(const uint8_t* p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }

static HAL_StatusTypeDef write_reg(uint8_t reg, uint8_t value) {
    return HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, 10U);
}

static HAL_StatusTypeDef read_raw(uint8_t raw[14], uint32_t* read_us) {
    uint32_t start = DWT->CYCCNT;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1,
        MPU6050_ADDR << 1,
        MPU6050_REG_ACCEL_XOUT_H,
        I2C_MEMADD_SIZE_8BIT,
        raw,
        14U,
        10U
    );
    uint32_t cycles = DWT->CYCCNT - start;
    *read_us = (uint32_t)(((uint64_t)cycles * 1000000ULL) / SystemCoreClock);
    return status;
}

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef* hi2c) {
    (void)hi2c;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    if (HAL_I2C_Mem_Read(
            &hi2c1,
            MPU6050_ADDR << 1,
            MPU6050_REG_WHO_AM_I,
            I2C_MEMADD_SIZE_8BIT,
            &who_am_i,
            1U,
            10U
        ) != HAL_OK) {
        return HAL_ERROR;
    }
    if (who_am_i != MPU6050_ADDR) {
        return HAL_ERROR;
    }

    if (write_reg(MPU6050_REG_PWR_MGMT_1, 0x80U) != HAL_OK) {
        return HAL_ERROR;
    }
    delay_ms(100U);
    if (write_reg(MPU6050_REG_PWR_MGMT_1, 0x01U) != HAL_OK) {
        return HAL_ERROR;
    }
    delay_ms(10U);

    if (write_reg(MPU6050_REG_SMPLRT_DIV, 4U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (write_reg(MPU6050_REG_CONFIG, 0x03U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (write_reg(MPU6050_REG_GYRO_CONFIG, 0x18U) != HAL_OK) {
        return HAL_ERROR;
    }
    if (write_reg(MPU6050_REG_ACCEL_CONFIG, 0x08U) != HAL_OK) {
        return HAL_ERROR;
    }

    float sum[3] = {0.0f, 0.0f, 0.0f};
    uint8_t raw[14];
    uint32_t read_us;
    for (uint16_t i = 0U; i < 200U; i++) {
        if (read_raw(raw, &read_us) != HAL_OK) {
            return HAL_ERROR;
        }
        sum[0] += (float)(int16_t)be_u16(&raw[8]);
        sum[1] += (float)(int16_t)be_u16(&raw[10]);
        sum[2] += (float)(int16_t)be_u16(&raw[12]);
        delay_ms(2U);
    }
    gyro_bias[0] = sum[0] / 200.0f;
    gyro_bias[1] = sum[1] / 200.0f;
    gyro_bias[2] = sum[2] / 200.0f;
    return HAL_OK;
}

HAL_StatusTypeDef MPU6050_Read(I2C_HandleTypeDef* hi2c, Mpu6050Data* data) {
    uint8_t raw[14];
    HAL_StatusTypeDef status = read_raw(raw, &data->read_us);
    if (status != HAL_OK) {
        return status;
    }

    const int16_t values[6] = {
        (int16_t)be_u16(&raw[0]),
        (int16_t)be_u16(&raw[2]),
        (int16_t)be_u16(&raw[4]),
        (int16_t)be_u16(&raw[8]),
        (int16_t)be_u16(&raw[10]),
        (int16_t)be_u16(&raw[12]),
    };
    MPU6050_ConvertRaw(values, 1U, data);
    (void)hi2c;
    return HAL_OK;
}

void MPU6050_ConvertRaw(const int16_t raw[6], uint8_t apply_bias, Mpu6050Data* data) {
    float gx = (float)raw[3];
    float gy = (float)raw[4];
    float gz = (float)raw[5];
    if (apply_bias != 0U) {
        gx -= gyro_bias[0];
        gy -= gyro_bias[1];
        gz -= gyro_bias[2];
    }

    data->ax = (float)raw[0] / MPU6050_ACCEL_LSB_PER_G * MPU6050_GRAVITY;
    data->ay = (float)raw[1] / MPU6050_ACCEL_LSB_PER_G * MPU6050_GRAVITY;
    data->az = (float)raw[2] / MPU6050_ACCEL_LSB_PER_G * MPU6050_GRAVITY;
    data->gx = gx / MPU6050_GYRO_LSB_PER_DPS * MPU6050_DEG_TO_RAD;
    data->gy = gy / MPU6050_GYRO_LSB_PER_DPS * MPU6050_DEG_TO_RAD;
    data->gz = gz / MPU6050_GYRO_LSB_PER_DPS * MPU6050_DEG_TO_RAD;
}

uint8_t MPU6050_GetWhoAmI(void) { return who_am_i; }

float MPU6050_GetGyroBiasZ(void) { return gyro_bias[2]; }

void MPU6050_SetGyroBiasRaw(const int16_t raw[3]) {
    for (uint32_t i = 0U; i < 3U; i++) {
        gyro_bias[i] = (float)raw[i];
    }
}

void MPU6050_GetGyroBiasRaw(int16_t out[3]) {
    for (uint32_t i = 0U; i < 3U; i++) {
        out[i] = (int16_t)lroundf(gyro_bias[i]);
    }
}
