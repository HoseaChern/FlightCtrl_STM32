/**
 * @file mpu6050.c
 * @brief MPU6050 原始数据读取, 零偏标定与单位换算.
 *
 * 初始化流程: 复位, 唤醒, 设置 1 kHz 采样与 44 Hz 低通, +/-4 g, +/-2000 dps,
 * 然后在静止状态采样 200 次估计三轴陀螺零偏. 读取使用 14 字节连续读.
 */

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

/** @brief 基于 DWT 周期计数器的毫秒忙等, 仅用于初始化. */
static void delay_ms(uint32_t ms) {
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (uint32_t)(((uint64_t)SystemCoreClock * ms) / 1000ULL);
    while ((DWT->CYCCNT - start) < cycles) {
    }
}

/** @brief 大端两字节转无符号 16 位. */
static uint16_t be_u16(const uint8_t* p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }

/** @brief 写单个配置寄存器. */
static HAL_StatusTypeDef write_reg(uint8_t reg, uint8_t value) {
    return HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR << 1, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, 10U);
}

/** @brief 连续读取 14 字节原始数据并记录 I2C 耗时. */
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

/** @brief 配置 MPU6050 并估计陀螺零偏.
 *
 * 返回 HAL_ERROR 表示 WHO_AM_I 不符, 配置写失败或标定读失败.
 */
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

/** @brief 读取加速度与角速度原始值并换算为 SI 单位. */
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

/** @brief 原始六轴值转换为 m/s^2 与 rad/s.
 *
 * apply_bias 非零时扣除初始化得到的陀螺零偏; 仿真输入不扣偏置.
 */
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

/** @brief 返回 WHO_AM_I 寄存器值, 用于自检. */
uint8_t MPU6050_GetWhoAmI(void) { return who_am_i; }

/** @brief 返回 Z 轴陀螺零偏原始值, 仅用于启动日志. */
float MPU6050_GetGyroBiasZ(void) { return gyro_bias[2]; }

/** @brief 从 RTC 备份寄存器恢复三轴陀螺零偏. */
void MPU6050_SetGyroBiasRaw(const int16_t raw[3]) {
    for (uint32_t i = 0U; i < 3U; i++) {
        gyro_bias[i] = (float)raw[i];
    }
}

/** @brief 取出三轴陀螺零偏原始值, 用于写入备份寄存器. */
void MPU6050_GetGyroBiasRaw(int16_t out[3]) {
    for (uint32_t i = 0U; i < 3U; i++) {
        out[i] = (int16_t)lroundf(gyro_bias[i]);
    }
}
