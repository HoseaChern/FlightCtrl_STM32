/**
 * @file motor.c
 * @brief TIM4 四路 PWM 输出实现.
 *
 * TIM4 计数时钟 500 kHz, 每个计数 2 us, 因此比较值
 * $CCR = (u+1)/2$. 脉宽先限幅到 1000-2000 us, 再写比较寄存器.
 */

#include "app/drivers/motor.h"

#include "tim.h"

#define MOTOR_PULSE_MIN_US 1000U
#define MOTOR_PULSE_MAX_US 2000U

static uint8_t motor_ready;

/** @brief 把脉宽限制在电调有效区间. */
static uint16_t clamp_pulse(uint16_t pulse) {
    if (pulse < MOTOR_PULSE_MIN_US) {
        return MOTOR_PULSE_MIN_US;
    }
    if (pulse > MOTOR_PULSE_MAX_US) {
        return MOTOR_PULSE_MAX_US;
    }
    return pulse;
}

/** @brief 单个通道脉宽换算为 TIM4 比较值并写入. */
static void write_channel(uint32_t channel, uint16_t pulse) {
    uint16_t ccr = (uint16_t)((clamp_pulse(pulse) + 1U) / 2U);
    __HAL_TIM_SET_COMPARE(&htim4, channel, ccr);
}

/** @brief 初始化四个通道为 1000 us 并启动 PWM. */
void Motor_Init(void) {
    const uint16_t idle[4] = {
        MOTOR_PULSE_MIN_US,
        MOTOR_PULSE_MIN_US,
        MOTOR_PULSE_MIN_US,
        MOTOR_PULSE_MIN_US,
    };
    Motor_SetPulseUs(idle);
    motor_ready = 1U;
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4) != HAL_OK) {
        motor_ready = 0U;
    }
}

/** @brief 一次写入四路脉宽, 顺序为 M1-M4. */
void Motor_SetPulseUs(const uint16_t pulse_us[4]) {
    write_channel(TIM_CHANNEL_1, pulse_us[0]);
    write_channel(TIM_CHANNEL_2, pulse_us[1]);
    write_channel(TIM_CHANNEL_3, pulse_us[2]);
    write_channel(TIM_CHANNEL_4, pulse_us[3]);
}

/** @brief 返回 PWM 通道是否全部启动成功. */
uint8_t Motor_IsReady(void) { return motor_ready; }
