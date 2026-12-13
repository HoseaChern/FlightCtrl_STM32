/**
 * @file attitude.c
 * @brief 互补滤波姿态估计实现.
 *
 * 加速度计给出长期稳定的滚转/俯仰参考, 陀螺积分给出短期动态; 两者按
 * 时间常数 0.5 s 融合. 偏航没有绝对参考, 只由角速度积分.
 */

#include "app/control/attitude.h"

#include <math.h>

#define ATTITUDE_TAU_S 0.5f
#define ATTITUDE_PI 3.14159265358979323846f
#define ATTITUDE_MAX_PITCH 1.3962634016f

static AttitudeEuler euler;

/** @brief 把角度回绕到 $(-\\pi, \\pi]$. */
float Attitude_WrapPi(float angle) {
    while (angle > ATTITUDE_PI) {
        angle -= 2.0f * ATTITUDE_PI;
    }
    while (angle < -ATTITUDE_PI) {
        angle += 2.0f * ATTITUDE_PI;
    }
    return angle;
}

/** @brief 姿态清零, 用于启动与复位. */
void Attitude_Init(void) {
    euler.roll = 0.0f;
    euler.pitch = 0.0f;
    euler.yaw = 0.0f;
}

/** @brief 执行一次姿态更新.
 *
 * 1. 由比力反解加速度计滚转/俯仰.
 * 2. 用欧拉角运动学把机体角速度转为欧拉角速度.
 * 3. 按 $\\alpha = \\tau/(\\tau+dt)$ 做互补滤波.
 * 4. 俯仰限制在 +/-80 度, 避免 $\\cos\\theta$ 奇异; 偏航积分并回绕.
 */
void Attitude_Update(const float accel[3], const float gyro[3], float dt) {
    float ax = accel[0];
    float ay = accel[1];
    float az = accel[2];
    float p = gyro[0];
    float q = gyro[1];
    float r = gyro[2];
    float acc_norm = sqrtf(ax * ax + ay * ay + az * az);

    float phi = euler.roll;
    float theta = euler.pitch;

    if (acc_norm > 1.0f) {
        float phi_acc = atan2f(-ay, -az);
        float theta_acc = atan2f(ax, sqrtf(ay * ay + az * az));
        float alpha = ATTITUDE_TAU_S / (ATTITUDE_TAU_S + dt);
        float sin_phi = sinf(phi);
        float cos_phi = cosf(phi);
        float tan_theta = tanf(theta);
        float phi_dot = p + q * sin_phi * tan_theta + r * cos_phi * tan_theta;
        float theta_dot = q * cos_phi - r * sin_phi;

        phi = alpha * (phi + phi_dot * dt) + (1.0f - alpha) * phi_acc;
        theta = alpha * (theta + theta_dot * dt) + (1.0f - alpha) * theta_acc;

        if (theta > ATTITUDE_MAX_PITCH) {
            theta = ATTITUDE_MAX_PITCH;
        } else if (theta < -ATTITUDE_MAX_PITCH) {
            theta = -ATTITUDE_MAX_PITCH;
        }

        float cos_theta = cosf(theta);
        float yaw_dot = (q * sinf(phi) + r * cosf(phi)) / cos_theta;
        euler.yaw = Attitude_WrapPi(euler.yaw + yaw_dot * dt);
    }

    euler.roll = phi;
    euler.pitch = theta;
}

/** @brief 返回最近一次更新的欧拉角副本. */
AttitudeEuler Attitude_GetEuler(void) { return euler; }
