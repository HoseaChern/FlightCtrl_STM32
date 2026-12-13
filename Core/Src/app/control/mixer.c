/**
 * @file mixer.c
 * @brief X 型四旋翼混控实现.
 *
 * 推力模型 $T_i = k_T (u_i-1000)^2$, 反扭矩 $Q_i = c (u_i-1000)^2$,
 * 单位推力反扭矩臂 $q = c/k_T$. 混控矩阵由四个电机位置推导, 分配后
 * 对每个电机推力限幅, 并用实际推力回算总推力与三轴力矩.
 */

#include "app/control/mixer.h"

#include <math.h>

/** @brief 区间限幅. */
static float clampf(float value, float low, float high) {
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

/** @brief 总油门到总推力: 四旋翼总推力与归一化油门平方成正比. */
float Mixer_ThrottleToThrust(float throttle_us) {
    float delta = clampf(throttle_us - 1000.0f, 0.0f, 1000.0f);
    return 4.0f * MIXER_THRUST_K * delta * delta;
}

/** @brief 单电机推力到脉宽, 为推力模型的反函数. */
float Mixer_ThrustToPulse(float thrust) {
    if (thrust <= 0.0f) {
        return 1000.0f;
    }
    float pulse = 1000.0f + sqrtf(thrust / MIXER_THRUST_K);
    return clampf(pulse, 1000.0f, 2000.0f);
}

/** @brief 按 X 型布局把总推力与三轴力矩分配到四个电机.
 *
 * 系数矩阵的逆给出四个电机推力; 先记录是否饱和, 再逐个限幅到 [0, 10] N,
 * 最后用限幅后的推力回算实际总推力与力矩, 供状态标志使用.
 */
void Mixer_Mix(float thrust_d, float tau_x, float tau_y, float tau_z, MixerOutput* out) {
    const float a = MIXER_ARM_A;
    const float q = MIXER_YAW_ARM;

    float t1 = 0.25f * thrust_d - tau_x / (4.0f * a) + tau_y / (4.0f * a) + tau_z / (4.0f * q);
    float t2 = 0.25f * thrust_d - tau_x / (4.0f * a) - tau_y / (4.0f * a) - tau_z / (4.0f * q);
    float t3 = 0.25f * thrust_d + tau_x / (4.0f * a) - tau_y / (4.0f * a) + tau_z / (4.0f * q);
    float t4 = 0.25f * thrust_d + tau_x / (4.0f * a) + tau_y / (4.0f * a) - tau_z / (4.0f * q);

    out->saturated = 0U;
    if (t1 < 0.0f || t1 > MIXER_MOTOR_T_MAX || t2 < 0.0f || t2 > MIXER_MOTOR_T_MAX || t3 < 0.0f ||
        t3 > MIXER_MOTOR_T_MAX || t4 < 0.0f || t4 > MIXER_MOTOR_T_MAX) {
        out->saturated = 1U;
    }

    t1 = clampf(t1, 0.0f, MIXER_MOTOR_T_MAX);
    t2 = clampf(t2, 0.0f, MIXER_MOTOR_T_MAX);
    t3 = clampf(t3, 0.0f, MIXER_MOTOR_T_MAX);
    t4 = clampf(t4, 0.0f, MIXER_MOTOR_T_MAX);

    out->thrust[0] = t1;
    out->thrust[1] = t2;
    out->thrust[2] = t3;
    out->thrust[3] = t4;
    out->thrust_total = t1 + t2 + t3 + t4;
    out->tau_x = -a * (t1 + t2) + a * (t3 + t4);
    out->tau_y = a * (t1 - t2 - t3 + t4);
    out->tau_z = q * (t1 - t2 + t3 - t4);
}
