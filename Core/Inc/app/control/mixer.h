/**
 * @file mixer.h
 * @brief X 型四旋翼混控接口.
 *
 * 输入为期望总推力与三轴力矩, 输出四个电机推力并置饱和标志. 推力与
 * 脉宽满足 $T = k_T (u-1000)^2$, 反扭矩由 $q = c/k_T$ 折算.
 */

#ifndef APP_CONTROL_MIXER_H
#define APP_CONTROL_MIXER_H

#include <stdint.h>

#define MIXER_ARM_A 0.1591f
#define MIXER_TORQUE_C 1.0e-7f
#define MIXER_THRUST_K 1.0e-5f
#define MIXER_YAW_ARM (MIXER_TORQUE_C / MIXER_THRUST_K)
#define MIXER_MOTOR_T_MAX 10.0f

typedef struct {
    float thrust[4];
    float thrust_total;
    float tau_x;
    float tau_y;
    float tau_z;
    uint8_t saturated;
} MixerOutput;

float Mixer_ThrottleToThrust(float throttle_us);
float Mixer_ThrustToPulse(float thrust);
void Mixer_Mix(float thrust_d, float tau_x, float tau_y, float tau_z, MixerOutput* out);

#endif
